//! PDM register programming for ESP32 (I2S hardware v1).

use super::{PdmConfig, PdmDataFormat, PdmError, PdmSlotMode, clock};
use crate::i2s::master::Info;

pub(crate) fn configure_pdm(i2s: &Info, config: &PdmConfig) -> Result<(), PdmError> {
    i2s.regs().conf2().modify(|_, w| {
        w.camera_en().clear_bit();
        w.lcd_en().clear_bit()
    });

    if let Some(tx) = &config.tx {
        configure_tx(i2s, tx)?;
    }
    if let Some(rx) = &config.rx {
        configure_rx(i2s, rx)?;
    }

    i2s.regs().fifo_conf().modify(|_, w| w.dscr_en().set_bit());
    i2s.regs().pd_conf().modify(|_, w| {
        w.fifo_force_pu().set_bit();
        w.fifo_force_pd().clear_bit()
    });

    Ok(())
}

fn configure_tx(i2s: &Info, config: &super::PdmTxConfig) -> Result<(), PdmError> {
    if !i2s.pdm_tx {
        return Err(PdmError::UnsupportedInstance);
    }

    let pcm = config.slot.data_format == PdmDataFormat::Pcm;
    let clock = clock::calculate_tx_clock(&config.clock, pcm)?;
    i2s.configure_mclk(config.clock.clock_source, &clock.dividers);
    i2s.set_bclk(clock.dividers.bclk_divider);

    let is_mono = config.slot.slot_mode == PdmSlotMode::Mono;
    let regs = i2s.regs();

    regs.conf().modify(|_, w| {
        w.tx_msb_shift().clear_bit();
        w.tx_mono().bit(is_mono);
        w.tx_right_first().clear_bit();
        w.tx_msb_right().clear_bit()
    });

    regs.sample_rate_conf()
        .modify(|_, w| unsafe { w.tx_bits_mod().bits(16) });

    regs.fifo_conf().modify(|_, w| {
        if is_mono {
            w.tx_fifo_mod().single16bit();
        } else {
            w.tx_fifo_mod().dual16bit();
        }
        w.tx_fifo_mod_force_en().set_bit()
    });

    if pcm {
        use crate::pac::i2s0::pdm_conf::PDM_SCALE;
        let to_shift = |scale: super::PdmSigScaling| match scale {
            super::PdmSigScaling::Div2 => PDM_SCALE::Div2,
            super::PdmSigScaling::Mul1 => PDM_SCALE::Mul1,
            super::PdmSigScaling::Mul2 => PDM_SCALE::Mul2,
            super::PdmSigScaling::Mul4 => PDM_SCALE::Mul4,
        };
        regs.pdm_conf().modify(|_, w| {
            unsafe { w.tx_pdm_prescale().bits(config.slot.sd_prescale) };
            w.tx_pdm_sigmadelta_in_shift()
                .variant(to_shift(config.slot.sd_scale));
            w.tx_pdm_hp_in_shift()
                .variant(to_shift(config.slot.hp_scale));
            w.tx_pdm_lp_in_shift()
                .variant(to_shift(config.slot.lp_scale));
            w.tx_pdm_sinc_in_shift()
                .variant(to_shift(config.slot.sinc_scale))
        });

        if clock.over_sample_ratio > 0 {
            regs.pdm_conf()
                .modify(|_, w| unsafe { w.tx_pdm_sinc_osr2().bits(clock.over_sample_ratio as u8) });
        }

        regs.pdm_freq_conf().modify(|_, w| unsafe {
            w.tx_pdm_fp().bits(config.clock.up_sample_fp as u16);
            w.tx_pdm_fs().bits(config.clock.up_sample_fs as u16)
        });
    }

    let slot_mask = config.slot.slot_mask.bits();
    regs.conf_chan().modify(|_, w| unsafe {
        // Mono uses 3/4/1, stereo uses 1/2/0.
        let chan_mod = if is_mono {
            match slot_mask {
                0b01 => 3u8,
                0b10 => 4u8,
                _ => 1u8,
            }
        } else {
            match slot_mask {
                0b01 => 1u8,
                0b10 => 2u8,
                _ => 0u8,
            }
        };
        w.tx_chan_mod().bits(chan_mod)
    });

    regs.pdm_conf().modify(|_, w| {
        w.tx_pdm_en().set_bit();
        w.pcm2pdm_conv_en().bit(pcm)
    });

    Ok(())
}

fn configure_rx(i2s: &Info, config: &super::PdmRxConfig) -> Result<(), PdmError> {
    if !i2s.pdm_rx {
        return Err(PdmError::UnsupportedInstance);
    }

    let pcm = config.slot.data_format == PdmDataFormat::Pcm;
    #[cfg(i2s_supports_pdm2pcm)]
    let pdm2pcm = pcm;
    #[cfg(not(i2s_supports_pdm2pcm))]
    let pdm2pcm = false;

    let slot_mask = config.slot.slot_mask.bits();
    let clock = clock::calculate_rx_clock(&config.clock, pcm, slot_mask)?;
    i2s.configure_mclk(config.clock.clock_source, &clock.dividers);
    i2s.set_bclk(clock.dividers.bclk_divider);

    let is_mono = config.slot.slot_mode == PdmSlotMode::Mono;
    let regs = i2s.regs();

    regs.conf().modify(|_, w| {
        w.rx_msb_shift().clear_bit();
        w.rx_mono().bit(is_mono);
        w.rx_right_first().clear_bit();
        w.rx_msb_right().clear_bit()
    });

    regs.sample_rate_conf()
        .modify(|_, w| unsafe { w.rx_bits_mod().bits(16) });

    regs.fifo_conf().modify(|_, w| {
        if is_mono {
            w.rx_fifo_mod().single16bit();
        } else {
            w.rx_fifo_mod().dual16bit();
        }
        w.rx_fifo_mod_force_en().set_bit()
    });

    regs.conf_chan().modify(|_, w| unsafe {
        // PDM RX always uses 1/2/0, not TDM mono 3/4/0.
        let chan_mod = match slot_mask {
            0b01 => 1u8,
            0b10 => 2u8,
            _ => 0u8,
        };
        w.rx_chan_mod().bits(chan_mod)
    });

    regs.pdm_conf().modify(|_, w| {
        w.rx_pdm_en().set_bit();
        w.pdm2pcm_conv_en().bit(pdm2pcm);
        match config.clock.downsample_rate {
            super::PdmDownsampleRate::Dsr16s => w.rx_pdm_sinc_dsr_16_en().dsr128(),
            super::PdmDownsampleRate::Dsr8s => w.rx_pdm_sinc_dsr_16_en().dsr64(),
        }
    });

    Ok(())
}
