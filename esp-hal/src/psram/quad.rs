use procmacros::ram;

use super::{PsramConfig, PsramLlCsIdT, PsramSize, ctrlr_ll::*};
use crate::peripherals::{IO_MUX, SPI1};

const CS_PSRAM_SEL: u8 = 1 << 1;

const PSRAM_QUAD_CS_HOLD_VAL: u8 = 1;
const PSRAM_QUAD_CS_SETUP_VAL: u8 = 1;

const PSRAM_QUAD_CMD_LENGTH: u8 = 8;
const PSRAM_QUAD_ADDR_LENGTH: u8 = 24;

// AP memory
const PSRAM_RESET_EN: u16 = 0x66;
const PSRAM_RESET: u16 = 0x99;
const PSRAM_DEVICE_ID: u16 = 0x9F;
const PSRAM_QUAD_FAST_READ_QUAD: u32 = 0xEB;
const PSRAM_QUAD_WRITE_QUAD: u32 = 0x38;
const PSRAM_QUAD_FAST_READ_QUAD_DUMMY: u8 = 6;

#[derive(PartialEq)]
#[allow(unused)]
pub(super) enum CommandMode {
    PsramCmdQpi = 0,
    PsramCmdSpi = 1,
}

pub(super) enum MspiTimingSpeedMode {
    /// Low performance speed mode, this mode is safe for all the scenarios, unless the MSPI
    /// attached devices (Flash, PSRAM) are powered down.
    ///
    /// As a tradeoff, the performance of the MSPI (devices) are switched to a very low speed
    MspiTimingSpeedModeLowPerf,
    /// Normal performance speed mode. MSPI speed matches the configured speed.
    MspiTimingSpeedModeNormalPerf,
}

/// The result of the chip ID read in the PSRAM start-up.
#[cfg_attr(
    code_in_psram,
    expect(
        dead_code,
        reason = "with code in PSRAM, the start-up cannot log the ID"
    )
)]
pub(crate) enum ChipId {
    /// The configuration gives the size, so the start-up does not read the chip ID.
    NotRead,
    /// An ID whose low 32 bits are 0xffffff. No supported PSRAM chip answered.
    Unknown(u64),
    /// The chip ID, its density field, and the PSRAM size.
    Known { id: u64, density: u64, size: usize },
}

// Logging code is in flash, so the start-up does not log. The caller logs the result.
#[ram(unstable(checked))]
pub(crate) fn psram_init(
    config: &mut super::PsramConfig,
    low_speed_clock_reg: u32,
    flash_clock_reg: u32,
    psram_clock_reg: u32,
) -> ChipId {
    psram_gpio_config();
    psram_set_cs_timing();

    mspi_timing_enter_low_speed_mode(low_speed_clock_reg);

    let mut chip_id = ChipId::NotRead;
    if config.size.is_auto() {
        psram_disable_qio_mode_spi1();

        // read chip id
        let mut dev_id = 0u64;
        psram_exec_cmd(
            CommandMode::PsramCmdSpi,
            PSRAM_DEVICE_ID,
            8, // command and command bit len
            0,
            24, // address and address bit len
            0,  // dummy bit len
            core::ptr::null(),
            0, // tx data and tx bit len
            &mut dev_id as *mut _ as *mut u8,
            48,           // rx data and rx bit len
            CS_PSRAM_SEL, // cs bit mask
            false,
        );

        if dev_id & u32::MAX as u64 == 0xffffff {
            return ChipId::Unknown(dev_id);
        }

        const MFID_AP: u64 = 0x0d;
        const EID_64MBIT_TRIAL: u64 = 0x26;

        let eid_47_40 = (dev_id >> 16) & 0xff;
        let density = eid_47_40 >> 5;

        let mut size = match density {
            _ if eid_47_40 == EID_64MBIT_TRIAL => 8 * 1024 * 1024,
            0 => 2 * 1024 * 1024,
            1 => 4 * 1024 * 1024,
            2 => 8 * 1024 * 1024,
            _ => 2 * 1024 * 1024,
        };

        // An AP Memory chip in 2T mode addresses only half of its density.
        // See <https://github.com/espressif/esp-idf/blob/e4df0c12f70/components/esp_psram/device/esp_psram_impl_ap_quad.c#L306-L337>.
        let eid_47_16 = ((dev_id >> 16) as u32).swap_bytes();
        let two_t_mode = eid_47_16 & (1 << 25) == 0 || (eid_47_16 >> 5) & 0xf_ffff == 0x8_a445;
        if dev_id & 0xff == MFID_AP
            && size == 8 * 1024 * 1024
            && eid_47_40 != EID_64MBIT_TRIAL
            && two_t_mode
        {
            size /= 2;
        }

        config.size = PsramSize::Size(size);
        chip_id = ChipId::Known {
            id: dev_id,
            density,
            size,
        };
    }

    // SPI1: send psram reset command
    psram_reset_mode_spi1();
    // SPI1: send QPI enable command
    psram_enable_qio_mode_spi1();

    // A burst that crosses a page of the PSRAM chip returns wrong data past the page boundary
    // unless MSPI splits it. 2 MB chips have 512 B pages, larger chips 1024 B.
    // See <https://github.com/espressif/esp-idf/blob/e4df0c12f70/components/esp_psram/device/esp_psram_impl_ap_quad.c#L401-L409>.
    let page_size = if config.size.get() == 2 * 1024 * 1024 {
        PsramPageSize::Size512
    } else {
        PsramPageSize::Size1024
    };
    psram_ctrlr_ll_enable_split_trans(PSRAM_CTRLR_LL_MSPI_ID_0, true);
    psram_ctrlr_ll_set_page_size(PSRAM_CTRLR_LL_MSPI_ID_0, page_size);

    // Do PSRAM timing tuning, we use SPI1 to do the tuning, and set the SPI0 PSRAM
    // timing related registers accordingly
    #[cfg(psram_has_timing_tuning)]
    tuning::mspi_timing_psram_tuning();

    // Configure SPI0 PSRAM related SPI Phases
    config_psram_spi_phases();
    // Back to the high speed mode. Flash/PSRAM clocks are set to the clock that
    // user selected. SPI0/1 registers are all set correctly
    mspi_timing_enter_high_speed_mode(config, flash_clock_reg, psram_clock_reg);

    chip_id
}

unsafe extern "C" {
    fn esp_rom_gpio_connect_out_signal(gpio_num: u8, signal_idx: u8, out_inv: bool, oen_inv: bool);

    /// Enables Quad I/O pin functions.
    ///
    /// Sets the HD & WP pin functions for Quad I/O modes, based on the
    /// efuse SPI pin configuration.
    ///
    /// [`wp_gpio_num`]: u8 Number of the WP pin to reconfigure for quad I/O
    /// [`spiconfig`]: u32 Pin configuration, as returned from ets_efuse_get_spiconfig().
    /// - If this parameter is 0, default SPI pins are used and wp_gpio_num parameter is ignored.
    /// - If this parameter is 1, default HSPI pins are used and wp_gpio_num parameter is ignored.
    /// - For other values, this parameter encodes the HD pin number and also the CLK pin number.
    ///   CLK pin selection is used to determine if HSPI or SPI peripheral will be used (use HSPI if
    ///   CLK pin is the HSPI clock pin, otherwise use SPI). Both HD & WP pins are configured via
    ///   GPIO matrix to map to the selected peripheral.
    fn esp_rom_spiflash_select_qio_pins(wp_gpio_num: u8, spiconfig: u32);
}

// Configure PSRAM SPI0 phase related registers here according to the PSRAM chip
// requirement
#[ram(unstable(checked))]
fn config_psram_spi_phases() {
    psram_ctrlr_ll_set_read_mode(PSRAM_CTRLR_LL_MSPI_ID_0, CommandMode::PsramCmdQpi);
    psram_ctrlr_ll_set_wr_cmd::<PSRAM_QUAD_CMD_LENGTH>(
        PSRAM_CTRLR_LL_MSPI_ID_0,
        PSRAM_QUAD_WRITE_QUAD,
    );
    psram_ctrlr_ll_set_rd_cmd::<PSRAM_QUAD_CMD_LENGTH>(
        PSRAM_CTRLR_LL_MSPI_ID_0,
        PSRAM_QUAD_FAST_READ_QUAD,
    );
    psram_ctrlr_ll_set_addr_bitlen::<PSRAM_QUAD_ADDR_LENGTH>(PSRAM_CTRLR_LL_MSPI_ID_0);
    psram_ctrlr_ll_set_rd_dummy::<PSRAM_QUAD_FAST_READ_QUAD_DUMMY>(PSRAM_CTRLR_LL_MSPI_ID_0);
    psram_ctrlr_ll_set_cs_pin(PSRAM_CTRLR_LL_MSPI_ID_0, PsramLlCsIdT::PsramLlCsId1);
}

/// Sets SPI0 FLASH and PSRAM module clock, din_num, din_mode and extra
/// dummy, according to the configuration got from timing tuning
/// function (`calculate_best_flash_tuning_config`). iF control_spi1 ==
/// 1, will also update SPI1 timing registers. Should only be set to 1 when
/// do tuning.
///
/// Must always be called after `mspi_timing_flash_tuning` or
/// `calculate_best_flash_tuning_config`
#[ram(unstable(checked))]
fn mspi_timing_enter_high_speed_mode(
    #[cfg_attr(not(psram_has_timing_tuning), expect(unused_variables))] config: &PsramConfig,
    flash_clock_reg: u32,
    psram_clock_reg: u32,
) {
    super::mspi_timing_config_set_flash_clock(
        flash_clock_reg,
        MspiTimingSpeedMode::MspiTimingSpeedModeNormalPerf,
    );
    super::mspi_timing_config_set_psram_clock(
        psram_clock_reg,
        MspiTimingSpeedMode::MspiTimingSpeedModeNormalPerf,
    );

    #[cfg(psram_has_timing_tuning)]
    if config.ram_frequency.need_timing_tuning() {
        tuning::mspi_timing_flash_config_set_tuning_regs(config);
        tuning::mspi_timing_psram_config_set_tuning_regs(config);
    }
}

// send reset command to psram, in spi mode
#[ram(unstable(checked))]
fn psram_reset_mode_spi1() {
    psram_exec_cmd(
        CommandMode::PsramCmdSpi,
        PSRAM_RESET_EN,
        8, // command and command bit len
        0,
        0, // address and address bit len
        0, // dummy bit len
        core::ptr::null(),
        0, // tx data and tx bit len
        core::ptr::null_mut(),
        0,            // rx data and rx bit len
        CS_PSRAM_SEL, // cs bit mask
        false,
    ); // whether is program/erase operation

    psram_exec_cmd(
        CommandMode::PsramCmdSpi,
        PSRAM_RESET,
        8, // command and command bit len
        0,
        0, // address and address bit len
        0, // dummy bit len
        core::ptr::null(),
        0, // tx data and tx bit len
        core::ptr::null_mut(),
        0,            // rx data and rx bit len
        CS_PSRAM_SEL, // cs bit mask
        false,
    ); // whether is program/erase operation
}

#[expect(clippy::too_many_arguments)]
#[ram(unstable(checked))]
fn psram_exec_cmd(
    mode: CommandMode,
    cmd: u16,
    cmd_bit_len: u16,
    addr: u32,
    addr_bit_len: u32,
    dummy_bits: u32,
    mosi_data: *const u8,
    mosi_bit_len: u32,
    miso_data: *mut u8,
    miso_bit_len: u32,
    cs_mask: u8,
    is_write_erase_operation: bool,
) {
    unsafe extern "C" {
        ///  Starts a SPI user command sequence.
        ///  [`spi_num`] spi port
        ///  [`rx_buf`] buffer pointer to receive data
        ///  [`rx_len`] receive data length in byte
        ///  [`cs_en_mask`] decide which cs to use, 0 for cs0, 1 for cs1
        ///  [`is_write_erase`] to indicate whether this is a write or erase
        /// operation, since the CPU would check permission.
        fn esp_rom_spi_cmd_start(
            spi_num: u32,
            rx_buf: *const u8,
            rx_len: u16,
            cs_en_mask: u8,
            is_write_erase: bool,
        );
    }

    unsafe {
        let spi1 = SPI1::regs();
        let backup_usr = spi1.user().read().bits();
        let backup_usr1 = spi1.user1().read().bits();
        let backup_usr2 = spi1.user2().read().bits();
        let backup_ctrl = spi1.ctrl().read().bits();
        psram_set_op_mode(mode);
        psram_config_cmd(
            cmd,
            cmd_bit_len,
            addr,
            addr_bit_len,
            dummy_bits,
            mosi_data,
            mosi_bit_len,
            miso_data,
            miso_bit_len,
        );
        esp_rom_spi_cmd_start(
            1,
            miso_data,
            (miso_bit_len / 8) as u16,
            cs_mask,
            is_write_erase_operation,
        );

        spi1.user().write(|w| w.bits(backup_usr));
        spi1.user1().write(|w| w.bits(backup_usr1));
        spi1.user2().write(|w| w.bits(backup_usr2));
        spi1.ctrl().write(|w| w.bits(backup_ctrl));
    }
}

#[expect(clippy::too_many_arguments)]
#[ram(unstable(checked))]
fn psram_config_cmd(
    cmd: u16,
    cmd_bit_len: u16,
    addr: u32,
    addr_bit_len: u32,
    dummy_bits: u32,
    mosi_data: *const u8,
    mosi_bit_len: u32,
    miso_data: *mut u8,
    miso_bit_len: u32,
) {
    #[repr(C)]
    struct esp_rom_spi_cmd_t {
        cmd: u16,             // Command value
        cmd_bit_len: u16,     // Command byte length
        addr: *const u32,     // Point to address value
        addr_bit_len: u32,    // Address byte length
        tx_data: *const u32,  // Point to send data buffer
        tx_data_bit_len: u32, // Send data byte length.
        rx_data: *mut u32,    // Point to receive data buffer
        rx_data_bit_len: u32, // Recevie Data byte length.
        dummy_bit_len: u32,
    }

    unsafe extern "C" {
        /// Config the spi user command
        /// [`spi_num`] spi port
        /// [`pcmd`] pointer to accept the spi command struct
        fn esp_rom_spi_cmd_config(spi_num: u32, pcmd: *const esp_rom_spi_cmd_t);
    }

    let conf = esp_rom_spi_cmd_t {
        cmd,
        cmd_bit_len,
        addr: &addr,
        addr_bit_len,
        tx_data: mosi_data as *const u32,
        tx_data_bit_len: mosi_bit_len,
        rx_data: miso_data as *mut u32,
        rx_data_bit_len: miso_bit_len,
        dummy_bit_len: dummy_bits,
    };

    unsafe {
        esp_rom_spi_cmd_config(1, &conf);
    }
}

#[ram(unstable(checked))]
fn psram_set_op_mode(mode: CommandMode) {
    unsafe extern "C" {
        fn esp_rom_spi_set_op_mode(spi: u32, mode: u32);
    }

    const ESP_ROM_SPIFLASH_QIO_MODE: u32 = 0;
    const ESP_ROM_SPIFLASH_SLOWRD_MODE: u32 = 5;

    unsafe {
        match mode {
            CommandMode::PsramCmdQpi => {
                esp_rom_spi_set_op_mode(1, ESP_ROM_SPIFLASH_QIO_MODE);
                SPI1::regs().ctrl().modify(|_, w| w.fcmd_quad().set_bit());
            }
            CommandMode::PsramCmdSpi => {
                esp_rom_spi_set_op_mode(1, ESP_ROM_SPIFLASH_SLOWRD_MODE);
            }
        }
    }
}

/// Exits QPI mode.
#[ram(unstable(checked))]
fn psram_disable_qio_mode_spi1() {
    const PSRAM_EXIT_QMODE: u16 = 0xF5;
    const CS_PSRAM_SEL: u8 = 1 << 1;

    psram_exec_cmd(
        CommandMode::PsramCmdQpi,
        PSRAM_EXIT_QMODE,
        8, // command and command bit len
        0,
        0, // address and address bit len
        0, // dummy bit len
        core::ptr::null(),
        0, // tx data and tx bit len
        core::ptr::null_mut(),
        0,            // rx data and rx bit len
        CS_PSRAM_SEL, // cs bit mask
        false,        // whether is program/erase operation
    );
}

/// Enters QPI mode.
#[ram(unstable(checked))]
fn psram_enable_qio_mode_spi1() {
    const PSRAM_ENTER_QMODE: u16 = 0x35;
    const CS_PSRAM_SEL: u8 = 1 << 1;

    psram_exec_cmd(
        CommandMode::PsramCmdSpi,
        PSRAM_ENTER_QMODE,
        8, // command and command bit len
        0,
        0, // address and address bit len
        0, // dummy bit len
        core::ptr::null(),
        0, // tx data and tx bit len
        core::ptr::null_mut(),
        0,            // rx data and rx bit len
        CS_PSRAM_SEL, // cs bit mask
        false,        // whether is program/erase operation
    );
}

#[ram(unstable(checked))]
fn psram_set_cs_timing() {
    psram_ctrlr_ll_set_cs_hold::<PSRAM_QUAD_CS_HOLD_VAL>(PSRAM_CTRLR_LL_MSPI_ID_0);
    psram_ctrlr_ll_set_cs_setup::<PSRAM_QUAD_CS_SETUP_VAL>(PSRAM_CTRLR_LL_MSPI_ID_0);
    // #if CONFIG_SPIRAM_ECC_ENABLE
    //     psram_ctrlr_ll_set_ecc_cs_hold(PSRAM_CTRLR_LL_MSPI_ID_0,
    // PSRAM_QUAD_CS_ECC_HOLD_TIME_VAL); #endif
}

#[ram(unstable(checked))]
fn psram_gpio_config() {
    // CS1
    let cs1_io: u8 = super::PSRAM_CS_IO;
    if cs1_io == super::SPI_CS1_GPIO_NUM {
        unsafe {
            IO_MUX::regs()
                .gpio(cs1_io as usize)
                .modify(|_, w| w.mcu_sel().bits(super::FUNC_SPICS1_SPICS1));
        }
    } else {
        unsafe {
            esp_rom_gpio_connect_out_signal(cs1_io, super::SPICS1_OUT_IDX, false, false);

            IO_MUX::regs()
                .gpio(cs1_io as usize)
                .modify(|_, w| w.mcu_sel().bits(super::PIN_FUNC_GPIO));
        }
    }

    let wp_io: u8 = super::PSRAM_SPIWP_SD3_IO;
    // SOC_SPI_MEM_SUPPORT_CONFIG_GPIO_BY_EFUSE not supported

    // This ROM function will init both WP and HD pins.
    unsafe {
        esp_rom_spiflash_select_qio_pins(wp_io, 0);
    }
}

#[ram(unstable(checked))]
fn mspi_timing_enter_low_speed_mode(low_speed_clock_reg: u32) {
    // Here we are going to slow the SPI1 frequency to 20Mhz, so we need to set SPI1 din_num and
    // din_mode regs.
    //
    // Because SPI0 and SPI1 share the din_num and din_mode regs, so if we clear SPI1 din_num and
    // din_mode to 0, if the SPI0 flash module clock is still in high freq, it may not work
    // correctly.
    //
    // Therefore, here we need to slow both the SPI0 and SPI1 and related timing tuning regs to
    // 20Mhz configuration.
    //
    // Currently we only need to change these clocks on chips with timing tuning
    // Should be extended to other no-timing-tuning chips if needed. e.g.:
    // we still need to turn down Flash / PSRAM clock speed at a certain period of time
    super::mspi_timing_config_set_flash_clock(
        low_speed_clock_reg,
        MspiTimingSpeedMode::MspiTimingSpeedModeLowPerf,
    );
    super::mspi_timing_config_set_psram_clock(
        low_speed_clock_reg,
        MspiTimingSpeedMode::MspiTimingSpeedModeLowPerf,
    );

    #[cfg(psram_has_timing_tuning)]
    {
        tuning::mspi_timing_flash_config_clear_tuning_regs();
        tuning::mspi_timing_psram_config_clear_tuning_regs();
    }
}

// Every function here runs while the MSPI clocks and timing change. In that time, a read from
// flash can return wrong data. Each function must have `#[ram(unstable(checked))]`, so the link
// fails if it refers to flash.
// See <https://github.com/espressif/esp-idf/blob/383dda6c182e3dabf6355160166fe007df775629/components/esp_mspi/linker.lf#L30-L36>.
#[cfg(psram_has_timing_tuning)]
mod tuning {
    use procmacros::ram;

    use super::super::tuning::{
        mspi_timing_ll_set_flash_din_mode,
        mspi_timing_ll_set_flash_din_num,
        mspi_timing_ll_set_flash_extra_dummy,
        mspi_timing_ll_set_psram_din_mode,
        mspi_timing_ll_set_psram_din_num,
        mspi_timing_ll_set_psram_extra_dummy,
    };
    use crate::psram::PsramConfig;

    #[ram(unstable(checked))]
    pub(super) fn mspi_timing_psram_tuning() {
        // esp-idf will probe different settings and select a suitable one
        //
        // see mspi_timing_psram_tuning in
        // components\esp_hw_support\mspi_timing_tuning\mspi_timing_tuning.c
        //
        // for now we just use the user provided setting (which might be default settings)
    }

    #[ram(unstable(checked))]
    pub(super) fn mspi_timing_flash_config_clear_tuning_regs() {
        // bool control_both_mspi = true
        s_set_flash_din_mode_num(0, 0, 0); //SPI0 and SPI1 share the registers for flash din mode and num setting, so we only set SPI0's reg
        s_set_flash_extra_dummy(0, 0);

        s_set_flash_extra_dummy(1, 0);
    }

    #[ram(unstable(checked))]
    pub(super) fn mspi_timing_psram_config_clear_tuning_regs() {
        // bool control_both_mspi = true
        s_set_psram_din_mode_num(0, 0, 0);
        s_set_psram_extra_dummy(0, 0);
    }

    #[ram(unstable(checked))]
    fn s_set_flash_din_mode_num(mspi_id: u8, din_mode: u8, din_num: u8) {
        mspi_timing_ll_set_flash_din_mode(mspi_id, din_mode);
        mspi_timing_ll_set_flash_din_num(mspi_id, din_num);
    }

    #[ram(unstable(checked))]
    fn s_set_flash_extra_dummy(mspi_id: u8, extra_dummy: u8) {
        mspi_timing_ll_set_flash_extra_dummy(mspi_id, extra_dummy);
    }

    #[ram(unstable(checked))]
    fn s_set_psram_din_mode_num(mspi_id: u8, din_mode: u8, din_num: u8) {
        mspi_timing_ll_set_psram_din_mode(mspi_id, din_mode);
        mspi_timing_ll_set_psram_din_num(mspi_id, din_num);
    }

    #[ram(unstable(checked))]
    fn s_set_psram_extra_dummy(mspi_id: u8, extra_dummy: u8) {
        mspi_timing_ll_set_psram_extra_dummy(mspi_id, extra_dummy);
    }

    #[ram(unstable(checked))]
    pub(super) fn mspi_timing_flash_config_set_tuning_regs(cfg: &PsramConfig) {
        // bool control_both_mspi = true

        let timing_tuning_config = cfg.flash_tuning;

        // SPI0 and SPI1 share the registers for flash din mode and num setting, so we only set
        // SPI0's reg
        s_set_flash_din_mode_num(
            0,
            timing_tuning_config.spi_din_mode,
            timing_tuning_config.spi_din_num,
        );
        s_set_flash_extra_dummy(0, timing_tuning_config.extra_dummy_len);
        s_set_flash_extra_dummy(1, timing_tuning_config.extra_dummy_len);
    }

    #[ram(unstable(checked))]
    pub(super) fn mspi_timing_psram_config_set_tuning_regs(cfg: &PsramConfig) {
        // bool control_both_mspi = true

        let timing_tuning_config = cfg.ram_tuning;

        s_set_psram_din_mode_num(
            0,
            timing_tuning_config.spi_din_mode,
            timing_tuning_config.spi_din_num,
        );
        s_set_psram_extra_dummy(0, timing_tuning_config.extra_dummy_len);
    }
}
