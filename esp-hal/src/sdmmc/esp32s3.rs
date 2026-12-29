//! Module clock is engine-wide (`SdHostController::new`); per-slot card clock
//! is programmed by `EngineSession` on engine acquire.
use super::*;

pub fn chip_setup() {}

/// Programs the shared module clock register (divider, source, phases).
///
/// Field encodings differ per chip (see each chip's `sdmmc_ll`).
pub fn set_module_clock(source: ClockSource, div: u8) {
    // S3: l == period, h == high pulse, n == l; phase dout=90°, din=0°.
    let l = div - 1;
    let h = (div / 2).saturating_sub(1);
    let n = l;
    SDHOST::regs().clk_edge_sel().write(|w| {
        w.cclkin_edge_drv_sel().deg90();
        w.cclkin_edge_sam_sel().deg0();
        w.cclkin_edge_slf_sel().deg0();
        unsafe {
            w.ccllkin_edge_h().bits(h);
            w.ccllkin_edge_l().bits(l);
            w.ccllkin_edge_n().bits(n);
        }
        w.cclk_en().bit(matches!(source, ClockSource::Pll160m))
    });
}

pub fn set_input_delay_phase(phase: DelayPhase, _hz: u32) {
    SDHOST::regs().clk_edge_sel().modify(|_, w| match phase {
        DelayPhase::_0 => w.cclkin_edge_sam_sel().deg0(),
        DelayPhase::_1 => w.cclkin_edge_sam_sel().deg90(),
        DelayPhase::_2 => w.cclkin_edge_sam_sel().deg180(),
        DelayPhase::_3 => w.cclkin_edge_sam_sel().deg270(),
    });
}
