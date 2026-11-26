//! PSRAM driver for ESP32-S31.

use super::PsramSize;
use crate::{
    clock::ll::{ClockTree, MpllClkConfig, PsramFunctionClockConfig, PsramInstance},
    peripherals::{HP_SYS_CLKRST, MEMSPI2},
};

mod oct_hex;

pub(crate) use oct_hex::low_speed;

/// PSRAM configuration.
///
/// A change of the MPLL rate moves a started PSRAM to a new timing, with the caches suspended. See
/// [Optimization level](crate#optimization-level) for the build requirement.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[instability::unstable]
pub struct PsramConfig {
    /// Size of PSRAM to map. Default: `AutoDetect` via MR2 density.
    pub size: PsramSize,

    /// PSRAM timing parameters. Default: 200 MHz. 250 MHz needs the MPLL at 500 MHz.
    ///
    /// A change of the MPLL rate moves PSRAM on the MPLL to the preset for the new rate. The
    /// preset is [`PsramTimingParams::MHZ_200`] at 400 MHz and [`PsramTimingParams::MHZ_250`] at
    /// 500 MHz.
    ///
    /// With `code-in-psram`, PSRAM runs at 200 MHz from start-up, and this field is ignored. For
    /// 250 MHz, set `ClockConfig::mpll_clk` to 500 MHz.
    pub timing: PsramTimingParams,
    // TODO: ECC enable.
    // The MSPI0 controller has a ECC engine.
    // pub ecc: bool, // or any other enum.
}

/// PSRAM timing parameters.
///
/// These values should be tuned together with the source clock frequency. The source clock
/// frequency must be an integer multiple of the PSRAM frequency.
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PsramTimingParams {
    /// PSRAM clock source.
    pub clock_source: PsramFunctionClockConfig,

    /// Bus clock frequency in MHz. Must divide the source clock evenly.
    pub clock: u32,

    /// MR0.read_latency field value (cycles = 2 * value + 6).
    pub mr0_rl: u8,

    /// MR4.wr_latency field value.
    pub mr4_wl: u8,

    /// Reads dummy length in bits for sync data reads (cache path).
    ///
    /// For `N` dummy bits, set this field to `N - 1`. The register-read dummy of the direct
    /// command path (MSPI3) is `(rd_dummy_bits - 1) / 2` bits.
    pub rd_dummy_bits: u8,

    /// Writes dummy length in bits for sync data writes (cache path).
    ///
    /// For `N` dummy bits, set this field to `N - 1`.
    pub wr_dummy_bits: u8,
}

impl Default for PsramTimingParams {
    fn default() -> Self {
        Self::MHZ_200
    }
}

impl PsramTimingParams {
    /// Preset for 20 MHz clock speed.
    pub const MHZ_20: Self = Self {
        clock_source: PsramFunctionClockConfig::Mpll,
        clock: 20,
        mr0_rl: 2,
        mr4_wl: 2,
        rd_dummy_bits: 17,
        wr_dummy_bits: 7,
    };

    /// Preset for 80 MHz clock speed.
    pub const MHZ_80: Self = Self {
        clock_source: PsramFunctionClockConfig::Mpll,
        clock: 80,
        mr0_rl: 2,
        mr4_wl: 2,
        rd_dummy_bits: 17,
        wr_dummy_bits: 7,
    };

    /// Preset for 125 MHz clock speed.
    pub const MHZ_125: Self = Self {
        clock_source: PsramFunctionClockConfig::Mpll,
        clock: 125,
        mr0_rl: 2,
        mr4_wl: 2,
        rd_dummy_bits: 17,
        wr_dummy_bits: 7,
    };

    /// Preset for 200 MHz clock speed.
    pub const MHZ_200: Self = Self {
        clock_source: PsramFunctionClockConfig::Mpll,
        clock: 200,
        mr0_rl: 4,
        mr4_wl: 1,
        rd_dummy_bits: 25,
        wr_dummy_bits: 11,
    };

    /// Preset for 250 MHz clock speed.
    pub const MHZ_250: Self = Self {
        clock_source: PsramFunctionClockConfig::Mpll,
        clock: 250,
        mr0_rl: 6,
        mr4_wl: 3,
        rd_dummy_bits: 33,
        wr_dummy_bits: 15,
    };
}

/// Initializes PSRAM.
#[cfg(not(code_in_psram))]
#[crate::ram]
pub(crate) fn init_psram(config: &mut PsramConfig) -> bool {
    // Module clock + clock source
    enable_psram_mspi();
    reset_psram_mspi();

    ClockTree::with(|clocks| {
        PsramInstance::Psram.configure_function_clock(clocks, config.timing.clock_source);
        PsramInstance::Psram.request_function_clock(clocks);
    });

    // Controller + PHY pad bring-up.
    if !oct_hex::set_bus_clock(config.timing.clock) {
        // PSRAM did not start, so a later change of the MPLL rate must not retime it.
        ClockTree::with(|clocks| PsramInstance::Psram.release_function_clock(clocks));
        return false;
    }
    start_chip(&config.timing);

    if config.size.is_auto() {
        config.size = PsramSize::Size(oct_hex::psram_detect_size(&config.timing));
    }

    // basic AXI configuration here
    oct_hex::configure_psram_mspi(&config.timing, false);
    oct_hex::mmu_map_psram(config.size.get());

    true
}

/// Brings up the controller's DLL and pads, and the PSRAM chip at `timing`, once the bus clock is
/// set.
#[inline(always)]
fn start_chip(timing: &PsramTimingParams) {
    oct_hex::enable_dll();
    oct_hex::psram_pad_init(false); // required for DDR strobe latch
    oct_hex::set_cs_timing();

    // SoC MR init (via MSPI3 SPI direct)
    oct_hex::init_mr_registers(timing, false);
}

#[cfg(not(code_in_psram))]
pub(crate) fn map_psram(config: PsramConfig) -> core::ops::Range<usize> {
    let start = super::EXTMEM_ORIGIN;
    start..start + config.size.get()
}

#[inline(always)]
fn enable_psram_mspi() {
    HP_SYS_CLKRST::regs()
        .psram_ctrl0()
        .modify(|_, w| w.sys_clk_en().set_bit());
}

#[inline(always)]
fn reset_psram_mspi() {
    HP_SYS_CLKRST::regs().psram_ctrl0().modify(|_, w| {
        w.axi_rst_en().set_bit();
        w.apb_rst_en().set_bit()
    });
    HP_SYS_CLKRST::regs().psram_ctrl0().modify(|_, w| {
        w.axi_rst_en().clear_bit();
        w.apb_rst_en().clear_bit()
    });
}

/// Returns the timing of PSRAM on an MPLL at `mpll`: the preset at half the MPLL rate.
const fn timing_for_mpll(mpll: MpllClkConfig) -> PsramTimingParams {
    match mpll {
        MpllClkConfig::_400 => PsramTimingParams::MHZ_200,
        MpllClkConfig::_500 => PsramTimingParams::MHZ_250,
    }
}

/// Moves the running MPLL to `mpll`, and PSRAM, which runs from the MPLL, to the timing for the
/// new rate.
///
/// No code can run from flash or PSRAM until PSRAM runs at the new timing. So the other core is
/// parked until then. The other core must not wait for the clock tree lock with its interrupts
/// masked. Otherwise it never answers the park request.
///
/// A cache freeze does not replace the park. During a retime under a freeze, a PSRAM read of the
/// other core can miss the data cache. That read never ends.
pub(crate) fn follow_mpll_rate(mpll: MpllClkConfig) {
    crate::needs_optimized_build("Changing the MPLL rate under a running PSRAM");
    let _stopped = OtherCoreStopped::new();
    retime(timing_for_mpll(mpll), mpll);
}

/// Parks the other core, if it runs code of this program, until the guard drops.
///
/// The caller holds the clock tree lock, so the interrupts of this core are already masked.
struct OtherCoreStopped {
    parked: Option<crate::system::Cpu>,
}

impl OtherCoreStopped {
    fn new() -> Self {
        Self {
            parked: crate::system::Cpu::other().find(|&core| crate::system::multi_core::park(core)),
        }
    }
}

impl Drop for OtherCoreStopped {
    fn drop(&mut self) {
        if let Some(core) = self.parked {
            crate::system::multi_core::unpark(core);
        }
    }
}

/// Moves PSRAM to `new`, and the MPLL to `mpll`, with the caches suspended.
///
/// The controller's read dummy gives the running timing. A faster timing has a longer read dummy.
/// The latencies change while the bus runs at the lower of the two clocks, where the longer
/// latencies also work. The DLL gets no settle time after the clock returns, as in the light-sleep
/// wake ([`pmu_sleep_finish`](crate::rtc_cntl::sleep::pmu_sleep_finish)). A constant in flash or
/// PSRAM cannot be read with the caches suspended, so the timing is passed by value.
#[crate::ram(unstable(checked))]
fn retime(new: PsramTimingParams, mpll: MpllClkConfig) {
    let _caches = crate::soc::cache::CacheGuard::suspend();
    wait_for_idle();

    let old_rd_dummy_bits = rd_dummy_bits();
    let faster = new.rd_dummy_bits > old_rd_dummy_bits;
    if faster {
        set_latencies(old_rd_dummy_bits, &new);
    }
    // PSRAM moves to XTAL_CLK with its clock gated while the MPLL changes.
    HP_SYS_CLKRST::regs().psram_ctrl0().modify(|_, w| unsafe {
        w.clk_src_sel().bits(0);
        w.core_clk_en().clear_bit();
        w.pll_clk_en().clear_bit()
    });
    crate::soc::clocks::set_mpll_rate(mpll);
    // The presets divide their MPLL rates, see `timing_for_mpll`.
    let _ = oct_hex::set_bus_clock_from(mpll.value() / 1_000_000, new.clock);
    HP_SYS_CLKRST::regs().psram_ctrl0().modify(|_, w| unsafe {
        w.clk_src_sel().bits(1);
        w.pll_clk_en().set_bit();
        w.core_clk_en().set_bit()
    });
    if !faster {
        set_latencies(old_rd_dummy_bits, &new);
    }
}

/// Returns the read dummy of the running timing, from PSRAM_MSPI0.
#[inline(always)]
fn rd_dummy_bits() -> u8 {
    MEMSPI2::regs()
        .cache_sctrl()
        .read()
        .sram_rdummy_cyclelen()
        .bits()
}

/// Waits until the PSRAM controller ends every transaction.
#[inline(always)]
pub(crate) fn wait_for_idle() {
    // Bits 26–31 are the six FIFO-empty bits.
    const ALL_TRANSACTION_DONE: u32 = 0xfc00_0000;
    while MEMSPI2::regs().smem_axi_addr_ctrl().read().bits() != ALL_TRANSACTION_DONE {}
}

/// Moves the chip and the controller to `new`'s latencies. `old_rd_dummy_bits` is the read dummy
/// of the running timing.
#[inline(always)]
fn set_latencies(old_rd_dummy_bits: u8, new: &PsramTimingParams) {
    retime_mr_registers(old_rd_dummy_bits, new);
    oct_hex::configure_psram_mspi(new, false);
}

/// Moves a running chip to `new`'s read and write latencies. A new read latency changes the dummy
/// that a register read needs. So both mode registers are read first, with the register dummy that
/// follows from `old_rd_dummy_bits`.
#[inline(always)]
fn retime_mr_registers(old_rd_dummy_bits: u8, new: &PsramTimingParams) {
    let dummy_bits = oct_hex::reg_dummy_bits(old_rd_dummy_bits);
    let (mr0, mr1) = oct_hex::psram_mr_read(dummy_bits, oct_hex::MR_ADDR_MR0_MR1);
    let (mr4, mr5) = oct_hex::psram_mr_read(dummy_bits, oct_hex::MR_ADDR_MR4_MR5);
    oct_hex::psram_mr_write(
        oct_hex::MR_ADDR_MR4_MR5,
        (mr4 & !(0x7 << 5)) | ((new.mr4_wl & 0x7) << 5),
        mr5,
    );
    oct_hex::psram_mr_write(
        oct_hex::MR_ADDR_MR0_MR1,
        (mr0 & !(0x7 << 2)) | ((new.mr0_rl & 0x7) << 2),
        mr1,
    );
}

#[cfg(code_in_psram)]
pub(crate) use start::*;

/// The chip's parts of the start-up in [`super::code_in_psram`]. Every function here must be
/// inlined into `code_in_psram::start`, because `.text` and `.rodata` are not in PSRAM yet.
#[cfg(code_in_psram)]
mod start {
    use super::*;
    use crate::{
        private::panic_free::stop,
        soc::{CACHE_MAP_L1_DCACHE, CACHE_MAP_L1_ICACHE_0, CACHE_MAP_L1_ICACHE_1},
        system::Cpu,
    };

    /// The start-up's MPLL rate, for PSRAM at 200 MHz. `ClockConfig::mpll_clk` can change it in
    /// `esp_hal::init`.
    const MPLL: MpllClkConfig = MpllClkConfig::_400;
    /// The preset for the start-up's MPLL rate.
    const TIMING: PsramTimingParams = timing_for_mpll(MPLL);

    #[inline(always)]
    pub(crate) fn cache_writeback(addr: u32, size: u32) {
        crate::soc::writeback_cache_addr_unprotected(addr, size);
    }

    #[inline(always)]
    pub(crate) fn cache_invalidate(addr: u32, size: u32) {
        crate::soc::invalidate_cache_addr_unprotected(
            CACHE_MAP_L1_ICACHE_0 | CACHE_MAP_L1_ICACHE_1 | CACHE_MAP_L1_DCACHE,
            addr,
            size,
        );
    }

    /// Invalidates the instruction caches over `addr..addr + size`. The data cache lines of the
    /// copy are already written back, so only the instruction caches can hold stale code.
    #[inline(always)]
    pub(crate) fn cache_invalidate_code(addr: u32, size: u32) {
        crate::soc::invalidate_cache_addr_unprotected(
            CACHE_MAP_L1_ICACHE_0 | CACHE_MAP_L1_ICACHE_1,
            addr,
            size,
        );
    }

    /// Holds core 1 in reset if the start-up runs on core 0, so that one core runs during the
    /// start-up. The ROM can start the program on either core, see `pre_init`.
    #[inline(always)]
    pub(crate) fn park_other_core() {
        if Cpu::current() == Cpu::ProCpu {
            HP_SYS_CLKRST::regs().hpcore1_ctrl0().modify(|_, w| {
                w.core1_cpu_clk_en().clear_bit();
                w.core1_clic_clk_en().clear_bit();
                w.core1_global_rst_en().set_bit()
            });
        }
    }

    /// Starts the MPLL and PSRAM through the clock tree, and maps PSRAM page i at window page i.
    /// Returns the PSRAM size.
    ///
    /// PSRAM holds its function clock, and through it the MPLL, for the life of the program.
    #[inline(always)]
    pub(crate) fn start_psram() -> usize {
        // SAFETY: one core runs, because the other core is in reset. This core's interrupts are
        // masked, and `main` has not started, so no `ClockTree::with` is active. `clocks` does not
        // leave this function.
        let clocks = unsafe { ClockTree::unlocked() };
        crate::soc::clocks::mpll_clk_early_init(clocks, MPLL);
        enable_psram_mspi();
        reset_psram_mspi();
        PsramInstance::Psram.function_clock_early_init_mpll(clocks);
        // The presets divide their MPLL rates, see `timing_for_mpll`.
        let _ = oct_hex::set_bus_clock_from(MPLL.value() / 1_000_000, TIMING.clock);
        super::start_chip(&TIMING);
        let Ok(size) = oct_hex::try_psram_detect_size(&TIMING) else {
            stop();
        };
        oct_hex::configure_psram_mspi(&TIMING, false);
        oct_hex::mmu_map_psram(size);
        size
    }
}
