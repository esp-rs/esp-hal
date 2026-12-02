#[cfg(not(code_in_psram))]
use core::ops::Range;

#[cfg(not(code_in_psram))]
use super::EXTMEM_ORIGIN;
use super::PsramSize;
use crate::{
    peripherals::{CACHE, SPI0, SPI1},
    psram::implem::quad::MspiTimingSpeedMode,
};

mod quad;

use procmacros::ram;
use quad::CommandMode;

const FUNC_SPICS1_SPICS1: u8 = 0;
const PIN_FUNC_GPIO: u8 = 1;

cfg_select! {
    esp32c61 => {
        const PSRAM_CS_IO: u8 = 14;
        const SPI_CS1_GPIO_NUM: u8 = 14;
        const SPICS1_OUT_IDX: u8 = 102;
        const PSRAM_SPIWP_SD3_IO: u8 = 17;
    }
    esp32c5 => {
        const PSRAM_CS_IO: u8 = 15;
        const SPI_CS1_GPIO_NUM: u8 = 15;
        const SPICS1_OUT_IDX: u8 = 101;
        const PSRAM_SPIWP_SD3_IO: u8 = 18;
    }
    esp32h4 => {
        const PSRAM_CS_IO: u8 = 6;
        const SPI_CS1_GPIO_NUM: u8 = 6;
        const SPICS1_OUT_IDX: u8 = 102;
        const PSRAM_SPIWP_SD3_IO: u8 = 9;
    }
    _ => {}
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum PsramLlCsIdT {
    PsramLlCsId0,
    PsramLlCsId1,
}

#[cfg(any(esp32c5, esp32c61))]
mod chip {
    use super::{CACHE, MspiTimingSpeedMode};

    /// Frequency of flash memory
    #[derive(Copy, Clone, Debug, Default, PartialEq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub enum FlashFreq {
        /// Flash frequency 40 MHz
        FlashFreq40m = 40,
        /// Flash frequency 80 MHz
        #[default]
        FlashFreq80m = 80,
    }

    #[cfg(not(code_in_psram))]
    impl FlashFreq {
        pub(super) const fn mhz(&self) -> u32 {
            match self {
                FlashFreq::FlashFreq40m => 40,
                FlashFreq::FlashFreq80m => 80,
            }
        }
    }

    /// Frequency of PSRAM memory
    #[derive(Copy, Clone, Debug, Default, PartialEq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub enum SpiRamFreq {
        /// PSRAM frequency 40 MHz
        Freq40m = 40,
        /// PSRAM frequency 80 MHz. Default.
        #[default]
        Freq80m = 80,
    }

    impl SpiRamFreq {
        pub(crate) fn need_timing_tuning(&self) -> bool {
            *self != SpiRamFreq::Freq40m
        }

        pub(super) const fn mhz(&self) -> u32 {
            match self {
                SpiRamFreq::Freq40m => 40,
                SpiRamFreq::Freq80m => 80,
            }
        }
    }

    #[inline(always)]
    pub(super) const fn core_clock_for_mode(_speed_mode: MspiTimingSpeedMode) -> u32 {
        // in all cases (low and high speed) we use an MSPI clock of 80 MHz on this target
        80
    }

    // The clock tree sets the core clock.
    #[cfg(soc_has_clock_node_mspi_function_clock)]
    #[inline(always)]
    pub(crate) fn mspi_timing_ll_set_core_clock(_core_clk_mhz: u32) {}

    /// Sets MSPI_FAST_CLK's high-speed divider (valid when SOC_ROOT clock source is PLL).
    #[cfg(not(soc_has_clock_node_mspi_function_clock))]
    #[inline(always)]
    pub(crate) fn mspi_timing_ll_set_core_clock(core_clk_mhz: u32) {
        let divider = match core_clk_mhz {
            80 => 6,
            _ => panic!("Invalid core clock"),
        };

        crate::peripherals::PCR::regs()
            .mspi_clk_conf()
            .modify(|_, w| unsafe { w.mspi_fast_div_num().bits(divider - 1) });
    }

    #[inline(always)]
    pub(super) fn enable_cache_buses() {
        CACHE::regs().cache_ctrl().modify(|_, w| {
            w.cache_shut_bus0().clear_bit();
            w.cache_shut_bus1().clear_bit()
        });
    }
}

#[cfg(esp32h4)]
mod chip {
    use super::{CACHE, MspiTimingSpeedMode};

    /// Frequency of flash memory
    #[derive(Copy, Clone, Debug, Default, PartialEq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub enum FlashFreq {
        /// Flash frequency 32 MHz
        FlashFreq32m = 32,
        /// Flash frequency 64 MHz
        #[default]
        FlashFreq64m = 64,
    }

    impl FlashFreq {
        pub(super) const fn mhz(&self) -> u32 {
            match self {
                FlashFreq::FlashFreq32m => 32,
                FlashFreq::FlashFreq64m => 64,
            }
        }
    }

    /// Frequency of PSRAM memory
    #[derive(Copy, Clone, Debug, Default, PartialEq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub enum SpiRamFreq {
        /// PSRAM frequency 32 MHz
        Freq32m = 32,
        /// PSRAM frequency 64 MHz. Default.
        #[default]
        Freq64m = 64,
    }

    impl SpiRamFreq {
        pub(super) const fn mhz(&self) -> u32 {
            match self {
                SpiRamFreq::Freq32m => 32,
                SpiRamFreq::Freq64m => 64,
            }
        }
    }

    pub(super) const fn core_clock_for_mode(_speed_mode: MspiTimingSpeedMode) -> u32 {
        64
    }

    // The bootloader sets XTAL_X2_CLK as the MSPI core clock. Flash also uses this clock.
    #[inline(always)]
    pub(crate) fn mspi_timing_ll_set_core_clock(_core_clk_mhz: u32) {}

    pub(super) fn enable_cache_buses() {
        // Each core has its own instruction and data bus.
        CACHE::regs().l1_icache_ctrl().modify(|_, w| {
            w.l1_icache_shut_ibus0().clear_bit();
            w.l1_icache_shut_ibus1().clear_bit()
        });
        CACHE::regs().l1_dcache_ctrl().modify(|_, w| {
            w.l1_dcache_shut_dbus0().clear_bit();
            w.l1_dcache_shut_dbus1().clear_bit()
        });
    }
}

pub use chip::{FlashFreq, SpiRamFreq};
use chip::{core_clock_for_mode, enable_cache_buses, mspi_timing_ll_set_core_clock};
#[cfg(soc_has_clock_node_mspi_function_clock)]
pub(crate) use clock_tree::set_core_clock;
#[cfg(psram_has_timing_tuning)]
pub use tuning::MspiTimingTuningParam;

/// PSRAM configuration
///
/// [`Psram::new`](super::Psram::new) runs the PSRAM start-up, which changes the MSPI clocks. An
/// interrupt handler in flash must not run in that time, so `Psram::new` must be called before any
/// interrupt is enabled. See [Optimization level](crate#optimization-level) for the build
/// requirement.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PsramConfig {
    /// PSRAM size
    pub size: PsramSize,
    /// Frequency of flash memory
    pub flash_frequency: FlashFreq,
    /// Flash timing tuning configuration.
    /// Used as needed.
    #[cfg(psram_has_timing_tuning)]
    pub flash_tuning: MspiTimingTuningParam,
    /// Frequency of PSRAM memory
    pub ram_frequency: SpiRamFreq,
    /// PSRAM timing tuning configuration.
    /// Used as needed.
    #[cfg(psram_has_timing_tuning)]
    pub ram_tuning: MspiTimingTuningParam,
}

/// The flash and PSRAM frequency while the start-up changes the timing.
const LOW_SPEED_MHZ: u32 = 20;

/// Initializes PSRAM to be used for data.
#[cfg(not(code_in_psram))]
#[procmacros::ram]
pub(crate) fn init_psram(config: &mut PsramConfig) -> bool {
    crate::needs_optimized_build("Starting PSRAM");
    // The register setters keep only the bits of each field, so a value out of range must fail
    // here, before the MSPI timing changes. The start-up writes the values only when the PSRAM
    // frequency needs timing tuning.
    #[cfg(psram_has_timing_tuning)]
    if config.ram_frequency.need_timing_tuning() {
        for param in [config.flash_tuning, config.ram_tuning] {
            assert!(param.spi_din_mode <= 7);
            assert!(param.spi_din_num <= 3);
        }
    }

    // The division and its assertion have panic paths in flash, so the clock register values are
    // calculated before the start-up changes the MSPI clocks.
    let low_speed = clock_reg(
        LOW_SPEED_MHZ,
        MspiTimingSpeedMode::MspiTimingSpeedModeLowPerf,
    );
    let flash = clock_reg(
        config.flash_frequency.mhz(),
        MspiTimingSpeedMode::MspiTimingSpeedModeNormalPerf,
    );
    let psram = clock_reg(
        config.ram_frequency.mhz(),
        MspiTimingSpeedMode::MspiTimingSpeedModeNormalPerf,
    );
    #[cfg(soc_has_clock_node_mspi_function_clock)]
    clock_tree::request_core_clock();

    match quad::psram_init(config, low_speed, flash, psram) {
        quad::ChipId::NotRead => {}
        quad::ChipId::Unknown(id) => {
            warn!(
                "Unknown PSRAM chip ID: {:x}. PSRAM chip not found or not supported. Check if ESP_HAL_CONFIG_PSRAM_MODE is configured correctly.",
                id
            );
            return true;
        }
        quad::ChipId::Known { id, density, size } => {
            info!("Detected PSRAM chip id = {:x}", id);
            info!("Detected PSRAM chip density = {}", density);
            info!("PSRAM size is {}", size);
        }
    }

    info!(
        "PSRAM clock {} MHz, flash clock {} MHz",
        config.ram_frequency.mhz(),
        config.flash_frequency.mhz()
    );

    true
}

#[cfg(not(code_in_psram))]
#[procmacros::ram]
pub(crate) fn map_psram(config: PsramConfig) -> Range<usize> {
    const MMU_PAGE_SIZE: u32 = property!("mmu.page_size");
    const FLASH_MMU_TABLE_SIZE: u32 = property!("mmu.entry_num");

    fn select_mmu_entry(entry_id: u32) {
        SPI0::regs()
            .mmu_item_index()
            .write(|w| unsafe { w.mmu_item_index().bits(entry_id) });
    }

    fn mmu_entry_is_valid(entry_id: u32) -> bool {
        select_mmu_entry(entry_id);
        SPI0::regs().mmu_item_content().read().valid().bit()
    }

    fn write_psram_mmu_entry(entry_id: u32, page: u16) {
        select_mmu_entry(entry_id);
        SPI0::regs().mmu_item_content().write(|w| {
            unsafe { w.paddr().bits(page) };
            w.access_spiram().set_bit();
            w.valid().set_bit()
        });
    }

    // calculate the PSRAM start address to map
    // the linker scripts can produce a gap between mapped IROM and DROM segments
    // bigger than a flash page - i.e. we will see an unmapped memory slot
    // start from the end and find the last mapped flash page
    let mut mapped_pages = 0;

    // the bootloader is using the last page to access flash internally
    // (e.g. to read the app descriptor) so we just skip that
    for i in (0..(FLASH_MMU_TABLE_SIZE - 1)).rev() {
        if mmu_entry_is_valid(i) {
            mapped_pages = i + 1;
            break;
        }
    }
    let start = EXTMEM_ORIGIN as u32 + (MMU_PAGE_SIZE * mapped_pages);
    debug!("PSRAM start address = {:x}", start);

    for i in 0..config.size.get() as u32 / MMU_PAGE_SIZE {
        write_psram_mmu_entry(i + mapped_pages, i as u16);
    }

    enable_cache_buses();

    start as usize..start as usize + config.size.get()
}

/// The MSPI core clock in the clock tree.
#[cfg(soc_has_clock_node_mspi_function_clock)]
mod clock_tree {
    use procmacros::ram;

    #[cfg(not(code_in_psram))]
    use crate::soc::clocks::{ClockTree, MspiInstance};
    use crate::{
        peripherals::PCR,
        soc::{
            cache::CacheGuard,
            clocks::{MspiFunctionClockConfig, MspiFunctionClockSclk},
        },
    };

    /// Configures the MSPI core clock in the clock tree and requests it. PSRAM holds the clock for
    /// the life of the program. The request selects the PLL if the bootloader did not.
    #[cfg(not(code_in_psram))]
    pub(crate) fn request_core_clock() {
        ClockTree::with(|clocks| {
            let mspi = MspiInstance::Spi0;
            let config = MspiFunctionClockConfig::new(MspiFunctionClockSclk::PllF480m, 5);
            mspi.configure_function_clock(clocks, config);
            mspi.request_function_clock(clocks);
        });
    }

    #[inline(always)]
    pub(crate) fn set_core_clock(config: MspiFunctionClockConfig) {
        crate::needs_optimized_build("Changing the MSPI clock");
        let sel = match config.sclk() {
            MspiFunctionClockSclk::Xtal => 0,
            MspiFunctionClockSclk::RcFast => 1,
            MspiFunctionClockSclk::PllF480m => 2,
        };
        write_core_clock(sel, config.div_num() as u8);
    }

    // Flash and PSRAM run from this clock, so a change suspends the caches.
    #[ram(unstable(checked))]
    fn write_core_clock(sel: u8, div_num: u8) {
        let conf = PCR::regs().mspi_clk_conf().read();
        if conf.mspi_func_clk_sel().bits() == sel && conf.mspi_fast_div_num().bits() == div_num {
            return;
        }
        let _caches = CacheGuard::suspend();
        PCR::regs().mspi_clk_conf().modify(|_, w| unsafe {
            w.mspi_func_clk_sel().bits(sel);
            w.mspi_fast_div_num().bits(div_num)
        });
    }
}

#[cfg(code_in_psram)]
pub(crate) use start::*;

/// The chip's parts of the start-up in [`super::code_in_psram`]. Every function here must be
/// inlined into `code_in_psram::start`, because `.text` is not in PSRAM yet.
#[cfg(code_in_psram)]
mod start {
    use super::*;
    use crate::{
        private::panic_free::stop,
        soc::clocks::{ClockTree, MspiFunctionClockConfig, MspiFunctionClockSclk, MspiInstance},
    };

    const LOW_SPEED_CLOCK_REG: u32 = clock_reg(
        LOW_SPEED_MHZ,
        MspiTimingSpeedMode::MspiTimingSpeedModeLowPerf,
    );
    const PSRAM_CLOCK_REG: u32 = clock_reg(
        SpiRamFreq::Freq80m.mhz(),
        MspiTimingSpeedMode::MspiTimingSpeedModeNormalPerf,
    );

    #[inline(always)]
    pub(crate) fn cache_writeback(addr: u32, size: u32) {
        unsafe { crate::soc::cache_writeback_addr(addr, size) };
    }

    #[inline(always)]
    pub(crate) fn cache_invalidate(addr: u32, size: u32) {
        unsafe { crate::soc::cache_invalidate_addr(addr, size) };
    }

    /// Starts the MSPI core clock through the clock tree, and then PSRAM. Returns the PSRAM size.
    ///
    /// PSRAM holds the MSPI core clock, and through it the PLL, for the life of the program.
    #[inline(always)]
    pub(crate) fn start_psram() -> usize {
        // SAFETY: one core runs, its interrupts are masked, and `main` has not started, so no
        // `ClockTree::with` is active. `clocks` does not leave this function.
        let clocks = unsafe { ClockTree::unlocked() };
        MspiInstance::Spi0.function_clock_early_init_pll_f480m(
            clocks,
            const { MspiFunctionClockConfig::new(MspiFunctionClockSclk::PllF480m, 5) },
        );
        // Flash keeps the clock and the timing that the bootloader set. The bootloader does not
        // tune the flash timing.
        let mut config = PsramConfig {
            flash_tuning: const {
                MspiTimingTuningParam {
                    spi_din_mode: 0,
                    spi_din_num: 0,
                    extra_dummy_len: 0,
                }
            },
            ..PsramConfig::default()
        };
        let flash_clock_reg = SPI0::regs().clock().read().bits();
        let chip_id = quad::psram_init(
            &mut config,
            LOW_SPEED_CLOCK_REG,
            flash_clock_reg,
            PSRAM_CLOCK_REG,
        );
        let quad::ChipId::Known { size, .. } = chip_id else {
            stop();
        };
        enable_cache_buses();
        size
    }
}

mod ctrlr_ll {
    use super::*;

    pub(crate) const PSRAM_CTRLR_LL_MSPI_ID_0: u32 = 0;

    #[inline(always)]
    pub(crate) fn psram_ctrlr_ll_set_cs_hold<const HOLD: u8>(_mspi_id: u32) {
        SPI0::regs().smem_ac().modify(|_, w| {
            w.smem_cs_hold().set_bit();
            unsafe {
                w.smem_cs_hold_time().bits(const { HOLD - 1 });
            }
            w
        });
    }

    #[inline(always)]
    pub(crate) fn psram_ctrlr_ll_set_cs_setup<const SETUP: u8>(_mspi_id: u32) {
        SPI0::regs().smem_ac().modify(|_, w| {
            w.smem_cs_setup().set_bit();
            unsafe {
                w.smem_cs_setup_time().bits(const { SETUP - 1 });
            }
            w
        });
    }

    /// Enables splitting a PSRAM access that crosses a page of the PSRAM chip.
    #[inline(always)]
    pub(crate) fn psram_ctrlr_ll_enable_split_trans(_mspi_id: u32, enable: bool) {
        SPI0::regs()
            .smem_ac()
            .modify(|_, w| w.smem_split_trans_en().bit(enable));
    }

    /// The page size of the PSRAM chip. The discriminant is the `smem_page_size` value.
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub(crate) enum PsramPageSize {
        Size512  = 1,
        Size1024 = 2,
    }

    #[inline(always)]
    pub(crate) fn psram_ctrlr_ll_set_page_size(_mspi_id: u32, page_size: PsramPageSize) {
        SPI0::regs()
            .smem_ecc_ctrl()
            .modify(|_, w| unsafe { w.smem_page_size().bits(page_size as u8) });
    }

    #[inline(always)]
    pub(crate) fn psram_ctrlr_ll_set_read_mode(mspi_id: u32, read_mode: CommandMode) {
        assert!(mspi_id == 0);

        SPI0::regs().cache_sctrl().modify(|_, w| {
            w.usr_sram_dio().bit(read_mode == CommandMode::PsramCmdSpi);
            w.usr_sram_qio().bit(read_mode == CommandMode::PsramCmdQpi);
            w
        });
    }

    /// Sets PSRAM write cmd.
    #[inline(always)]
    pub(crate) fn psram_ctrlr_ll_set_wr_cmd<const BITS: u8>(_mspi_id: u32, cmd_val: u32) {
        SPI0::regs()
            .cache_sctrl()
            .modify(|_, w| w.cache_sram_usr_wcmd().set_bit());

        SPI0::regs().sram_dwr_cmd().modify(|_, w| {
            unsafe { w.cache_sram_usr_wr_cmd_bitlen().bits(const { BITS - 1 }) };
            unsafe { w.cache_sram_usr_wr_cmd_value().bits(cmd_val as u16) };
            w
        });
    }

    /// Sets PSRAM read cmd.
    #[inline(always)]
    pub(crate) fn psram_ctrlr_ll_set_rd_cmd<const BITS: u8>(_mspi_id: u32, cmd_val: u32) {
        SPI0::regs()
            .cache_sctrl()
            .modify(|_, w| w.cache_sram_usr_rcmd().set_bit());

        SPI0::regs().sram_drd_cmd().modify(|_, w| {
            unsafe { w.cache_sram_usr_rd_cmd_bitlen().bits(const { BITS - 1 }) };
            unsafe { w.cache_sram_usr_rd_cmd_value().bits(cmd_val as u16) };
            w
        });
    }

    /// Sets PSRAM addr bitlen.
    #[inline(always)]
    pub(crate) fn psram_ctrlr_ll_set_addr_bitlen<const BITS: u8>(_mspi_id: u32) {
        SPI0::regs()
            .cache_sctrl()
            .modify(|_, w| unsafe { w.sram_addr_bitlen().bits(const { BITS - 1 }) });
    }

    /// Sets PSRAM read dummy.
    #[inline(always)]
    pub(crate) fn psram_ctrlr_ll_set_rd_dummy<const CYCLES: u8>(_mspi_id: u32) {
        SPI0::regs().cache_sctrl().modify(|_, w| {
            w.usr_rd_sram_dummy().set_bit();
            unsafe { w.sram_rdummy_cyclelen().bits(const { CYCLES - 1 }) };
            w
        });
    }

    /// Selects which pin to use for the psram.
    #[inline(always)]
    pub(crate) fn psram_ctrlr_ll_set_cs_pin(_mspi_id: u32, cs_id: PsramLlCsIdT) {
        SPI1::regs().misc().modify(|_, w| {
            w.cs0_dis().bit(cs_id == PsramLlCsIdT::PsramLlCsId0);
            w.cs1_dis().bit(cs_id == PsramLlCsIdT::PsramLlCsId1);
            w
        });
    }
}

/// Returns the clock register value that divides the MSPI core clock of `speed_mode` to
/// `freq_mhz`.
const fn clock_reg(freq_mhz: u32, speed_mode: MspiTimingSpeedMode) -> u32 {
    let freqdiv: u32 = core_clock_for_mode(speed_mode) / freq_mhz;
    // The `assert!` of `fmt.rs` is not const.
    core::assert!(freqdiv > 0);
    mspi_timing_ll_calculate_clock_reg(freqdiv)
}

#[ram(unstable(checked))]
fn mspi_timing_config_set_flash_clock(reg_val: u32, speed_mode: MspiTimingSpeedMode) {
    // SPI0 and SPI1 share the register for core clock. So we only set SPI0 here.
    mspi_timing_ll_set_core_clock(core_clock_for_mode(speed_mode));

    mspi_timing_ll_set_flash_clock(0, reg_val);
    mspi_timing_ll_set_flash_clock(1, reg_val);
}

/// Calculates spi_flash clock frequency division parameters for register.
#[inline(always)]
const fn mspi_timing_ll_calculate_clock_reg(clkdiv: u32) -> u32 {
    if clkdiv == 1 {
        1 << 31
    } else {
        (clkdiv - 1) | ((((clkdiv - 1) / 2) & 0xff) << 8) | (((clkdiv - 1) & 0xff) << 16)
    }
}

/// Sets Flash clock.
#[inline(always)]
fn mspi_timing_ll_set_flash_clock(mspi_id: u32, clock_conf: u32) {
    if mspi_id == 0 {
        SPI0::regs()
            .clock()
            .write(|w| unsafe { w.bits(clock_conf) });
    } else {
        SPI1::regs()
            .clock()
            .write(|w| unsafe { w.bits(clock_conf) });
    }
}

#[ram(unstable(checked))]
fn mspi_timing_config_set_psram_clock(reg_val: u32, speed_mode: MspiTimingSpeedMode) {
    // bool control_both_mspi = true
    // SPI0 and SPI1 share the register for core clock. So we only set SPI0 here.
    mspi_timing_ll_set_core_clock(core_clock_for_mode(speed_mode));

    mspi_timing_ll_set_psram_clock(reg_val);
}

/// Sets PSRAM clock.
#[inline(always)]
fn mspi_timing_ll_set_psram_clock(clock_conf: u32) {
    SPI0::regs()
        .sram_clk()
        .write(|w| unsafe { w.bits(clock_conf) });
}

#[cfg(psram_has_timing_tuning)]
mod tuning {
    use crate::peripherals::{SPI0, SPI1};

    /// MSPI timing tuning parameters.
    #[derive(Copy, Clone, Debug, PartialEq)]
    #[cfg_attr(feature = "defmt", derive(defmt::Format))]
    pub struct MspiTimingTuningParam {
        /// Input signal delay mode
        pub spi_din_mode: u8,
        /// Input signal delay number
        pub spi_din_num: u8,
        /// Extra dummy length
        pub extra_dummy_len: u8,
    }

    impl Default for MspiTimingTuningParam {
        fn default() -> Self {
            // IDF default 80 MHz STR tuning point
            Self {
                spi_din_mode: 3,
                spi_din_num: 1,
                extra_dummy_len: 2,
            }
        }
    }

    /// Sets MSPI Flash din mode.
    #[inline(always)]
    pub(crate) fn mspi_timing_ll_set_flash_din_mode(mspi_id: u8, din_mode: u8) {
        assert!(mspi_id == 0);
        // `din_mode` must be at most 7. `init_psram` validates it before the MSPI timing changes.

        SPI0::regs().din_mode().modify(|_, w| {
            unsafe {
                w.din0_mode().bits(din_mode);
                w.din1_mode().bits(din_mode);
                w.din2_mode().bits(din_mode);
                w.din3_mode().bits(din_mode);
                w.din4_mode().bits(din_mode);
                w.din5_mode().bits(din_mode);
                w.din6_mode().bits(din_mode);
                w.din7_mode().bits(din_mode);
                w.dins_mode().bits(din_mode);
            }

            w
        });

        SPI0::regs()
            .timing_cali()
            .modify(|_, w| w.update().set_bit());
    }

    /// Sets MSPI Flash din num.
    #[inline(always)]
    pub(crate) fn mspi_timing_ll_set_flash_din_num(mspi_id: u8, din_num: u8) {
        assert!(mspi_id == 0);
        // `din_num` must be at most 3. `init_psram` validates it before the MSPI timing changes.

        SPI0::regs().din_num().modify(|_, w| {
            unsafe {
                w.din0_num().bits(din_num);
                w.din1_num().bits(din_num);
                w.din2_num().bits(din_num);
                w.din3_num().bits(din_num);
                w.din4_num().bits(din_num);
                w.din5_num().bits(din_num);
                w.din6_num().bits(din_num);
                w.din7_num().bits(din_num);
                w.dins_num().bits(din_num);
            }

            w
        });

        SPI0::regs()
            .timing_cali()
            .modify(|_, w| w.update().set_bit());
    }

    /// Sets MSPI Flash extra dummy.
    #[inline(always)]
    pub(crate) fn mspi_timing_ll_set_flash_extra_dummy(mspi_id: u8, extra_dummy: u8) {
        if mspi_id == 0 {
            SPI0::regs().timing_cali().modify(|_, w| {
                w.timing_cali().bit(extra_dummy > 0);
                unsafe { w.extra_dummy_cyclelen().bits(extra_dummy) };
                w
            });
        } else {
            SPI1::regs().timing_cali().modify(|_, w| {
                w.timing_cali().bit(extra_dummy > 0);
                unsafe { w.extra_dummy_cyclelen().bits(extra_dummy) };
                w
            });
        }

        SPI0::regs()
            .timing_cali()
            .modify(|_, w| w.update().set_bit());
    }

    /// Sets MSPI PSRAM din mode.
    #[inline(always)]
    pub(crate) fn mspi_timing_ll_set_psram_din_mode(mspi_id: u8, din_mode: u8) {
        assert!(mspi_id == 0);
        // `din_mode` must be at most 7. `init_psram` validates it before the MSPI timing changes.

        SPI0::regs().smem_din_mode().modify(|_, w| {
            unsafe {
                w.smem_din0_mode().bits(din_mode);
                w.smem_din1_mode().bits(din_mode);
                w.smem_din2_mode().bits(din_mode);
                w.smem_din3_mode().bits(din_mode);
                w.smem_din4_mode().bits(din_mode);
                w.smem_din5_mode().bits(din_mode);
                w.smem_din6_mode().bits(din_mode);
                w.smem_din7_mode().bits(din_mode);
                w.smem_dins_mode().bits(din_mode);
            }

            w
        });

        SPI0::regs()
            .timing_cali()
            .modify(|_, w| w.update().set_bit());
    }

    /// Sets MSPI PSRAM din num.
    #[inline(always)]
    pub(crate) fn mspi_timing_ll_set_psram_din_num(mspi_id: u8, din_num: u8) {
        assert!(mspi_id == 0);
        // `din_num` must be at most 3. `init_psram` validates it before the MSPI timing changes.

        SPI0::regs().smem_din_num().modify(|_, w| {
            unsafe {
                w.smem_din0_num().bits(din_num);
                w.smem_din1_num().bits(din_num);
                w.smem_din2_num().bits(din_num);
                w.smem_din3_num().bits(din_num);
                w.smem_din4_num().bits(din_num);
                w.smem_din5_num().bits(din_num);
                w.smem_din6_num().bits(din_num);
                w.smem_din7_num().bits(din_num);
                w.smem_dins_num().bits(din_num);
            }

            w
        });

        SPI0::regs()
            .timing_cali()
            .modify(|_, w| w.update().set_bit());
    }

    /// Sets MSPI PSRAM extra dummy.
    #[inline(always)]
    pub(crate) fn mspi_timing_ll_set_psram_extra_dummy(mspi_id: u8, extra_dummy: u8) {
        assert!(mspi_id == 0);

        SPI0::regs().smem_timing_cali().modify(|_, w| {
            w.smem_timing_cali().bit(extra_dummy > 0);
            unsafe { w.smem_extra_dummy_cyclelen().bits(extra_dummy) };
            w
        });

        SPI0::regs()
            .timing_cali()
            .modify(|_, w| w.update().set_bit());
    }
}
