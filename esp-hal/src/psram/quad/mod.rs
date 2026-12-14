use core::ops::Range;

use procmacros::ram;

use self::ctrlr_ll::*;
use crate::{
    peripherals::{IO_MUX, SPI0, SPI1},
    psram::{EXTMEM_ORIGIN, PsramSize},
};

cfg_select! {
    any(esp32c5, esp32c61) => {
        #[path = "esp32c5_c61.rs"]
        mod chip;
    }
    esp32h4 => {
        #[path = "esp32h4.rs"]
        mod chip;
    }
}

#[cfg(soc_has_clock_node_mspi_function_clock)]
pub(crate) use chip::clock_tree::set_core_clock;
pub use chip::{FlashFreq, SpiRamFreq};
use chip::{core_clock_for_mode, enable_cache_buses};
#[cfg(psram_has_timing_tuning)]
pub use tuning::MspiTimingTuningParam;

const FUNC_SPICS1_SPICS1: u8 = 0;
const PIN_FUNC_GPIO: u8 = 1;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum PsramLlCsIdT {
    PsramLlCsId0,
    PsramLlCsId1,
}

/// PSRAM configuration
///
/// [`Psram::new`](super::Psram::new) runs the PSRAM start-up, which changes the MSPI
/// clocks. An interrupt handler in flash must not run in that time, so `Psram::new` must be called
/// before any interrupt is enabled. See [Optimization level](crate#optimization-level) for the
/// build requirement.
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

/// Initializes PSRAM to be used for data.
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

    // The flash and PSRAM frequency while the start-up changes the timing.
    const LOW_SPEED_MHZ: u32 = 20;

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
    chip::clock_tree::request_core_clock();

    match psram_init(config, low_speed, flash, psram) {
        ChipId::NotRead => {}
        ChipId::Unknown(id) => {
            warn!(
                "Unknown PSRAM chip ID: {:x}. PSRAM chip not found or not supported. Check if ESP_HAL_CONFIG_PSRAM_MODE is configured correctly.",
                id
            );
            return true;
        }
        ChipId::Known { id, density, size } => {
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

const CS_PSRAM_SEL: u8 = 1 << 1;

const PSRAM_QUAD_CS_HOLD_VAL: u32 = 1;
const PSRAM_QUAD_CS_SETUP_VAL: u32 = 1;

const PSRAM_QUAD_CMD_LENGTH: u32 = 8;
const PSRAM_QUAD_ADDR_LENGTH: u32 = 24;

// AP memory
const PSRAM_RESET_EN: u16 = 0x66;
const PSRAM_RESET: u16 = 0x99;
const PSRAM_DEVICE_ID: u16 = 0x9F;
const PSRAM_QUAD_FAST_READ_QUAD: u32 = 0xEB;
const PSRAM_QUAD_WRITE_QUAD: u32 = 0x38;
const PSRAM_QUAD_FAST_READ_QUAD_DUMMY: u32 = 6;

#[derive(PartialEq)]
#[allow(unused)]
enum CommandMode {
    PsramCmdQpi = 0,
    PsramCmdSpi = 1,
}

enum MspiTimingSpeedMode {
    /// Low performance speed mode, this mode is safe for all the scenarios, unless the MSPI
    /// attached devices (Flash, PSRAM) are powered down.
    ///
    /// As a tradeoff, the performance of the MSPI (devices) are switched to a very low speed
    MspiTimingSpeedModeLowPerf,
    /// Normal performance speed mode. MSPI speed matches the configured speed.
    MspiTimingSpeedModeNormalPerf,
}

/// The result of the chip ID read in the PSRAM start-up.
enum ChipId {
    /// The configuration gives the size, so the start-up does not read the chip ID.
    NotRead,
    /// An ID whose low 32 bits are 0xffffff. No supported PSRAM chip answered.
    Unknown(u64),
    /// The chip ID, its density field, and the PSRAM size.
    Known { id: u64, density: u64, size: usize },
}

// Logging code is in flash, so the start-up does not log. The caller logs the result.
#[ram(unstable(checked))]
fn psram_init(
    config: &mut PsramConfig,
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
    psram_ctrlr_ll_set_wr_cmd(
        PSRAM_CTRLR_LL_MSPI_ID_0,
        PSRAM_QUAD_CMD_LENGTH,
        PSRAM_QUAD_WRITE_QUAD,
    );
    psram_ctrlr_ll_set_rd_cmd(
        PSRAM_CTRLR_LL_MSPI_ID_0,
        PSRAM_QUAD_CMD_LENGTH,
        PSRAM_QUAD_FAST_READ_QUAD,
    );
    psram_ctrlr_ll_set_addr_bitlen(PSRAM_CTRLR_LL_MSPI_ID_0, PSRAM_QUAD_ADDR_LENGTH);
    psram_ctrlr_ll_set_rd_dummy(PSRAM_CTRLR_LL_MSPI_ID_0, PSRAM_QUAD_FAST_READ_QUAD_DUMMY);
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
    mspi_timing_config_set_flash_clock(flash_clock_reg);
    mspi_timing_config_set_psram_clock(psram_clock_reg);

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
    psram_ctrlr_ll_set_cs_hold(PSRAM_CTRLR_LL_MSPI_ID_0, PSRAM_QUAD_CS_HOLD_VAL);
    psram_ctrlr_ll_set_cs_setup(PSRAM_CTRLR_LL_MSPI_ID_0, PSRAM_QUAD_CS_SETUP_VAL);
    // #if CONFIG_SPIRAM_ECC_ENABLE
    //     psram_ctrlr_ll_set_ecc_cs_hold(PSRAM_CTRLR_LL_MSPI_ID_0,
    // PSRAM_QUAD_CS_ECC_HOLD_TIME_VAL); #endif
}

#[ram(unstable(checked))]
fn psram_gpio_config() {
    // CS1
    let cs1_io: u8 = chip::PSRAM_CS_IO;
    if cs1_io == chip::SPI_CS1_GPIO_NUM {
        unsafe {
            IO_MUX::regs()
                .gpio(cs1_io as usize)
                .modify(|_, w| w.mcu_sel().bits(FUNC_SPICS1_SPICS1));
        }
    } else {
        unsafe {
            esp_rom_gpio_connect_out_signal(cs1_io, chip::SPICS1_OUT_IDX, false, false);

            IO_MUX::regs()
                .gpio(cs1_io as usize)
                .modify(|_, w| w.mcu_sel().bits(PIN_FUNC_GPIO));
        }
    }

    let wp_io: u8 = chip::PSRAM_SPIWP_SD3_IO;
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
    mspi_timing_config_set_flash_clock(low_speed_clock_reg);
    mspi_timing_config_set_psram_clock(low_speed_clock_reg);

    #[cfg(psram_has_timing_tuning)]
    {
        tuning::mspi_timing_flash_config_clear_tuning_regs();
        tuning::mspi_timing_psram_config_clear_tuning_regs();
    }
}

mod ctrlr_ll {
    use super::*;

    pub(super) const PSRAM_CTRLR_LL_MSPI_ID_0: u32 = 0;

    #[inline(always)]
    pub(super) fn psram_ctrlr_ll_set_cs_hold(_mspi_id: u32, hold_n: u32) {
        assert!(hold_n > 0);

        SPI0::regs().smem_ac().modify(|_, w| {
            w.smem_cs_hold().set_bit();
            unsafe {
                w.smem_cs_hold_time().bits(hold_n as u8 - 1);
            }
            w
        });
    }

    #[inline(always)]
    pub(super) fn psram_ctrlr_ll_set_cs_setup(_mspi_id: u32, setup_n: u32) {
        assert!(setup_n > 0);

        SPI0::regs().smem_ac().modify(|_, w| {
            w.smem_cs_setup().set_bit();
            unsafe {
                w.smem_cs_setup_time().bits(setup_n as u8 - 1);
            }
            w
        });
    }

    /// Enables splitting a PSRAM access that crosses a page of the PSRAM chip.
    #[inline(always)]
    pub(super) fn psram_ctrlr_ll_enable_split_trans(_mspi_id: u32, enable: bool) {
        SPI0::regs()
            .smem_ac()
            .modify(|_, w| w.smem_split_trans_en().bit(enable));
    }

    /// The page size of the PSRAM chip. The discriminant is the `smem_page_size` value.
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub(super) enum PsramPageSize {
        Size512  = 1,
        Size1024 = 2,
    }

    #[inline(always)]
    pub(super) fn psram_ctrlr_ll_set_page_size(_mspi_id: u32, page_size: PsramPageSize) {
        SPI0::regs()
            .smem_ecc_ctrl()
            .modify(|_, w| unsafe { w.smem_page_size().bits(page_size as u8) });
    }

    #[inline(always)]
    pub(super) fn psram_ctrlr_ll_set_read_mode(mspi_id: u32, read_mode: CommandMode) {
        assert!(mspi_id == 0);

        SPI0::regs().cache_sctrl().modify(|_, w| {
            w.usr_sram_dio().bit(read_mode == CommandMode::PsramCmdSpi);
            w.usr_sram_qio().bit(read_mode == CommandMode::PsramCmdQpi);
            w
        });
    }

    /// Sets PSRAM write cmd.
    #[inline(always)]
    pub(super) fn psram_ctrlr_ll_set_wr_cmd(_mspi_id: u32, cmd_bitlen: u32, cmd_val: u32) {
        assert!(cmd_bitlen > 0);
        SPI0::regs()
            .cache_sctrl()
            .modify(|_, w| w.cache_sram_usr_wcmd().set_bit());

        SPI0::regs().sram_dwr_cmd().modify(|_, w| {
            unsafe { w.cache_sram_usr_wr_cmd_bitlen().bits(cmd_bitlen as u8 - 1) };
            unsafe { w.cache_sram_usr_wr_cmd_value().bits(cmd_val as u16) };
            w
        });
    }

    /// Sets PSRAM read cmd.
    #[inline(always)]
    pub(super) fn psram_ctrlr_ll_set_rd_cmd(_mspi_id: u32, cmd_bitlen: u32, cmd_val: u32) {
        assert!(cmd_bitlen > 0);

        SPI0::regs()
            .cache_sctrl()
            .modify(|_, w| w.cache_sram_usr_rcmd().set_bit());

        SPI0::regs().sram_drd_cmd().modify(|_, w| {
            unsafe { w.cache_sram_usr_rd_cmd_bitlen().bits(cmd_bitlen as u8 - 1) };
            unsafe { w.cache_sram_usr_rd_cmd_value().bits(cmd_val as u16) };
            w
        });
    }

    /// Sets PSRAM addr bitlen.
    #[inline(always)]
    pub(super) fn psram_ctrlr_ll_set_addr_bitlen(_mspi_id: u32, addr_bitlen: u32) {
        assert!(addr_bitlen > 0);

        SPI0::regs()
            .cache_sctrl()
            .modify(|_, w| unsafe { w.sram_addr_bitlen().bits(addr_bitlen as u8 - 1) });
    }

    /// Sets PSRAM read dummy.
    #[inline(always)]
    pub(super) fn psram_ctrlr_ll_set_rd_dummy(_mspi_id: u32, dummy_n: u32) {
        assert!(dummy_n > 0);

        SPI0::regs().cache_sctrl().modify(|_, w| {
            w.usr_rd_sram_dummy().set_bit();
            unsafe { w.sram_rdummy_cyclelen().bits(dummy_n as u8 - 1) };
            w
        });
    }

    /// Selects which pin to use for the psram.
    #[inline(always)]
    pub(super) fn psram_ctrlr_ll_set_cs_pin(_mspi_id: u32, cs_id: PsramLlCsIdT) {
        SPI1::regs().misc().modify(|_, w| {
            w.cs0_dis().bit(cs_id == PsramLlCsIdT::PsramLlCsId0);
            w.cs1_dis().bit(cs_id == PsramLlCsIdT::PsramLlCsId1);
            w
        });
    }
}

/// Returns the clock register value that divides the MSPI core clock of `speed_mode` to
/// `freq_mhz`.
fn clock_reg(freq_mhz: u32, speed_mode: MspiTimingSpeedMode) -> u32 {
    let freqdiv: u32 = core_clock_for_mode(speed_mode) / freq_mhz;
    assert!(freqdiv > 0);
    mspi_timing_ll_calculate_clock_reg(freqdiv)
}

#[ram(unstable(checked))]
fn mspi_timing_config_set_flash_clock(reg_val: u32) {
    mspi_timing_ll_set_flash_clock(0, reg_val);
    mspi_timing_ll_set_flash_clock(1, reg_val);
}

/// Calculates spi_flash clock frequency division parameters for register.
#[inline(always)]
fn mspi_timing_ll_calculate_clock_reg(clkdiv: u32) -> u32 {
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
fn mspi_timing_config_set_psram_clock(reg_val: u32) {
    mspi_timing_ll_set_psram_clock(reg_val);
}

/// Sets PSRAM clock.
#[inline(always)]
fn mspi_timing_ll_set_psram_clock(clock_conf: u32) {
    SPI0::regs()
        .sram_clk()
        .write(|w| unsafe { w.bits(clock_conf) });
}

// Every function here runs while the MSPI clocks and timing change. In that time, a read from
// flash can return wrong data. Each function must have `#[ram(unstable(checked))]`, so the link
// fails if it refers to flash.
// See <https://github.com/espressif/esp-idf/blob/383dda6c182e3dabf6355160166fe007df775629/components/esp_mspi/linker.lf#L30-L36>.
#[cfg(psram_has_timing_tuning)]
mod tuning {
    use procmacros::ram;

    use crate::{
        peripherals::{SPI0, SPI1},
        psram::PsramConfig,
    };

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

    /// Sets MSPI Flash din mode.
    #[inline(always)]
    fn mspi_timing_ll_set_flash_din_mode(mspi_id: u8, din_mode: u8) {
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
    fn mspi_timing_ll_set_flash_din_num(mspi_id: u8, din_num: u8) {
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
    fn mspi_timing_ll_set_flash_extra_dummy(mspi_id: u8, extra_dummy: u8) {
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
    fn mspi_timing_ll_set_psram_din_mode(mspi_id: u8, din_mode: u8) {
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
    fn mspi_timing_ll_set_psram_din_num(mspi_id: u8, din_num: u8) {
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
    fn mspi_timing_ll_set_psram_extra_dummy(mspi_id: u8, extra_dummy: u8) {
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
