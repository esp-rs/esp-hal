//! SPI test suite.

//% CHIP_FILTER: spi_master_driver_supported
//% FEATURES(unstable): esp-alloc unstable
//% FEATURES(stable):

// FIXME: add async test cases that don't rely on PCNT

#![no_std]
#![no_main]

use embedded_hal::spi::SpiBus;
use embedded_hal_async::spi::SpiBus as SpiBusAsync;
use esp_hal::{
    Blocking,
    spi::master::{Config, Spi},
    time::Rate,
};
use hil_test as _;

cfg_select! {
    feature = "unstable" => {
        #[cfg(all(spi_master_supports_dma, dma_can_access_psram))]
        use allocator_api2::vec::Vec;
        #[cfg(all(spi_master_supports_dma, pcnt_driver_supported))]
        use esp_hal::Async;
        #[cfg(soc_clock_node_spi_function_clock_is_configurable)]
        use esp_hal::spi::master::ClockSource;
        #[cfg(spi_master_supports_dma)]
        use esp_hal::{
            dma::{DmaDescriptor, DmaRxBuf, DmaTxBuf, aligned::DmaAlignedMut},
            dma_buffers,
            dma_rx_buffer,
            dma_tx_buffer,
            gpio::{Level, NoPin},
            spi::master::SpiDma,
        };
        #[cfg(pcnt_driver_supported)]
        use esp_hal::{
            gpio::Input,
            pcnt::{channel::EdgeMode, unit::Unit},
        };
        use esp_hal::{
            peripherals::SPI2,
            spi::{
                Mode,
                master::{Address, Command, DataMode},
            },
            time::{Duration, Instant},
        };
    }
    _ => {}
}

#[cfg(all(
    soc_clock_node_spi_function_clock_is_configurable,
    feature = "unstable"
))]
fn xtal_clock_source() -> ClockSource {
    cfg_select! {
        any(esp32p4, esp32s31) => {
            ClockSource::new(esp_hal::clock::ll::SpiFunctionClockSclk::Xtal, 0)
        }
        _ => ClockSource::Xtal,
    }
}

#[cfg(feature = "unstable")]
fn half_duplex_config() -> Config {
    let config = Config::default()
        .with_frequency(Rate::from_khz(100))
        .with_mode(Mode::_0);

    #[cfg(soc_clock_node_spi_function_clock_is_configurable)]
    let config = config.with_clock_source(xtal_clock_source());

    config
}

#[cfg(all(spi_master_supports_dma, feature = "unstable"))]
type DmaChannel<'a> = cfg_select! {
    spi_master_dma_engine = "SPI_DMA" => {
        esp_hal::peripherals::DMA_SPI2<'a>
    },
    spi_master_dma_engine = "AHB_GDMA" => {
        esp_hal::peripherals::DMA_CH0<'a>
    },
    spi_master_dma_engine = "AXI_GDMA" => {
        esp_hal::peripherals::DMA_AXI_CH0<'a>
    },
};

#[cfg(all(
    feature = "unstable",
    any(spi_master_dma_engine = "AHB_GDMA", spi_master_dma_engine = "AXI_GDMA")
))]
struct RejectingTxBuffer {
    buffer: DmaTxBuf,
    reject: bool,
}

// RejectingTxBuffer owns the buffer and its descriptors for the whole transfer.
#[cfg(all(
    feature = "unstable",
    any(spi_master_dma_engine = "AHB_GDMA", spi_master_dma_engine = "AXI_GDMA")
))]
unsafe impl esp_hal::dma::DmaTxBuffer for RejectingTxBuffer {
    type View = <DmaTxBuf as esp_hal::dma::DmaTxBuffer>::View;
    type Final = DmaTxBuf;

    fn prepare(&mut self) -> esp_hal::dma::Preparation {
        let preparation = self.buffer.prepare();
        let owner = if self.reject {
            esp_hal::dma::Owner::Cpu
        } else {
            esp_hal::dma::Owner::Dma
        };
        unsafe { (*preparation.start).set_owner(owner) };
        // Re-prepare so cached chips write back the updated descriptor owner.
        self.buffer.prepare()
    }

    fn into_view(self) -> Self::View {
        self.buffer.into_view()
    }

    fn from_view(view: Self::View) -> Self::Final {
        DmaTxBuf::from_view(view)
    }
}

#[cfg(feature = "unstable")]
struct Context {
    spi: Spi<'static, Blocking>,

    #[cfg(spi_master_supports_dma)]
    dma_channel: DmaChannel<'static>,

    // Reuse the really large buffer so we don't run out of DRAM with many tests
    rx_buffer: &'static mut [u8],

    #[cfg(spi_master_supports_dma)]
    rx_descriptors: &'static mut [DmaDescriptor],
    tx_buffer: &'static mut [u8],

    #[cfg(spi_master_supports_dma)]
    tx_descriptors: &'static mut [DmaDescriptor],

    #[cfg(pcnt_driver_supported)]
    miso_input: Input<'static>,
    #[cfg(pcnt_driver_supported)]
    sclk_input: Input<'static>,

    #[cfg(pcnt_driver_supported)]
    pcnt_unit: Unit<'static>,
}

#[cfg(all(pcnt_driver_supported, feature = "unstable"))]
macro_rules! set_up_pcnt {
    ($ctx:expr, $input:ident) => {{
        $ctx.pcnt_unit
            .channel0
            .set_edge_signal($ctx.$input.peripheral_input());
        $ctx.pcnt_unit
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        $ctx.pcnt_unit
    }};
}

/// Helper function to run a test case with various memory regions for the buffers, including
/// various alignments in external RAM if available.
#[cfg(feature = "unstable")]
fn run_test_in_all_memory_regions<const BUFFER_SIZE: usize>(
    mut test_fn: impl FnMut(&mut [u8], &mut [u8]),
) {
    defmt::info!("Testing buffer size {}", BUFFER_SIZE);
    // TODO: add cases that mix internal and external RAM.

    // Test buffers in internal RAM
    let mut tx_buf = [0; BUFFER_SIZE];
    let mut rx_buf = [0; BUFFER_SIZE];
    test_fn(&mut tx_buf, &mut rx_buf);

    #[cfg(dma_can_access_psram)]
    {
        // Test buffers in external RAM using various alignment offsets.

        const MAX_SHIFT: usize = 15;
        let buf_len = BUFFER_SIZE + MAX_SHIFT;

        let mut external_rx_memory = Vec::with_capacity_in(buf_len, esp_alloc::ExternalMemory);
        let mut external_tx_memory = Vec::with_capacity_in(buf_len, esp_alloc::ExternalMemory);

        external_rx_memory.resize(buf_len, 0);
        external_tx_memory.resize(buf_len, 0);

        for shift in 0..=MAX_SHIFT {
            external_rx_memory.fill(0);

            defmt::info!("Testing PSRAM with shift {}", shift);
            let rx_buf = &mut external_rx_memory[shift..][..BUFFER_SIZE];
            let tx_buf = &mut external_tx_memory[shift..][..BUFFER_SIZE];

            test_fn(tx_buf, rx_buf);
            assert!(external_rx_memory[..shift].iter().all(|&b| b == 0));
            assert!(
                external_rx_memory[shift + BUFFER_SIZE..]
                    .iter()
                    .all(|&b| b == 0)
            );
        }
    }
}

/// Async version of [`run_test_in_all_memory_regions`].
#[cfg(all(feature = "unstable", pcnt_driver_supported, spi_master_supports_dma))]
async fn run_async_test_in_all_memory_regions<const BUFFER_SIZE: usize>(
    mut test_fn: impl AsyncFnMut(&mut [u8], &mut [u8]),
) {
    defmt::info!("Testing buffer size {}", BUFFER_SIZE);
    let mut tx_buf = [0; BUFFER_SIZE];
    let mut rx_buf = [0; BUFFER_SIZE];
    test_fn(&mut tx_buf, &mut rx_buf).await;

    #[cfg(dma_can_access_psram)]
    {
        const MAX_SHIFT: usize = 15;
        let buf_len = BUFFER_SIZE + MAX_SHIFT;

        let mut external_rx_memory = Vec::with_capacity_in(buf_len, esp_alloc::ExternalMemory);
        let mut external_tx_memory = Vec::with_capacity_in(buf_len, esp_alloc::ExternalMemory);

        external_rx_memory.resize(buf_len, 0);
        external_tx_memory.resize(buf_len, 0);

        for shift in 0..=MAX_SHIFT {
            external_rx_memory.fill(0);

            defmt::info!("Testing PSRAM with shift {}", shift);
            let rx_buf = &mut external_rx_memory[shift..][..BUFFER_SIZE];
            let tx_buf = &mut external_tx_memory[shift..][..BUFFER_SIZE];

            test_fn(tx_buf, rx_buf).await;
            assert!(external_rx_memory[..shift].iter().all(|&b| b == 0));
            assert!(
                external_rx_memory[shift + BUFFER_SIZE..]
                    .iter()
                    .all(|&b| b == 0)
            );
        }
    }
}

#[cfg(all(pcnt_driver_supported, spi_master_supports_dma, feature = "unstable"))]
fn count_edges(buf: &[u8]) -> i16 {
    let mut count = 0;
    let mut prev_bit = 0;
    for byte in buf {
        for i in 0..8 {
            let bit = (byte >> i) & 1;
            if bit == 1 && prev_bit == 0 {
                count += 1;
            }
            prev_bit = bit;
        }
    }
    count
}

// Needed by run_loopback_test! and dma_alloc_tx_buffer! macros below.
#[cfg(all(dma_can_access_psram, feature = "unstable"))]
extern crate alloc;

// $burst names a burst size: dma_descriptors_impl! emits a static whose array size depends on
// it, and statics cannot depend on runtime values.
#[cfg(all(dma_can_access_psram, feature = "unstable"))]
macro_rules! run_loopback_test {
    ($spi:expr, $burst:ident) => {{
        use defmt::error;
        use esp_hal::{
            dma::BurstSize,
            spi::master::{DmaConfig, DmaExternalBurst},
        };
        const PSRAM_DMA_BUFFER_SIZE: usize = 8192;
        const ALIGN: usize = BurstSize::$burst.bytes();

        let mut spi = $spi;
        spi.apply_dma_config(&DmaConfig::default().with_external_burst(DmaExternalBurst::$burst))
            .unwrap();

        let layout = core::alloc::Layout::from_size_align(PSRAM_DMA_BUFFER_SIZE, ALIGN).unwrap();
        let buffer = unsafe {
            let ptr = alloc::alloc::alloc(layout);
            if ptr.is_null() {
                error!("dma_alloc_buffer: alloc failed");
                alloc::alloc::handle_alloc_error(layout);
            }
            core::slice::from_raw_parts_mut(ptr, PSRAM_DMA_BUFFER_SIZE)
        };

        const DMA_CHUNK_SIZE: usize = 4096 - ALIGN;
        let descriptors = esp_hal::dma_descriptors_impl!(PSRAM_DMA_BUFFER_SIZE, DMA_CHUNK_SIZE);
        let dma_tx_buf = esp_hal::dma::DmaTxBuf::new_with_min_burst(
            descriptors,
            unsafe { esp_hal::dma::aligned::DmaAlignedMut::new_unchecked(buffer) },
            BurstSize::$burst,
        )
        .unwrap();
        let dma_rx_buf = esp_hal::dma_rx_buffer!(PSRAM_DMA_BUFFER_SIZE).unwrap();
        psram_run_loopback(spi, dma_tx_buf, dma_rx_buf);
    }};
}

#[cfg(all(dma_can_access_psram, feature = "unstable"))]
fn psram_run_loopback(
    spi: SpiDma<'static, Blocking>,
    mut dma_tx_buf: esp_hal::dma::DmaTxBuf,
    mut dma_rx_buf: esp_hal::dma::DmaRxBuf,
) {
    // Bytes 512 B apart differ, so data read from the wrong PSRAM page does not match.
    for (i, v) in dma_tx_buf.as_mut_slice().iter_mut().enumerate() {
        *v = (i ^ (i >> 8)) as u8;
    }

    let mut spi = spi;

    for i in 0..4u8 {
        dma_tx_buf.as_mut_slice()[0] = i;
        *dma_tx_buf.as_mut_slice().last_mut().unwrap() = i;

        let transfer = spi
            .transfer_buffers(dma_rx_buf.len(), dma_rx_buf, dma_tx_buf.len(), dma_tx_buf)
            .map_err(|e| e.0)
            .unwrap();

        (spi, (dma_rx_buf, dma_tx_buf)) = transfer.wait();

        for j in 0..dma_rx_buf.as_slice().len() {
            if dma_rx_buf.as_slice()[j] != dma_tx_buf.as_slice()[j] {
                defmt::panic!(
                    "Mismatch at iteration {}, index {}: expected {=u8:#04x}, got {=u8:#04x}",
                    i,
                    j,
                    dma_tx_buf.as_slice()[j],
                    dma_rx_buf.as_slice()[j],
                );
            }
        }
    }
}

// $burst names a burst size for the same reason as run_loopback_test!.
#[cfg(all(esp32s3, feature = "unstable"))]
macro_rules! dma_alloc_tx_buffer {
    ($size:expr, $burst:ident) => {{
        use defmt::error;
        use esp_hal::dma::BurstSize;
        const ALIGN: usize = BurstSize::$burst.bytes();
        let layout = core::alloc::Layout::from_size_align($size, ALIGN).unwrap();
        let buffer = unsafe {
            let ptr = alloc::alloc::alloc(layout);
            if ptr.is_null() {
                error!("dma_alloc_buffer: alloc failed");
                alloc::alloc::handle_alloc_error(layout);
            }
            core::slice::from_raw_parts_mut(ptr, $size)
        };

        const DMA_CHUNK_SIZE: usize = 4096 - ALIGN;
        let descriptors = esp_hal::dma_descriptors_impl!($size, DMA_CHUNK_SIZE);
        esp_hal::dma::DmaTxBuf::new_with_min_burst(
            descriptors,
            unsafe { esp_hal::dma::aligned::DmaAlignedMut::new_unchecked(buffer) },
            BurstSize::$burst,
        )
    }};
}

#[cfg(feature = "unstable")]
#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
mod tests {
    use hil_test::assert_eq;

    use super::*;

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(
            esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()),
        );
        hil_test::init_logger!(peripherals);

        #[cfg(dma_can_access_psram)]
        esp_alloc::psram_allocator!(peripherals.PSRAM, esp_hal::psram);

        let (mosi, miso) = hil_test::common_test_pins!(peripherals);
        let sclk = hil_test::unconnected_pin!(peripherals);

        // A bit ugly but the peripheral interconnect APIs aren't yet stable.
        // Will be used later to detect edges through PCNT.
        #[cfg(pcnt_driver_supported)]
        let (miso_input, sclk_input) = unsafe {
            (
                Input::new(miso.clone_unchecked(), Default::default()),
                Input::new(sclk.clone_unchecked(), Default::default()),
            )
        };

        #[cfg(spi_master_supports_dma)]
        let dma_channel = cfg_select! {
            spi_master_dma_engine = "SPI_DMA" => peripherals.DMA_SPI2,
            spi_master_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            spi_master_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };

        cfg_select! {
            spi_master_supports_dma => {
                let (rx_buffer, rx_descriptors, tx_buffer, tx_descriptors) = dma_buffers!(32000);
            }
            _ => {
                static mut TX_BUFFER: [u8; 4096] = [0; 4096];
                static mut RX_BUFFER: [u8; 4096] = [0; 4096];

                let tx_buffer = unsafe { (&raw mut TX_BUFFER).as_mut().unwrap() };
                let rx_buffer = unsafe { (&raw mut RX_BUFFER).as_mut().unwrap() };
            }
        }

        // Need to set miso first so that mosi can overwrite the
        // output connection (because we are using the same pin to loop back)
        let spi = Spi::new(
            peripherals.SPI2,
            Config::default().with_frequency(Rate::from_mhz(10)),
        )
        .unwrap()
        .with_sck(sclk)
        .with_miso(miso)
        .with_mosi(mosi);

        Context {
            spi,
            rx_buffer,
            tx_buffer,
            #[cfg(pcnt_driver_supported)]
            miso_input,
            #[cfg(pcnt_driver_supported)]
            sclk_input,
            #[cfg(spi_master_supports_dma)]
            dma_channel,
            #[cfg(spi_master_supports_dma)]
            rx_descriptors,
            #[cfg(spi_master_supports_dma)]
            tx_descriptors,
            #[cfg(pcnt_driver_supported)]
            pcnt_unit: Unit::new(peripherals.PCNT0_UNIT0),
        }
    }

    // Move the asymmetric transfer tests to the `stable` module once PCNT is stable.
    #[test]
    fn test_asymmetric_transfer(mut ctx: Context) {
        let write = [0xde, 0xad, 0xbe, 0xef];
        let mut read = [0x00; 2];

        #[cfg(pcnt_driver_supported)]
        let sclk_counter = set_up_pcnt!(ctx, sclk_input);

        SpiBus::transfer(&mut ctx.spi, &mut read, &write).expect("Asymmetric transfer failed");
        assert_eq!(read[0], write[0]);
        assert_eq!(read[1], write[1]);

        #[cfg(pcnt_driver_supported)]
        assert_eq!(sclk_counter.value(), 4 * 8);
    }

    #[test]
    fn test_asymmetric_transfer_read_more(mut ctx: Context) {
        let write = [0xde, 0xad];
        let mut read = [0x00; 4];

        #[cfg(pcnt_driver_supported)]
        let sclk_counter = set_up_pcnt!(ctx, sclk_input);

        SpiBus::transfer(&mut ctx.spi, &mut read, &write).expect("Asymmetric transfer failed");
        assert_eq!(read[0], write[0]);
        assert_eq!(read[1], write[1]);
        assert_eq!(read[2], 0x00);
        assert_eq!(read[3], 0x00);

        #[cfg(pcnt_driver_supported)]
        assert_eq!(sclk_counter.value(), 4 * 8);
    }

    #[test]
    async fn test_async_asymmetric_transfer(ctx: Context) {
        let write = [0xde, 0xad, 0xbe, 0xef];
        let mut read = [0x00; 2];

        #[cfg(pcnt_driver_supported)]
        let sclk_counter = set_up_pcnt!(ctx, sclk_input);

        let mut spi = ctx.spi.into_async();
        SpiBusAsync::transfer(&mut spi, &mut read, &write)
            .await
            .expect("Asymmetric transfer failed");
        assert_eq!(read[0], write[0]);
        assert_eq!(read[1], write[1]);

        #[cfg(pcnt_driver_supported)]
        assert_eq!(sclk_counter.value(), 4 * 8);
    }

    #[test]
    async fn test_async_asymmetric_transfer_read_more(ctx: Context) {
        let write = [0xde, 0xad];
        let mut read = [0x00; 4];

        #[cfg(pcnt_driver_supported)]
        let sclk_counter = set_up_pcnt!(ctx, sclk_input);

        let mut spi = ctx.spi.into_async();
        SpiBusAsync::transfer(&mut spi, &mut read, &write)
            .await
            .expect("Asymmetric transfer failed");
        assert_eq!(read[0], write[0]);
        assert_eq!(read[1], write[1]);
        assert_eq!(read[2], 0x00);
        assert_eq!(read[3], 0x00);

        #[cfg(pcnt_driver_supported)]
        assert_eq!(sclk_counter.value(), 4 * 8);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_asymmetric_write(mut ctx: Context) {
        let write = [0xde, 0xad, 0xbe, 0xef];

        let miso_pulse_counter = set_up_pcnt!(ctx, miso_input);

        SpiBus::write(&mut ctx.spi, &write[..]).expect("Asymmetric write failed");
        // Flush because we're not reading, so the write may happen in the background
        ctx.spi.flush().expect("Flush failed");

        assert_eq!(miso_pulse_counter.value(), 9);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    async fn test_async_asymmetric_write(ctx: Context) {
        let write = [0xde, 0xad, 0xbe, 0xef];

        let miso_pulse_counter = set_up_pcnt!(ctx, miso_input);

        let mut spi = ctx.spi.into_async();
        SpiBusAsync::write(&mut spi, &write[..])
            .await
            .expect("Asymmetric write failed");

        assert_eq!(miso_pulse_counter.value(), 9);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    async fn async_write_after_sync_write_waits_for_flush(ctx: Context) {
        let write = [0xde, 0xad, 0xbe, 0xef, 0xde, 0xad, 0xbe, 0xef];

        let miso_pulse_counter = set_up_pcnt!(ctx, miso_input);

        let mut spi = ctx.spi.into_async();

        // Slow down SCLK so that transferring the buffer takes a while.
        spi.apply_config(&{
            let config = Config::default().with_frequency(Rate::from_khz(80));
            #[cfg(soc_clock_node_spi_function_clock_is_configurable)]
            let config = config.with_clock_source(xtal_clock_source());
            config
        })
        .expect("Apply config failed");

        SpiBus::write(&mut spi, &write[..]).expect("Sync write failed");
        SpiBusAsync::write(&mut spi, &write[..])
            .await
            .expect("Async write failed");

        assert_eq!(miso_pulse_counter.value(), 34);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_asymmetric_write_transfer(mut ctx: Context) {
        let write = [0xde, 0xad, 0xbe, 0xef];

        let miso_pulse_counter = set_up_pcnt!(ctx, miso_input);

        SpiBus::transfer(&mut ctx.spi, &mut [], &write[..]).expect("Asymmetric transfer failed");
        // Flush because we're not reading, so the write may happen in the background
        ctx.spi.flush().expect("Flush failed");

        assert_eq!(miso_pulse_counter.value(), 9);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    async fn test_async_asymmetric_write_transfer(ctx: Context) {
        let write = [0xde, 0xad, 0xbe, 0xef];

        let miso_pulse_counter = set_up_pcnt!(ctx, miso_input);

        let mut spi = ctx.spi.into_async();
        SpiBusAsync::transfer(&mut spi, &mut [], &write[..])
            .await
            .expect("Asymmetric transfer failed");

        assert_eq!(miso_pulse_counter.value(), 9);
    }

    #[test]
    #[cfg(all(pcnt_driver_supported, spi_master_supports_dma))]
    fn test_dma_read_dma_write_pcnt(ctx: Context) {
        const DMA_BUFFER_SIZE: usize = 8;
        const TRANSFER_SIZE: usize = 5;
        let mut dma_rx_buf = dma_rx_buffer!(DMA_BUFFER_SIZE).unwrap();
        let mut dma_tx_buf = dma_tx_buffer!(DMA_BUFFER_SIZE).unwrap();

        let mut spi = ctx.spi.with_dma(ctx.dma_channel);

        let miso_pulse_counter = set_up_pcnt!(ctx, miso_input);

        // Fill the buffer where each byte has 3 pos edges.
        dma_tx_buf.as_mut_slice().fill(0b0110_1010);

        for i in 1..4 {
            dma_rx_buf.as_mut_slice()[..TRANSFER_SIZE].copy_from_slice(&[5; TRANSFER_SIZE]);
            let transfer = spi
                .read_buffer(TRANSFER_SIZE, dma_rx_buf)
                .map_err(|e| e.0)
                .unwrap();
            (spi, dma_rx_buf) = transfer.wait();
            assert_eq!(&dma_rx_buf.as_slice()[..TRANSFER_SIZE], &[0; TRANSFER_SIZE]);

            let transfer = spi
                .write_buffer(TRANSFER_SIZE, dma_tx_buf)
                .map_err(|e| e.0)
                .unwrap();
            (spi, dma_tx_buf) = transfer.wait();
            assert_eq!(miso_pulse_counter.value(), (i * 3 * TRANSFER_SIZE) as _);
        }
    }

    #[test]
    #[cfg(all(pcnt_driver_supported, spi_master_supports_dma))]
    fn test_dma_read_dma_transfer_pcnt(ctx: Context) {
        const DMA_BUFFER_SIZE: usize = 8;
        const TRANSFER_SIZE: usize = 5;
        let mut dma_rx_buf = dma_rx_buffer!(DMA_BUFFER_SIZE).unwrap();
        let mut dma_tx_buf = dma_tx_buffer!(DMA_BUFFER_SIZE).unwrap();

        let mut spi = ctx.spi.with_dma(ctx.dma_channel);

        let miso_pulse_counter = set_up_pcnt!(ctx, miso_input);

        // Fill the buffer where each byte has 3 pos edges.
        dma_tx_buf.as_mut_slice().fill(0b0110_1010);

        for i in 1..4 {
            dma_rx_buf.as_mut_slice()[..TRANSFER_SIZE].copy_from_slice(&[5; TRANSFER_SIZE]);
            let transfer = spi
                .read_buffer(TRANSFER_SIZE, dma_rx_buf)
                .map_err(|e| e.0)
                .unwrap();
            (spi, dma_rx_buf) = transfer.wait();
            assert_eq!(&dma_rx_buf.as_slice()[..TRANSFER_SIZE], &[0; TRANSFER_SIZE]);

            let transfer = spi
                .transfer_buffers(TRANSFER_SIZE, dma_rx_buf, TRANSFER_SIZE, dma_tx_buf)
                .map_err(|e| e.0)
                .unwrap();
            (spi, (dma_rx_buf, dma_tx_buf)) = transfer.wait();
            assert_eq!(miso_pulse_counter.value(), (i * 3 * TRANSFER_SIZE) as _);
        }
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_symmetric_dma_transfer(ctx: Context) {
        // This test case sends a large amount of data, multiple times to verify that
        // https://github.com/esp-rs/esp-hal/issues/2151 is and remains fixed.
        let mut dma_rx_buf = DmaRxBuf::new(
            DmaAlignedMut::new(ctx.rx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.rx_buffer).unwrap(),
        )
        .unwrap();
        let mut dma_tx_buf = DmaTxBuf::new(
            DmaAlignedMut::new(ctx.tx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.tx_buffer).unwrap(),
        )
        .unwrap();

        for (i, v) in dma_tx_buf.as_mut_slice().iter_mut().enumerate() {
            *v = (i % 255) as u8;
        }

        let mut spi = ctx.spi.with_dma(ctx.dma_channel);

        for i in 0..4 {
            dma_tx_buf.as_mut_slice()[0] = i as u8;
            *dma_tx_buf.as_mut_slice().last_mut().unwrap() = i as u8;
            let transfer = spi
                .transfer_buffers(dma_rx_buf.len(), dma_rx_buf, dma_tx_buf.len(), dma_tx_buf)
                .map_err(|e| e.0)
                .unwrap();

            (spi, (dma_rx_buf, dma_tx_buf)) = transfer.wait();
            if dma_tx_buf.as_slice() != dma_rx_buf.as_slice() {
                defmt::info!("dma_tx_buf: {:?}", dma_tx_buf.as_slice()[0..100]);
                defmt::info!("dma_rx_buf: {:?}", dma_rx_buf.as_slice()[0..100]);
                panic!("Mismatch at iteration {}", i);
            }
        }
    }

    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    #[derive(Clone, Copy)]
    struct TestSegment {
        registers: [u32; 8],
        next_user: u32,
    }

    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    struct SegmentedTestClock;

    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    impl SegmentedTestClock {
        fn new() -> Self {
            use esp_hal::clock::ll::{ClockTree, SpiInstance};
            ClockTree::with(|clocks| SpiInstance::Spi2.request_function_clock(clocks));
            Self
        }
    }

    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    impl Drop for SegmentedTestClock {
        fn drop(&mut self) {
            use esp_hal::clock::ll::{ClockTree, SpiInstance};
            ClockTree::with(|clocks| SpiInstance::Spi2.release_function_clock(clocks));
        }
    }

    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    impl TestSegment {
        fn encode(
            &self,
            magic_value: u8,
            last: bool,
            previous: Option<&Self>,
            output: &mut [u8],
        ) -> usize {
            let mut values = self.registers;
            values[3] = if last {
                self.registers[3]
            } else {
                self.next_user
            };
            let mut bitmap = 1u32 << 3;
            for (i, value) in values.iter().enumerate() {
                if previous.is_none_or(|p| p.registers[i] != *value) {
                    bitmap |= 1 << i;
                }
            }
            let size = (1 + bitmap.count_ones() as usize) * 4;
            assert!(output.len() >= size);
            output[..4].copy_from_slice(&(bitmap | (u32::from(magic_value) << 28)).to_le_bytes());
            let mut offset = 4;
            for (i, value) in values.iter().enumerate() {
                if bitmap & (1 << i) != 0 {
                    output[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
                    offset += 4;
                }
            }
            size
        }
    }

    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    fn capture_test_segment() -> TestSegment {
        let _clock = SegmentedTestClock::new();
        let regs = SPI2::regs();
        regs.user().modify(|_, w| w.usr_conf_nxt().clear_bit());
        let registers = [
            regs.addr().read().bits(),
            regs.ctrl().read().bits(),
            regs.clock().read().bits(),
            regs.user().read().bits(),
            regs.user1().read().bits(),
            regs.user2().read().bits(),
            regs.ms_dlen().read().bits(),
            regs.misc().read().bits(),
        ];
        let next_user = regs.user().modify(|_, w| w.usr_conf_nxt().set_bit());
        regs.user().modify(|_, w| w.usr_conf_nxt().clear_bit());
        TestSegment {
            registers,
            next_user,
        }
    }

    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    fn full_duplex_test_segment(
        spi: &mut SpiDma<'static, Blocking>,
        config: &Config,
        bytes_to_read: usize,
        bytes_to_write: usize,
    ) -> TestSegment {
        let _clock = SegmentedTestClock::new();
        spi.apply_config(config).unwrap();
        let regs = SPI2::regs();
        regs.ctrl().modify(|_, w| {
            w.fcmd_dual().clear_bit();
            w.fcmd_quad().clear_bit();
            w.faddr_dual().clear_bit();
            w.faddr_quad().clear_bit();
            w.fread_dual().clear_bit();
            w.fread_quad().clear_bit()
        });
        regs.user().modify(|_, w| {
            w.fwrite_dual().clear_bit();
            w.fwrite_quad().clear_bit();
            w.usr_miso().bit(bytes_to_read != 0);
            w.usr_mosi().bit(bytes_to_write != 0);
            w.doutdin().set_bit();
            w.usr_command().clear_bit();
            w.usr_addr().clear_bit();
            w.usr_dummy().clear_bit();
            w.sio().clear_bit();
            w.usr_conf_nxt().clear_bit()
        });
        let data_bitlen = (bytes_to_read.max(bytes_to_write) * 8).saturating_sub(1) as u32;
        regs.ms_dlen()
            .write(|w| unsafe { w.ms_data_bitlen().bits(data_bitlen) });
        capture_test_segment()
    }

    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    fn half_duplex_test_segment(
        is_write: bool,
        command: Option<u16>,
        address: Option<(u32, u8)>,
        dummy: u8,
        length: usize,
    ) -> TestSegment {
        let _clock = SegmentedTestClock::new();
        let regs = SPI2::regs();
        regs.ctrl().modify(|_, w| {
            w.fcmd_dual().clear_bit();
            w.fcmd_quad().clear_bit();
            w.faddr_dual().clear_bit();
            w.faddr_quad().clear_bit();
            w.fread_dual().clear_bit();
            w.fread_quad().clear_bit()
        });
        regs.user().modify(|_, w| {
            w.fwrite_dual().clear_bit();
            w.fwrite_quad().clear_bit();
            w.usr_miso_highpart().clear_bit();
            w.usr_mosi_highpart().clear_bit();
            w.sio().clear_bit();
            w.doutdin().clear_bit();
            w.usr_miso().bit(!is_write);
            w.usr_mosi().bit(is_write);
            w.cs_hold().set_bit();
            w.usr_dummy_idle().clear_bit();
            w.usr_dummy().bit(dummy != 0);
            w.usr_addr().bit(address.is_some());
            w.usr_command().bit(command.is_some());
            w.usr_conf_nxt().clear_bit()
        });
        regs.misc().write(|w| unsafe { w.bits(0) });
        regs.slave().write(|w| unsafe { w.bits(0) });
        regs.cmd().modify(|_, w| w.update().set_bit());
        while regs.cmd().read().update().bit_is_set() {}
        if let Some(command) = command {
            regs.user2().modify(|_, w| unsafe {
                w.usr_command_bitlen().bits(7);
                w.usr_command_value().bits(command)
            });
        }
        if let Some((address, width)) = address {
            regs.user1()
                .modify(|_, w| unsafe { w.usr_addr_bitlen().bits(width - 1) });
            regs.addr()
                .write(|w| unsafe { w.usr_addr_value().bits(address << (32 - width)) });
        }
        if dummy > 0 {
            regs.user1()
                .modify(|_, w| unsafe { w.usr_dummy_cyclelen().bits(dummy - 1) });
        }
        let data_bitlen = (length * 8).saturating_sub(1) as u32;
        regs.ms_dlen()
            .write(|w| unsafe { w.ms_data_bitlen().bits(data_bitlen) });
        capture_test_segment()
    }

    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    fn segmented_buffers(ctx: Context) -> (SpiDma<'static, Blocking>, DmaRxBuf, DmaTxBuf) {
        let mut rx = DmaRxBuf::new(
            DmaAlignedMut::new(ctx.rx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.rx_buffer).unwrap(),
        )
        .unwrap();
        let mut tx = DmaTxBuf::new(
            DmaAlignedMut::new(ctx.tx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.tx_buffer).unwrap(),
        )
        .unwrap();
        let mut spi = ctx.spi.with_dma(ctx.dma_channel);
        let first = full_duplex_test_segment(
            &mut spi,
            &Config::default().with_frequency(Rate::from_mhz(1)),
            4,
            4,
        );
        let second = full_duplex_test_segment(
            &mut spi,
            &Config::default()
                .with_frequency(Rate::from_mhz(2))
                .with_write_bit_order(esp_hal::spi::BitOrder::LsbFirst),
            8,
            8,
        );
        // A full-duplex final segment does not report segmented completion on S3 or C6.
        // End with a configuration-only half-duplex segment instead.
        let last = {
            let _clock = SegmentedTestClock::new();
            let _ = half_duplex_test_segment(true, None, None, 0, 0);
            SPI2::regs().user().modify(|_, w| w.usr_mosi().clear_bit());
            capture_test_segment()
        };
        let mut offset = first.encode(0xF, false, None, tx.as_mut_slice());
        tx.as_mut_slice()[offset..offset + 4].copy_from_slice(&[1, 2, 3, 4]);
        offset += 4;
        offset += second.encode(0xF, false, Some(&first), &mut tx.as_mut_slice()[offset..]);
        tx.as_mut_slice()[offset..offset + 8].copy_from_slice(&[5, 6, 7, 8, 9, 10, 11, 12]);
        offset += 8;
        offset += last.encode(0xF, true, Some(&second), &mut tx.as_mut_slice()[offset..]);
        tx.set_length(offset);
        rx.set_length(12);
        // A regular transfer after this sequence must use the saved configuration.
        spi.apply_config(&Config::default()).unwrap();
        (spi, rx, tx)
    }

    #[test]
    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    fn test_segmented_transfer(ctx: Context) {
        let (spi, rx, tx) = segmented_buffers(ctx);
        let transfer = spi
            .segmented_transfer(0xF, rx, tx)
            .map_err(|e| e.0)
            .unwrap();
        let (result, spi, mut rx, mut tx) = transfer.wait();
        result.unwrap();
        let expected = [
            1,
            2,
            3,
            4,
            5u8.reverse_bits(),
            6u8.reverse_bits(),
            7u8.reverse_bits(),
            8u8.reverse_bits(),
            9u8.reverse_bits(),
            10u8.reverse_bits(),
            11u8.reverse_bits(),
            12u8.reverse_bits(),
        ];
        assert_eq!(&rx.as_slice()[..12], &expected);
        tx.as_mut_slice()[..4].copy_from_slice(&[1, 2, 3, 4]);
        tx.set_length(4);
        rx.set_length(4);
        let transfer = spi.transfer_buffers(4, rx, 4, tx).map_err(|e| e.0).unwrap();
        let (_, (rx, _)) = transfer.wait();
        assert_eq!(&rx.as_slice()[..4], &[1, 2, 3, 4]);
    }

    #[test]
    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    async fn test_segmented_magic_error_and_retry(ctx: Context) {
        use esp_hal::spi::master::SegmentedTransferError;
        let (spi, rx, tx) = segmented_buffers(ctx);
        let mut transfer = spi
            .into_async()
            .segmented_transfer(0, rx, tx)
            .map_err(|e| e.0)
            .unwrap();
        assert_eq!(
            transfer.wait_for_done().await,
            Err(SegmentedTransferError::MagicMismatch)
        );
        let (result, spi, rx, tx) = transfer.wait();
        assert_eq!(result, Err(SegmentedTransferError::MagicMismatch));
        let mut transfer = spi
            .segmented_transfer(0xF, rx, tx)
            .map_err(|e| e.0)
            .unwrap();
        transfer.wait_for_done().await.unwrap();
        let (result, _, rx, _) = transfer.wait();
        result.unwrap();
        assert_eq!(&rx.as_slice()[..4], &[1, 2, 3, 4]);
    }

    #[test]
    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    fn test_segmented_cancel_and_retry(ctx: Context) {
        use esp_hal::spi::master::SegmentedTransferError;
        let (mut spi, mut rx, mut tx) = segmented_buffers(ctx);
        let segment = full_duplex_test_segment(
            &mut spi,
            &Config::default().with_frequency(Rate::from_khz(100)),
            16000,
            16000,
        );
        let size = segment.encode(0xF, true, None, tx.as_mut_slice());
        tx.as_mut_slice()[size..size + 16000].fill(0x5A);
        tx.set_length(size + 16000);
        rx.set_length(16000);
        let mut transfer = spi
            .segmented_transfer(0xF, rx, tx)
            .map_err(|e| e.0)
            .unwrap();
        transfer.cancel();
        let (result, spi, mut rx, mut tx) = transfer.wait();
        assert_eq!(result, Err(SegmentedTransferError::Cancelled));
        tx.as_mut_slice()[..4].fill(0xA5);
        tx.set_length(4);
        rx.set_length(4);
        let transfer = spi.transfer_buffers(4, rx, 4, tx).map_err(|e| e.0).unwrap();
        let (_, (rx, _)) = transfer.wait();
        assert_eq!(&rx.as_slice()[..4], &[0xA5; 4]);
    }

    #[test]
    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    async fn test_segmented_truncated_payload(ctx: Context) {
        use esp_hal::{dma::DmaError, spi::master::SegmentedTransferError};
        let (mut spi, mut rx, mut tx) = segmented_buffers(ctx);
        let segment = full_duplex_test_segment(&mut spi, &Config::default(), 16, 16);
        let size = segment.encode(0xF, true, None, tx.as_mut_slice());
        tx.set_length(size);
        rx.set_length(16);
        let mut transfer = spi
            .into_async()
            .segmented_transfer(0xF, rx, tx)
            .map_err(|e| e.0)
            .unwrap();
        assert_eq!(
            transfer.wait_for_done().await,
            Err(SegmentedTransferError::Dma(DmaError::BufferTooSmall))
        );
    }

    #[test]
    #[cfg(all(spi_master_has_dma_segmented_transfer, spi_master_version = "3"))]
    fn test_segmented_half_duplex_read(ctx: Context) {
        let spi = ctx.spi.with_miso(Level::High).with_dma(ctx.dma_channel);
        let mut rx = DmaRxBuf::new(
            DmaAlignedMut::new(ctx.rx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.rx_buffer).unwrap(),
        )
        .unwrap();
        let mut tx = DmaTxBuf::new(
            DmaAlignedMut::new(ctx.tx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.tx_buffer).unwrap(),
        )
        .unwrap();
        let first = half_duplex_test_segment(false, Some(0x9F), None, 0, 4);
        let second = half_duplex_test_segment(false, None, Some((0x123456, 24)), 8, 8);
        let mut size = first.encode(0xF, false, None, tx.as_mut_slice());
        size += second.encode(0xF, true, Some(&first), &mut tx.as_mut_slice()[size..]);
        tx.set_length(size);
        rx.set_length(12);
        let transfer = spi
            .segmented_transfer(0xF, rx, tx)
            .map_err(|e| e.0)
            .unwrap();
        let (result, _, rx, _) = transfer.wait();
        result.unwrap();
        assert_eq!(&rx.as_slice()[..12], &[0xFF; 12]);
    }

    #[test]
    #[cfg(all(
        spi_master_has_dma_segmented_transfer,
        spi_master_version = "3",
        pcnt_driver_supported
    ))]
    fn test_segmented_half_duplex_write(ctx: Context) {
        let counter = set_up_pcnt!(ctx, sclk_input);
        let spi = ctx.spi.with_dma(ctx.dma_channel);
        let mut rx = DmaRxBuf::new(
            DmaAlignedMut::new(ctx.rx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.rx_buffer).unwrap(),
        )
        .unwrap();
        let mut tx = DmaTxBuf::new(
            DmaAlignedMut::new(ctx.tx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.tx_buffer).unwrap(),
        )
        .unwrap();
        let first = half_duplex_test_segment(true, Some(0x02), Some((0x1234, 16)), 8, 4);
        let second = half_duplex_test_segment(true, None, None, 0, 8);
        let mut size = first.encode(0xF, false, None, tx.as_mut_slice());
        tx.as_mut_slice()[size..size + 4].fill(0x5A);
        size += 4;
        size += second.encode(0xF, true, Some(&first), &mut tx.as_mut_slice()[size..]);
        tx.as_mut_slice()[size..size + 8].fill(0xA5);
        tx.set_length(size + 8);
        rx.set_length(0);
        let transfer = spi
            .segmented_transfer(0xF, rx, tx)
            .map_err(|e| e.0)
            .unwrap();
        let (result, _, _, _) = transfer.wait();
        result.unwrap();
        assert_eq!(counter.value(), 128);
    }

    #[test]
    #[cfg(any(spi_master_dma_engine = "AHB_GDMA", spi_master_dma_engine = "AXI_GDMA"))]
    fn test_dma_retries_after_tx_start_error(ctx: Context) {
        const DATA: [u8; 4] = [0xde, 0xad, 0xbe, 0xef];
        let rx = dma_rx_buffer!(DATA.len()).unwrap();
        let mut tx = RejectingTxBuffer {
            buffer: dma_tx_buffer!(DATA.len()).unwrap(),
            reject: true,
        };
        tx.buffer.fill(&DATA);
        let spi = ctx.spi.with_dma(ctx.dma_channel);

        let Err((error, spi, rx, mut tx)) = spi.transfer_buffers(DATA.len(), rx, DATA.len(), tx)
        else {
            panic!("Expected a TX descriptor error");
        };
        assert_eq!(
            error,
            esp_hal::spi::Error::DmaError(esp_hal::dma::DmaError::DescriptorError)
        );

        tx.reject = false;
        tx.buffer.fill(&DATA);
        let (_, (rx, _)) = spi
            .transfer_buffers(DATA.len(), rx, DATA.len(), tx)
            .map_err(|(error, _, _, _)| error)
            .unwrap()
            .wait();
        assert_eq!(rx.as_slice(), &DATA);
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_asymmetric_dma_transfer(ctx: Context) {
        const WRITE_SIZE: usize = 4;
        const READ_SIZE: usize = 2;
        let dma_rx_buf = dma_rx_buffer!(4).unwrap();
        let mut dma_tx_buf = dma_tx_buffer!(4).unwrap();

        dma_tx_buf.fill(&[0xde, 0xad, 0xbe, 0xef]);

        let spi = ctx.spi.with_dma(ctx.dma_channel);
        let transfer = spi
            .transfer_buffers(READ_SIZE, dma_rx_buf, WRITE_SIZE, dma_tx_buf)
            .map_err(|e| e.0)
            .unwrap();
        let (spi, (dma_rx_buf, mut dma_tx_buf)) = transfer.wait();
        assert_eq!(
            dma_tx_buf.as_slice()[0..READ_SIZE],
            dma_rx_buf.as_slice()[0..READ_SIZE]
        );

        // Try transfer again to make sure DMA isn't in a broken state.

        dma_tx_buf.fill(&[0xaa, 0xdd, 0xef, 0xbe]);

        let transfer = spi
            .transfer_buffers(READ_SIZE, dma_rx_buf, WRITE_SIZE, dma_tx_buf)
            .map_err(|e| e.0)
            .unwrap();
        let (_, (dma_rx_buf, dma_tx_buf)) = transfer.wait();
        assert_eq!(
            dma_tx_buf.as_slice()[0..READ_SIZE],
            dma_rx_buf.as_slice()[0..READ_SIZE]
        );
    }

    #[test]
    #[cfg(all(pcnt_driver_supported, spi_master_supports_dma))]
    fn test_dma_bus_read_write_pcnt(ctx: Context) {
        // Test logic
        fn test_write(
            spi: &mut SpiDma<'_, Blocking>,
            miso_pulse_counter: &Unit<'_>,
            tx_buf: &mut [u8],
            rx_buf: &mut [u8],
        ) {
            // Fill the buffer with data where each byte has 3 pos edges.
            tx_buf.fill(0b0110_1010);

            for _ in 1..4 {
                miso_pulse_counter.clear();

                // Preset as 5, expect 0 repeated receive
                rx_buf.fill(5);
                spi.read(rx_buf).unwrap();
                assert!(rx_buf.iter().all(|&b| b == 0));

                spi.write(tx_buf).unwrap();
                assert_eq!(miso_pulse_counter.value(), count_edges(tx_buf));
            }
        }

        // Set up SPI
        let dma_rx_buf = dma_rx_buffer!(4).unwrap();
        let dma_tx_buf = dma_tx_buffer!(4).unwrap();

        let miso_pulse_counter = set_up_pcnt!(ctx, miso_input);

        let mut spi = ctx
            .spi
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf);

        // Run test with various buffer sizes
        run_test_in_all_memory_regions::<4>(|tx_buf, rx_buf| {
            test_write(&mut spi, &miso_pulse_counter, tx_buf, rx_buf);
        });
        run_test_in_all_memory_regions::<128>(|tx_buf, rx_buf| {
            test_write(&mut spi, &miso_pulse_counter, tx_buf, rx_buf);
        });
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_dma_bus_symmetric_transfer(ctx: Context) {
        let dma_rx_buf = dma_rx_buffer!(128).unwrap();
        let dma_tx_buf = dma_tx_buffer!(128).unwrap();

        let mut spi = ctx
            .spi
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf);

        fn test(spi: &mut SpiDma<'_, Blocking>, tx_buf: &mut [u8], rx_buf: &mut [u8]) {
            // Fill TX buffer with data
            let mut i = 0u8;
            tx_buf.fill_with(|| {
                let byte = i;
                i = i.wrapping_add(1);
                byte
            });

            defmt::debug!("Symmetric transfer");

            spi.transfer(rx_buf, tx_buf).unwrap();
            assert_eq!(tx_buf, rx_buf);

            rx_buf.fill(0);

            defmt::debug!("Asymmetric transfer - read more than write");

            let asymmetric_rx_len = rx_buf.len();
            let asymmetric_tx_len = tx_buf.len() / 2;
            let smaller_len = asymmetric_rx_len.min(asymmetric_tx_len);
            spi.transfer(
                &mut rx_buf[0..asymmetric_rx_len],
                &tx_buf[0..asymmetric_tx_len],
            )
            .unwrap();
            assert_eq!(tx_buf[0..smaller_len], rx_buf[0..smaller_len]);

            rx_buf.fill(0);

            defmt::debug!("Asymmetric transfer - write more than read");

            let asymmetric_rx_len = rx_buf.len() / 2;
            let asymmetric_tx_len = tx_buf.len();
            let smaller_len = asymmetric_rx_len.min(asymmetric_tx_len);
            spi.transfer(
                &mut rx_buf[0..asymmetric_rx_len],
                &tx_buf[0..asymmetric_tx_len],
            )
            .unwrap();
            assert_eq!(tx_buf[0..smaller_len], rx_buf[0..smaller_len]);
        }

        run_test_in_all_memory_regions::<4>(|tx_buf, rx_buf| test(&mut spi, tx_buf, rx_buf));
        run_test_in_all_memory_regions::<48>(|tx_buf, rx_buf| test(&mut spi, tx_buf, rx_buf));
        run_test_in_all_memory_regions::<63>(|tx_buf, rx_buf| test(&mut spi, tx_buf, rx_buf));
        // This test case exists because it (63-68 bytes) timed out on S2 when originally added.
        run_test_in_all_memory_regions::<64>(|tx_buf, rx_buf| test(&mut spi, tx_buf, rx_buf));
        run_test_in_all_memory_regions::<4096>(|tx_buf, rx_buf| test(&mut spi, tx_buf, rx_buf));
    }

    #[test]
    #[cfg(all(pcnt_driver_supported, spi_master_supports_dma))]
    async fn test_async_dma_read_dma_write_pcnt(ctx: Context) {
        let dma_rx_buf = dma_rx_buffer!(4).unwrap();
        let dma_tx_buf = dma_tx_buffer!(4).unwrap();
        let mut spi = ctx
            .spi
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf)
            .into_async();

        let miso_pulse_counter = set_up_pcnt!(ctx, miso_input);

        async fn test_write(
            spi: &mut SpiDma<'_, Async>,
            miso_pulse_counter: &Unit<'_>,
            tx_buf: &mut [u8],
            rx_buf: &mut [u8],
        ) {
            tx_buf.fill(0b0110_1010);

            for _ in 1..4 {
                miso_pulse_counter.clear();

                rx_buf.fill(5);
                SpiBusAsync::read(spi, rx_buf).await.unwrap();
                assert!(rx_buf.iter().all(|&b| b == 0));

                SpiBusAsync::write(spi, tx_buf).await.unwrap();
                assert_eq!(miso_pulse_counter.value(), count_edges(tx_buf));
            }
        }

        run_async_test_in_all_memory_regions::<4>(async |tx_buf, rx_buf| {
            test_write(&mut spi, &miso_pulse_counter, tx_buf, rx_buf).await;
        })
        .await;
        run_async_test_in_all_memory_regions::<128>(async |tx_buf, rx_buf| {
            test_write(&mut spi, &miso_pulse_counter, tx_buf, rx_buf).await;
        })
        .await;
    }

    #[test]
    #[cfg(all(pcnt_driver_supported, spi_master_supports_dma))]
    async fn test_async_dma_read_dma_transfer_pcnt(ctx: Context) {
        let dma_rx_buf = dma_rx_buffer!(4).unwrap();
        let dma_tx_buf = dma_tx_buffer!(4).unwrap();
        let mut spi = ctx
            .spi
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf)
            .into_async();

        let miso_pulse_counter = set_up_pcnt!(ctx, miso_input);

        async fn test_transfer(
            spi: &mut SpiDma<'_, Async>,
            miso_pulse_counter: &Unit<'_>,
            tx_buf: &mut [u8],
            rx_buf: &mut [u8],
        ) {
            tx_buf.fill(0b0110_1010);

            for _ in 1..4 {
                miso_pulse_counter.clear();

                rx_buf.fill(5);
                SpiBusAsync::read(spi, rx_buf).await.unwrap();
                assert!(rx_buf.iter().all(|&b| b == 0));

                SpiBusAsync::transfer(spi, rx_buf, tx_buf).await.unwrap();
                assert_eq!(miso_pulse_counter.value(), count_edges(tx_buf));
                assert_eq!(tx_buf, rx_buf);
            }
        }

        run_async_test_in_all_memory_regions::<4>(async |tx_buf, rx_buf| {
            test_transfer(&mut spi, &miso_pulse_counter, tx_buf, rx_buf).await;
        })
        .await;
        run_async_test_in_all_memory_regions::<128>(async |tx_buf, rx_buf| {
            test_transfer(&mut spi, &miso_pulse_counter, tx_buf, rx_buf).await;
        })
        .await;
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_write_read(ctx: Context) {
        let spi = ctx
            .spi
            .with_mosi(NoPin)
            .with_miso(Level::High)
            .with_dma(ctx.dma_channel);

        let mut dma_rx_buf = dma_rx_buffer!(4).unwrap();
        let mut dma_tx_buf = dma_tx_buffer!(4).unwrap();

        dma_tx_buf.fill(&[0xde, 0xad, 0xbe, 0xef]);

        let transfer = spi
            .write_buffer(dma_tx_buf.len(), dma_tx_buf)
            .map_err(|e| e.0)
            .unwrap();
        let (spi, dma_tx_buf) = transfer.wait();

        dma_rx_buf.as_mut_slice().fill(0);
        let transfer = spi
            .read_buffer(dma_rx_buf.len(), dma_rx_buf)
            .map_err(|e| e.0)
            .unwrap();
        let (spi, mut dma_rx_buf) = transfer.wait();

        let transfer = spi
            .write_buffer(dma_tx_buf.len(), dma_tx_buf)
            .map_err(|e| e.0)
            .unwrap();
        let (spi, _dma_tx_buf) = transfer.wait();

        dma_rx_buf.as_mut_slice().fill(0);
        let transfer = spi
            .read_buffer(dma_rx_buf.len(), dma_rx_buf)
            .map_err(|e| e.0)
            .unwrap();
        let (_, dma_rx_buf) = transfer.wait();

        assert_eq!(&[0xff, 0xff, 0xff, 0xff], dma_rx_buf.as_slice());
    }

    // Move the `cancel_stops_basic_async_spi_*` tests to the `stable` module once
    // `Config::with_clock_source` is stable.
    async fn check_cancel_stops_basic_async_spi(
        mut ctx: Context,
        op: impl AsyncFnOnce(&mut Spi<'static, esp_hal::Async>, &mut [u8], &mut [u8]),
    ) {
        use embassy_futures::select::{Either, select};

        // At 100 kHz, a 64-byte FIFO chunk takes ~5.12 ms. Cancelling after 500 µs
        // leaves ~4.6 ms of that chunk if cancelling does not abort it.
        ctx.spi
            .apply_config(&{
                let config = Config::default().with_frequency(Rate::from_khz(100));
                #[cfg(soc_clock_node_spi_function_clock_is_configurable)]
                let config = config.with_clock_source(xtal_clock_source());
                config
            })
            .unwrap();

        let mut spi = ctx.spi.into_async();

        let cancel = async {
            let start = Instant::now();
            while start.elapsed() < Duration::from_micros(500) {
                embassy_futures::yield_now().await;
            }
        };
        let result = select(op(&mut spi, ctx.rx_buffer, ctx.tx_buffer), cancel).await;
        hil_test::assert_matches!(result, Either::Second(_), "Operation was not cancelled");

        // A transfer waits for the peripheral to become idle before it starts. If a
        // chunk was left over, its rest (~4.6 ms) is clocked out before this transfer's
        // own ~320 µs. That is true whether the chunk kept running, or was frozen
        // because releasing the clock guard turned off the SPI function clock.
        let write = [0xde, 0xad, 0xbe, 0xef];
        let mut read = [0x00; 4];
        let start = Instant::now();
        SpiBusAsync::transfer(&mut spi, &mut read, &write)
            .await
            .expect("Transfer after cancel failed");
        let elapsed = start.elapsed();
        assert_eq!(write, read);
        assert!(
            elapsed < Duration::from_millis(2),
            "Transfer after cancel took too long ({:?}), leftover chunk was not aborted",
            elapsed
        );
    }

    #[test]
    async fn cancel_stops_basic_async_spi_transfer_in_place(ctx: Context) {
        check_cancel_stops_basic_async_spi(ctx, async |spi, _rx, tx| {
            SpiBusAsync::transfer_in_place(spi, tx).await.unwrap();
        })
        .await;
    }

    #[test]
    async fn cancel_stops_basic_async_spi_transfer(ctx: Context) {
        check_cancel_stops_basic_async_spi(ctx, async |spi, rx, tx| {
            SpiBusAsync::transfer(spi, rx, tx).await.unwrap();
        })
        .await;
    }

    #[test]
    async fn cancel_stops_basic_async_spi_write(ctx: Context) {
        check_cancel_stops_basic_async_spi(ctx, async |spi, _rx, tx| {
            SpiBusAsync::write(spi, tx).await.unwrap();
        })
        .await;
    }

    #[test]
    async fn cancel_stops_basic_async_spi_read(ctx: Context) {
        check_cancel_stops_basic_async_spi(ctx, async |spi, rx, _tx| {
            SpiBusAsync::read(spi, rx).await.unwrap();
        })
        .await;
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn cancel_stops_dma_transaction(mut ctx: Context) {
        // Slow down. At 80kHz, the transfer is supposed to take a bit over 3 seconds.
        // This means that without working cancellation, the test case should
        // fail.
        ctx.spi
            .apply_config(&{
                let config = Config::default().with_frequency(Rate::from_khz(80));
                #[cfg(soc_clock_node_spi_function_clock_is_configurable)]
                let config = config.with_clock_source(xtal_clock_source());
                config
            })
            .unwrap();

        // Set up a large buffer that would trigger a timeout
        let dma_rx_buf = DmaRxBuf::new(
            DmaAlignedMut::new(ctx.rx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.rx_buffer).unwrap(),
        )
        .unwrap();
        let dma_tx_buf = DmaTxBuf::new(
            DmaAlignedMut::new(ctx.tx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.tx_buffer).unwrap(),
        )
        .unwrap();

        let spi = ctx.spi.with_dma(ctx.dma_channel);

        let mut transfer = spi
            .transfer_buffers(dma_rx_buf.len(), dma_rx_buf, dma_tx_buf.len(), dma_tx_buf)
            .map_err(|e| e.0)
            .unwrap();

        transfer.cancel();
        transfer.wait();
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn can_transmit_after_cancel(mut ctx: Context) {
        // Slow down. At 80kHz, the transfer is supposed to take a bit over 3 seconds.

        ctx.spi
            .apply_config(&{
                let config = Config::default().with_frequency(Rate::from_khz(80));
                #[cfg(soc_clock_node_spi_function_clock_is_configurable)]
                let config = config.with_clock_source(xtal_clock_source());
                config
            })
            .unwrap();

        // Set up a large buffer that would trigger a timeout
        let mut dma_rx_buf = DmaRxBuf::new(
            DmaAlignedMut::new(ctx.rx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.rx_buffer).unwrap(),
        )
        .unwrap();
        let mut dma_tx_buf = DmaTxBuf::new(
            DmaAlignedMut::new(ctx.tx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.tx_buffer).unwrap(),
        )
        .unwrap();

        let mut spi = ctx.spi.with_dma(ctx.dma_channel);

        let mut transfer = spi
            .transfer_buffers(dma_rx_buf.len(), dma_rx_buf, dma_tx_buf.len(), dma_tx_buf)
            .map_err(|e| e.0)
            .unwrap();

        transfer.cancel();
        (spi, (dma_rx_buf, dma_tx_buf)) = transfer.wait();

        spi.apply_config(&Config::default().with_frequency(Rate::from_mhz(10)))
            .unwrap();

        let transfer = spi
            .transfer_buffers(dma_rx_buf.len(), dma_rx_buf, dma_tx_buf.len(), dma_tx_buf)
            .map_err(|e| e.0)
            .unwrap();

        let (_, (dma_rx_buf, dma_tx_buf)) = transfer.wait();
        if dma_tx_buf.as_slice() != dma_rx_buf.as_slice() {
            defmt::info!("dma_tx_buf: {:?}", dma_tx_buf.as_slice()[0..100]);
            defmt::info!("dma_rx_buf: {:?}", dma_rx_buf.as_slice()[0..100]);
            panic!("Failed to transmit after cancel");
        }
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    async fn cancelling_an_awaited_transfer_does_nothing(ctx: Context) {
        // Set up a large buffer that would trigger a timeout
        let dma_rx_buf = DmaRxBuf::new(
            DmaAlignedMut::new(ctx.rx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.rx_buffer).unwrap(),
        )
        .unwrap();
        let dma_tx_buf = DmaTxBuf::new(
            DmaAlignedMut::new(ctx.tx_descriptors).unwrap(),
            DmaAlignedMut::new(ctx.tx_buffer).unwrap(),
        )
        .unwrap();

        let spi = ctx.spi.with_dma(ctx.dma_channel).into_async();

        let mut transfer = spi
            .transfer_buffers(dma_rx_buf.len(), dma_rx_buf, dma_tx_buf.len(), dma_tx_buf)
            .map_err(|e| e.0)
            .unwrap();

        transfer.wait_for_done().await;
        transfer.cancel();

        transfer.wait_for_done().await;
        transfer.cancel();
        _ = transfer.wait();
    }

    #[test]
    fn transfer_works_after_half_duplex_operation(mut ctx: Context) {
        let mut buffer = [0u8; 4];
        ctx.spi
            .half_duplex_read(
                DataMode::Dual,
                Command::_8Bit(0x92, DataMode::SingleTwoDataLines),
                Address::_32Bit(0x000000_00, DataMode::Dual),
                0,
                &mut buffer,
            )
            .unwrap();

        #[cfg(pcnt_driver_supported)]
        let sclk_counter = set_up_pcnt!(ctx, sclk_input);

        const DATA: &[u8] = &[0xde, 0xad, 0xbe, 0xef];
        let mut buffer: [u8; 4] = [0x00u8; 4];
        buffer.copy_from_slice(DATA);

        ctx.spi
            .transfer(&mut buffer)
            .expect("Symmetric transfer failed");
        assert_eq!(buffer, DATA);

        // The received data cannot show leftover command and address phases, the clock count can.
        #[cfg(pcnt_driver_supported)]
        assert_eq!(sclk_counter.value(), 32);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn half_duplex_operation_works_after_nonblocking_write(mut ctx: Context) {
        // SpiBus::write returns before the transfer is complete. This test verifies that
        // half_duplex functions flush before they reconfigure the peripheral.
        let sclk_counter = set_up_pcnt!(ctx, sclk_input);

        ctx.spi
            .apply_config(&{
                let config = Config::default().with_frequency(Rate::from_khz(80));
                #[cfg(soc_clock_node_spi_function_clock_is_configurable)]
                let config = config.with_clock_source(xtal_clock_source());
                config
            })
            .unwrap();

        // 320 clock cycles
        let buffer = [0x00; 40];
        SpiBus::write(&mut ctx.spi, &buffer).expect("Write failed");

        // 160 clock cycles
        ctx.spi
            .half_duplex_write(DataMode::Dual, Command::None, Address::None, 0, &buffer)
            .unwrap();

        assert_eq!(sclk_counter.value(), 480);

        sclk_counter.clear();

        // 320 clock cycles
        let mut buffer = [0x00; 40];
        SpiBus::write(&mut ctx.spi, &buffer).expect("Write failed");

        // 160 clock cycles
        ctx.spi
            .half_duplex_read(DataMode::Dual, Command::None, Address::None, 0, &mut buffer)
            .unwrap();

        assert_eq!(sclk_counter.value(), 480);
    }

    #[test]
    #[cfg(all(spi_master_supports_dma, pcnt_driver_supported))]
    fn dma_transfer_works_with_nothing_to_read(ctx: Context) {
        ctx.pcnt_unit
            .channel0
            .set_edge_signal(ctx.miso_input.peripheral_input());
        ctx.pcnt_unit
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let dma_rx_buf = dma_rx_buffer!(4).unwrap();
        let dma_tx_buf = dma_tx_buffer!(4).unwrap();

        let mut spi = ctx
            .spi
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf);

        let tx_buf = [0x02, 0x02, 0x02, 0x02];
        spi.transfer(&mut [], &tx_buf).unwrap();

        assert_eq!(ctx.pcnt_unit.value(), 4);
    }

    #[test]
    #[cfg(all(spi_master_supports_dma, pcnt_driver_supported))]
    async fn async_dma_transfer_works_with_nothing_to_read(ctx: Context) {
        ctx.pcnt_unit
            .channel0
            .set_edge_signal(ctx.miso_input.peripheral_input());
        ctx.pcnt_unit
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let dma_rx_buf = dma_rx_buffer!(4).unwrap();
        let dma_tx_buf = dma_tx_buffer!(4).unwrap();

        let mut spi = ctx
            .spi
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf)
            .into_async();

        let tx_buf = [0x02, 0x02, 0x02, 0x02];
        spi.transfer_async(&mut [], &tx_buf).await.unwrap();

        assert_eq!(ctx.pcnt_unit.value(), 4);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn half_duplex_operation_resets_size_before_empty_write(mut ctx: Context) {
        // SpiBus::write returns before the transfer is complete. This test verifies that
        // half_duplex functions flush before they reconfigure the peripheral.
        let sclk_counter = set_up_pcnt!(ctx, sclk_input);

        ctx.spi
            .apply_config(&{
                let config = Config::default().with_frequency(Rate::from_khz(80));
                #[cfg(soc_clock_node_spi_function_clock_is_configurable)]
                let config = config.with_clock_source(xtal_clock_source());
                config
            })
            .unwrap();

        // 32 clock cycles
        let buffer = [0x00; 4];
        ctx.spi
            .half_duplex_write(DataMode::Single, Command::None, Address::None, 0, &buffer)
            .unwrap();

        // 8 clock cycles
        ctx.spi
            .half_duplex_write(
                DataMode::Dual,
                Command::_8Bit(0, DataMode::Single),
                Address::None,
                0,
                &[],
            )
            .unwrap();

        assert_eq!(sclk_counter.value(), 40);
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn dma_transfer_works_after_half_duplex_operation(mut ctx: Context) {
        let mut buffer = [0u8; 4];
        ctx.spi
            .half_duplex_read(
                DataMode::Dual,
                Command::_8Bit(0x92, DataMode::SingleTwoDataLines),
                Address::_32Bit(0x000000_00, DataMode::Dual),
                0,
                &mut buffer,
            )
            .unwrap();

        #[cfg(pcnt_driver_supported)]
        let sclk_counter = set_up_pcnt!(ctx, sclk_input);

        let dma_rx_buf = dma_rx_buffer!(4).unwrap();
        let dma_tx_buf = dma_tx_buffer!(4).unwrap();

        let mut spi = ctx
            .spi
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf);

        let tx_buf = [0xde, 0xad, 0xbe, 0xef];
        let mut rx_buf = [0; 4];
        spi.transfer(&mut rx_buf, &tx_buf).unwrap();
        assert_eq!(tx_buf, rx_buf);

        #[cfg(pcnt_driver_supported)]
        assert_eq!(sclk_counter.value(), 32);
    }

    #[test]
    fn test_clock_calculation_accuracy(mut ctx: Context) {
        fn core_clock_frequency(source: ClockSource) -> u32 {
            cfg_select! {
                soc_clock_node_spi_function_clock_is_configurable => {
                    SpiInstance::function_clock_config_frequency(source)
                }
                _ => SpiInstance::function_clock_source_frequency(source),
            }
        }

        #[track_caller]
        fn assert_frequency_roundtrips(ctx: &mut Context, source: ClockSource, input: u32) {
            let f_mst = core_clock_frequency(source);
            ctx.spi
                .apply_config(
                    &Config::default()
                        .with_frequency(Rate::from_hz(input))
                        .with_clock_source(source),
                )
                .unwrap();

            // Read back effective SCLK
            let spi2 = unsafe { SPI2::steal() };

            let clock = spi2.register_block().clock().read();

            let n = clock.clkcnt_n().bits() as u32 + 1;
            let pre = clock.clkdiv_pre().bits() as u32 + 1;

            let actual = f_mst.div_ceil(n * pre);

            assert_eq!(
                actual, input,
                "source: {:?} ({}), n={}, pre={}",
                source, f_mst, n, pre
            );
        }

        fn check_typical_values(ctx: &mut Context, source: ClockSource) {
            esp_hal::clock::ll::ClockTree::with(|clocks| {
                SpiInstance::Spi2.request_function_clock(clocks)
            });
            let f_min = core_clock_frequency(source).div_ceil(1024);
            for input in [0, f_min - 1] {
                assert_eq!(
                    ctx.spi.apply_config(
                        &Config::default()
                            .with_clock_source(source)
                            .with_frequency(Rate::from_hz(input)),
                    ),
                    Err(esp_hal::spi::master::ConfigError::FrequencyOutOfRange),
                );
            }
            assert_frequency_roundtrips(ctx, source, f_min);
            assert_frequency_roundtrips(ctx, source, core_clock_frequency(source));

            if f_min < 100_000 {
                assert_frequency_roundtrips(ctx, source, 100_000);
            }
            assert_frequency_roundtrips(ctx, source, 1_000_000);
            assert_frequency_roundtrips(ctx, source, 2_000_000);
        }

        #[cfg(any(esp32p4, esp32s31))]
        use esp_hal::clock::ll::SpiFunctionClockSclk;
        use esp_hal::{clock::ll::SpiInstance, spi::master::ClockSource};

        #[cfg(any(esp32, esp32s2, esp32s3))]
        check_typical_values(&mut ctx, ClockSource::Apb);
        #[cfg(not(any(esp32, esp32s2)))]
        check_typical_values(&mut ctx, xtal_clock_source());
        #[cfg(esp32c2)]
        check_typical_values(&mut ctx, ClockSource::Pll40m);
        #[cfg(any(esp32h2, esp32h4))]
        check_typical_values(&mut ctx, ClockSource::PllF48m);
        #[cfg(esp32c3)]
        check_typical_values(&mut ctx, ClockSource::Pll80m);
        #[cfg(esp32c6)]
        check_typical_values(&mut ctx, ClockSource::PllF80m);
        #[cfg(esp32c5)]
        check_typical_values(&mut ctx, ClockSource::PllF120m);
        #[cfg(any(esp32c5, esp32c61))]
        check_typical_values(&mut ctx, ClockSource::PllF160m);
        // The 480 MHz PLL, divided down to 80, 60 and 48 MHz. These hit every frequency
        // `check_typical_values` asks for exactly.
        #[cfg(esp32p4)]
        for div_num in [5, 7, 9] {
            check_typical_values(
                &mut ctx,
                ClockSource::new(SpiFunctionClockSclk::Spll, div_num),
            );
        }
        #[cfg(esp32s31)]
        for div_num in [5, 7, 9] {
            check_typical_values(
                &mut ctx,
                ClockSource::new(SpiFunctionClockSclk::Bbpll, div_num),
            );
        }
    }
}

#[cfg(all(dma_can_access_psram, feature = "unstable"))]
#[embedded_test::tests(default_timeout = 10)]
mod psram_dma {
    use esp_hal::{
        dma::{
            BurstSize,
            CHUNK_SIZE,
            DmaRxBuffer,
            DmaRxStreamBuf,
            DmaTxStreamBuf,
            aligned::DmaAlignedMut,
        },
        spi::master::{Spi, SpiDma},
    };
    use hil_test::{assert, assert_eq};

    use super::*;

    struct Context {
        spi: SpiDma<'static, Blocking>,
    }

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(
            esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()),
        );
        hil_test::init_logger!(peripherals);
        esp_alloc::psram_allocator!(peripherals.PSRAM, esp_hal::psram);

        let (mosi, miso) = hil_test::common_test_pins!(peripherals);
        let sclk = hil_test::unconnected_pin!(peripherals);

        let dma_channel = cfg_select! {
            spi_master_dma_engine = "SPI_DMA" => peripherals.DMA_SPI2,
            spi_master_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            spi_master_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };

        let spi = Spi::new(peripherals.SPI2, half_duplex_config())
            .unwrap()
            .with_sck(sclk)
            .with_miso(miso)
            .with_mosi(mosi)
            .with_dma(dma_channel);

        Context { spi }
    }

    #[test]
    fn test_psram_tx_loopback_size16(ctx: Context) {
        run_loopback_test!(ctx.spi, Size16);
    }

    #[test]
    #[cfg(not(dma_psram_max_burst = "16"))]
    fn test_psram_tx_loopback_size32(ctx: Context) {
        run_loopback_test!(ctx.spi, Size32);
    }

    #[test]
    #[cfg(not(any(dma_psram_max_burst = "16", dma_psram_max_burst = "32")))]
    fn test_psram_tx_loopback_size64(ctx: Context) {
        run_loopback_test!(ctx.spi, Size64);
    }

    #[test]
    fn test_psram_tx_burst_crosses_page(ctx: Context) {
        const SIZE: usize = 2048;
        const PAGE: usize = 512;
        // 20 B before a 512 B boundary, so a 32 B burst crosses a PSRAM page every 512 B.
        const OFFSET: usize = PAGE - 20;

        let layout = core::alloc::Layout::from_size_align(OFFSET + SIZE, PAGE).unwrap();
        let buffer = unsafe {
            let ptr = alloc::alloc::alloc(layout);
            if ptr.is_null() {
                alloc::alloc::handle_alloc_error(layout);
            }
            core::slice::from_raw_parts_mut(ptr.add(OFFSET), SIZE)
        };

        // The default PSRAM burst is 32 B, or the PSRAM limit if that is smaller.
        let descriptors = esp_hal::dma_descriptors_impl!(SIZE, CHUNK_SIZE);
        let dma_tx_buf = esp_hal::dma::DmaTxBuf::new(descriptors, unsafe {
            esp_hal::dma::aligned::DmaAlignedMut::new_unchecked(buffer)
        })
        .unwrap();
        let dma_rx_buf = esp_hal::dma_rx_buffer!(SIZE).unwrap();
        psram_run_loopback(ctx.spi, dma_tx_buf, dma_rx_buf);
    }

    const STREAM_SIZE: usize = 4096;

    // 3968 / 5 = 793, which is not a multiple of the default PSRAM block.
    const RX_STREAM_SIZE: usize = 31 * 128;
    const RX_STREAM_CHUNK: usize = 800;

    // 128 bytes covers every PSRAM cache line. The P4 L2 line can be 128 bytes.
    const PSRAM_ALLOC_ALIGN: usize = 128;

    // The buffer starts as zeros. The pattern has no zero byte, so a missed write is visible.
    fn stream_pattern(i: usize) -> u8 {
        (i % 251) as u8 + 1
    }

    fn assert_stream_pattern(data: &[u8], start: usize) {
        for (i, byte) in data.iter().enumerate() {
            assert_eq!(*byte, stream_pattern(start + i), "index {}", start + i);
        }
    }

    fn psram_buffer(size: usize) -> DmaAlignedMut<'static, [u8]> {
        let layout = core::alloc::Layout::from_size_align(size, PSRAM_ALLOC_ALIGN).unwrap();
        let buffer = unsafe {
            let ptr = alloc::alloc::alloc_zeroed(layout);
            if ptr.is_null() {
                alloc::alloc::handle_alloc_error(layout);
            }
            core::slice::from_raw_parts_mut(ptr, size)
        };
        let mut buffer = DmaAlignedMut::new(buffer).unwrap();
        // The zeros stay in the cache. A later write that skips write-back leaves
        // the zeros in PSRAM.
        buffer.writeback();
        buffer
    }

    // `DmaTxStreamBuf` needs auto write-back, which SPI DMA does not have.
    #[test]
    #[cfg(not(spi_master_dma_engine = "SPI_DMA"))]
    fn test_psram_tx_stream_buf(ctx: Context) {
        let descriptors = esp_hal::dma_descriptors_impl!(STREAM_SIZE, STREAM_SIZE / 4);
        let mut tx = DmaTxStreamBuf::new(descriptors, psram_buffer(STREAM_SIZE)).unwrap();
        let pushed = tx.push_with(|buf| {
            for (i, byte) in buf.iter_mut().enumerate() {
                *byte = stream_pattern(i);
            }
            buf.len()
        });
        assert_eq!(pushed, STREAM_SIZE);

        let rx = esp_hal::dma_rx_buffer!(STREAM_SIZE).unwrap();
        let transfer = ctx
            .spi
            .transfer_buffers(STREAM_SIZE, rx, STREAM_SIZE, tx)
            .map_err(|e| e.0)
            .unwrap();
        let (_, (rx, _)) = transfer.wait();

        assert_stream_pattern(rx.as_slice(), 0);
    }

    #[test]
    fn test_psram_rx_stream_buf(ctx: Context) {
        let descriptors = esp_hal::dma_descriptors_impl!(RX_STREAM_SIZE, RX_STREAM_CHUNK);
        let rx = DmaRxStreamBuf::new(descriptors, psram_buffer(RX_STREAM_SIZE)).unwrap();

        let mut tx = esp_hal::dma_tx_buffer!(RX_STREAM_SIZE).unwrap();
        for (i, byte) in tx.as_mut_slice().iter_mut().enumerate() {
            *byte = stream_pattern(i);
        }
        let transfer = ctx
            .spi
            .transfer_buffers(RX_STREAM_SIZE, rx, RX_STREAM_SIZE, tx)
            .map_err(|e| e.0)
            .unwrap();
        let (_, (rx, _)) = transfer.wait();

        let mut view = rx.into_view();
        let mut received = 0;
        loop {
            let data = view.peek();
            if data.is_empty() {
                break;
            }
            assert_stream_pattern(data, received);
            let len = data.len();
            received += len;
            view.consume(len);
        }
        assert_eq!(received, RX_STREAM_SIZE);
    }

    #[test]
    fn test_psram_rx_stream_buf_chunks_are_block_aligned(_ctx: Context) {
        let descriptors = esp_hal::dma_descriptors_impl!(RX_STREAM_SIZE, RX_STREAM_CHUNK);
        assert_eq!(descriptors.len(), 5);
        let rx = DmaRxStreamBuf::new(descriptors, psram_buffer(RX_STREAM_SIZE)).unwrap();
        let (descriptors, buffer) = rx.split();
        let mut next = buffer.as_ptr();
        for descriptor in descriptors.iter() {
            assert_eq!(descriptor.buffer.cast_const(), next);
            assert!(
                descriptor.size().is_multiple_of(BurstSize::Size16.bytes()),
                "size {}",
                descriptor.size()
            );
            next = next.wrapping_add(descriptor.size());
        }
        assert_eq!(next, buffer.as_ptr_range().end);
    }
}

// FIXME: Only validated on the ESP32-S3 HIL bench; other PSRAM chips pick up spurious PCNT pulses
// there.
#[cfg(all(esp32s3, feature = "unstable"))]
#[embedded_test::tests(default_timeout = 3)]
mod half_duplex_write_psram {
    use esp_hal::{
        Blocking,
        dma_rx_buffer,
        gpio::{Flex, interconnect::InputSignal},
        pcnt::{channel::EdgeMode, unit::Unit},
        spi::master::{Address, Command, DataMode, Spi, SpiDma},
    };

    use super::*;

    struct Context {
        spi: SpiDma<'static, Blocking>,
        pcnt_unit: Unit<'static>,
        pcnt_source: InputSignal<'static>,
    }

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(
            esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()),
        );
        hil_test::init_logger!(peripherals);
        esp_alloc::psram_allocator!(peripherals.PSRAM, esp_hal::psram);

        let sclk = peripherals.GPIO0;
        let (mosi, _) = hil_test::common_test_pins!(peripherals);

        let dma_channel = cfg_select! {
            spi_master_dma_engine = "SPI_DMA" => peripherals.DMA_SPI2,
            spi_master_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            spi_master_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };

        let mut mosi = Flex::new(mosi);
        mosi.set_input_enable(true);
        mosi.set_output_enable(true);
        let mosi_loopback = mosi.peripheral_input();

        let spi = Spi::new(peripherals.SPI2, half_duplex_config())
            .unwrap()
            .with_sck(sclk)
            .with_sio0(mosi)
            .with_dma(dma_channel);

        Context {
            spi,
            pcnt_unit: Unit::new(peripherals.PCNT0_UNIT0),
            pcnt_source: mosi_loopback,
        }
    }

    #[test]
    fn test_spi_writes_are_correctly_by_pcnt(ctx: Context) {
        const DMA_BUFFER_SIZE: usize = 4;
        let mut dma_tx_buf = dma_alloc_tx_buffer!(DMA_BUFFER_SIZE, Size32).unwrap();

        let unit = ctx.pcnt_unit;
        let mut spi = ctx.spi;

        unit.channel0.set_edge_signal(ctx.pcnt_source);
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        dma_tx_buf.fill(&[0b0110_1010; DMA_BUFFER_SIZE]);
        let transfer = spi
            .half_duplex_write_buffer(
                DataMode::SingleTwoDataLines,
                Command::None,
                Address::None,
                0,
                dma_tx_buf.len(),
                dma_tx_buf,
            )
            .map_err(|e| e.0)
            .unwrap();
        (spi, dma_tx_buf) = transfer.wait();

        assert_eq!(unit.value(), (3 * DMA_BUFFER_SIZE) as _);

        let transfer = spi
            .half_duplex_write_buffer(
                DataMode::SingleTwoDataLines,
                Command::None,
                Address::None,
                0,
                dma_tx_buf.len(),
                dma_tx_buf,
            )
            .map_err(|e| e.0)
            .unwrap();
        transfer.wait();

        assert_eq!(unit.value(), (6 * DMA_BUFFER_SIZE) as _);
    }

    #[test]
    fn test_spidmabus_writes_are_correctly_by_pcnt(ctx: Context) {
        const DMA_BUFFER_SIZE: usize = 4;
        let dma_tx_buf = dma_alloc_tx_buffer!(DMA_BUFFER_SIZE, Size32).unwrap();
        let dma_rx_buf = dma_rx_buffer!(1).unwrap();

        let unit = ctx.pcnt_unit;
        let mut spi = ctx.spi.with_buffers(dma_rx_buf, dma_tx_buf);

        unit.channel0.set_edge_signal(ctx.pcnt_source);
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let buffer = [0b0110_1010; DMA_BUFFER_SIZE];
        spi.half_duplex_write(
            DataMode::SingleTwoDataLines,
            Command::None,
            Address::None,
            0,
            &buffer,
        )
        .unwrap();

        assert_eq!(unit.value(), (3 * DMA_BUFFER_SIZE) as _);

        spi.half_duplex_write(
            DataMode::SingleTwoDataLines,
            Command::None,
            Address::None,
            0,
            &buffer,
        )
        .unwrap();

        assert_eq!(unit.value(), (6 * DMA_BUFFER_SIZE) as _);
    }
}

#[cfg(feature = "unstable")]
#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
mod read {
    #[cfg(spi_master_supports_dma)]
    use esp_hal::{dma_rx_buffer, dma_tx_buffer};
    use esp_hal::{
        gpio::{Level, Output, OutputConfig},
        spi::master::{Address, Command, DataMode, Spi},
    };

    use super::*;

    #[cfg(spi_master_supports_dma)]
    type DmaChannel<'a> = cfg_select! {
        spi_master_dma_engine = "SPI_DMA" => {
            esp_hal::peripherals::DMA_SPI2<'a>
        },
        spi_master_dma_engine = "AHB_GDMA" => {
            esp_hal::peripherals::DMA_CH0<'a>
        },
        spi_master_dma_engine = "AXI_GDMA" => {
            esp_hal::peripherals::DMA_AXI_CH0<'a>
        },
    };

    struct Context {
        spi: Spi<'static, Blocking>,
        miso_mirror: Output<'static>,
        #[cfg(spi_master_supports_dma)]
        dma_channel: DmaChannel<'static>,
    }

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        let sclk = peripherals.GPIO0;
        let (miso, miso_mirror) = hil_test::common_test_pins!(peripherals);

        let miso_mirror = Output::new(miso_mirror, Level::High, OutputConfig::default());

        #[cfg(spi_master_supports_dma)]
        let dma_channel = cfg_select! {
            spi_master_dma_engine = "SPI_DMA" => peripherals.DMA_SPI2,
            spi_master_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            spi_master_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };

        let spi = Spi::new(peripherals.SPI2, half_duplex_config())
            .unwrap()
            .with_sck(sclk)
            .with_miso(miso);

        Context {
            spi,
            miso_mirror,
            #[cfg(spi_master_supports_dma)]
            dma_channel,
        }
    }

    #[test]
    fn test_spi_reads_correctly_from_gpio_pin(mut ctx: Context) {
        const BUFFER_SIZE: usize = 145;

        ctx.miso_mirror.set_low();

        let mut rx_buf = [0u8; BUFFER_SIZE];
        let mut spi = ctx.spi;

        spi.half_duplex_read(
            DataMode::SingleTwoDataLines,
            Command::None,
            Address::None,
            0,
            &mut rx_buf,
        )
        .unwrap();

        assert_eq!(rx_buf.as_slice(), &[0x00; BUFFER_SIZE]);

        ctx.miso_mirror.set_high();

        spi.half_duplex_read(
            DataMode::SingleTwoDataLines,
            Command::None,
            Address::None,
            0,
            &mut rx_buf,
        )
        .unwrap();

        assert_eq!(rx_buf.as_slice(), &[0xFF; BUFFER_SIZE]);
    }

    #[test]
    async fn test_spi_reads_correctly_from_gpio_pin_async(mut ctx: Context) {
        const BUFFER_SIZE: usize = 145;

        ctx.miso_mirror.set_low();

        let mut rx_buf = [0u8; BUFFER_SIZE];
        let mut spi = ctx.spi.into_async();

        spi.half_duplex_read_async(
            DataMode::SingleTwoDataLines,
            Command::None,
            Address::None,
            0,
            &mut rx_buf,
        )
        .await
        .unwrap();

        assert_eq!(rx_buf.as_slice(), &[0x00; BUFFER_SIZE]);

        ctx.miso_mirror.set_high();

        spi.half_duplex_read_async(
            DataMode::SingleTwoDataLines,
            Command::None,
            Address::None,
            0,
            &mut rx_buf,
        )
        .await
        .unwrap();

        assert_eq!(rx_buf.as_slice(), &[0xFF; BUFFER_SIZE]);
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidma_reads_correctly_from_gpio_pin(mut ctx: Context) {
        const DMA_BUFFER_SIZE: usize = 4;

        let mut dma_rx_buf = dma_rx_buffer!(DMA_BUFFER_SIZE).unwrap();

        ctx.miso_mirror.set_low();

        let mut spi = ctx.spi.with_dma(ctx.dma_channel);

        let transfer = spi
            .half_duplex_read_buffer(
                DataMode::SingleTwoDataLines,
                Command::None,
                Address::None,
                0,
                dma_rx_buf.len(),
                dma_rx_buf,
            )
            .map_err(|e| e.0)
            .unwrap();
        (spi, dma_rx_buf) = transfer.wait();

        assert_eq!(dma_rx_buf.as_slice(), &[0x00; DMA_BUFFER_SIZE]);

        ctx.miso_mirror.set_high();

        let transfer = spi
            .half_duplex_read_buffer(
                DataMode::SingleTwoDataLines,
                Command::None,
                Address::None,
                0,
                dma_rx_buf.len(),
                dma_rx_buf,
            )
            .map_err(|e| e.0)
            .unwrap();

        (_, dma_rx_buf) = transfer.wait();

        assert_eq!(dma_rx_buf.as_slice(), &[0xFF; DMA_BUFFER_SIZE]);
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidmabus_reads_correctly_from_gpio_pin(mut ctx: Context) {
        const DMA_BUFFER_SIZE: usize = 4;

        let dma_rx_buf = dma_rx_buffer!(DMA_BUFFER_SIZE).unwrap();
        let dma_tx_buf = dma_tx_buffer!(1).unwrap();

        let mut spi = ctx
            .spi
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf);

        ctx.miso_mirror.set_low();

        let mut buffer = [0xAA; DMA_BUFFER_SIZE];
        spi.half_duplex_read(
            DataMode::SingleTwoDataLines,
            Command::None,
            Address::None,
            0,
            &mut buffer,
        )
        .unwrap();

        assert_eq!(buffer.as_slice(), &[0x00; DMA_BUFFER_SIZE]);

        ctx.miso_mirror.set_high();

        spi.half_duplex_read(
            DataMode::SingleTwoDataLines,
            Command::None,
            Address::None,
            0,
            &mut buffer,
        )
        .unwrap();

        assert_eq!(buffer.as_slice(), &[0xFF; DMA_BUFFER_SIZE]);
    }

    /// A DMA transfer must not leave the descriptor link armed.
    ///
    /// PDMA chips (ESP32, ESP32-S2) have no DMA enable bit in `dma_conf`: the
    /// peripheral reads from the descriptors instead of the FIFO for as long as
    /// a link is armed, so `disable_dma` has to clear them. Without that, the
    /// CPU-driven transfer that follows a DMA transfer is routed into the
    /// previous transfer's descriptors: the received data lands in the DMA
    /// buffer and the CPU reads back the bytes it just wrote into the FIFO.
    ///
    /// Note that a plain loopback cannot catch this. There the CPU transfer
    /// reads back what it wrote whether or not the link is stale, which is why
    /// this drives MISO to a level of its own and flips it between the two
    /// transfers. A transfer that is really sampling the pin follows the flip;
    /// one that is reading a stale FIFO cannot, and echoes `CPU_TX` instead.
    #[test]
    #[cfg(spi_master_supports_dma)]
    fn cpu_transfer_works_after_dma_transfer(mut ctx: Context) {
        const CPU_LEN: usize = 4;
        const DMA_LEN: usize = 64;
        /// Distinct from both mirror levels, so a stale FIFO cannot look like a
        /// correctly sampled pin.
        const CPU_TX: [u8; CPU_LEN] = [0xde, 0xad, 0xbe, 0xef];

        // Transfers shorter than this are driven by the CPU.
        ctx.spi
            .apply_config(&half_duplex_config().with_min_async_transfer_size(CPU_LEN + 1))
            .unwrap();

        let mut spi = ctx.spi.with_dma(ctx.dma_channel).with_buffers(
            dma_rx_buffer!(DMA_LEN).unwrap(),
            dma_tx_buffer!(DMA_LEN).unwrap(),
        );

        for (dma_level, cpu_level) in [(Level::Low, Level::High), (Level::High, Level::Low)] {
            let dma_expected = if dma_level == Level::High { 0xFF } else { 0x00 };
            let cpu_expected = if cpu_level == Level::High { 0xFF } else { 0x00 };

            // Long enough to go through DMA, which arms the link.
            ctx.miso_mirror.set_level(dma_level);
            let mut dma_rx = [0xAA; DMA_LEN];
            spi.transfer(&mut dma_rx, &[0x00; DMA_LEN]).unwrap();
            assert_eq!(dma_rx.as_slice(), &[dma_expected; DMA_LEN]);

            // Below the threshold, so this one goes through the FIFO.
            ctx.miso_mirror.set_level(cpu_level);
            let mut cpu_rx = [0xAA; CPU_LEN];
            spi.transfer(&mut cpu_rx, &CPU_TX).unwrap();
            assert_eq!(cpu_rx.as_slice(), &[cpu_expected; CPU_LEN]);
        }
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn data_mode_combinations_are_not_rejected(ctx: Context) {
        const DMA_BUFFER_SIZE: usize = 4;

        let dma_rx_buf = dma_rx_buffer!(DMA_BUFFER_SIZE).unwrap();
        let dma_tx_buf = dma_tx_buffer!(DMA_BUFFER_SIZE).unwrap();

        let mut buffer = [0xAA; DMA_BUFFER_SIZE];
        let mut spi = ctx
            .spi
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf);

        let modes = [
            (Command::None, Address::None, DataMode::SingleTwoDataLines),
            (Command::None, Address::None, DataMode::Single),
            (Command::None, Address::None, DataMode::Dual),
            (Command::None, Address::None, DataMode::Quad),
            (
                Command::_8Bit(0x32, DataMode::Single),
                Address::_24Bit(0x2C << 8, DataMode::Single),
                DataMode::Single,
            ),
            (
                Command::_8Bit(0x32, DataMode::Single),
                Address::_24Bit(0x2C << 8, DataMode::Single),
                DataMode::Dual,
            ),
            (
                Command::_8Bit(0x32, DataMode::Single),
                Address::_24Bit(0x2C << 8, DataMode::Single),
                DataMode::Quad,
            ),
            (
                Command::_8Bit(0x32, DataMode::SingleTwoDataLines),
                Address::_24Bit(0x2C << 8, DataMode::SingleTwoDataLines),
                DataMode::Quad,
            ),
        ];

        for (command, address, data) in modes {
            if let Err(e) = spi.half_duplex_read(data, command, address, 0, &mut buffer) {
                panic!(
                    "Failed to read with command {:?}, address {:?}, data mode {:?}: {:?}",
                    command, address, data, e
                );
            }
        }
    }
}

#[cfg(all(pcnt_driver_supported, feature = "unstable"))]
#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
mod write {
    #[cfg(spi_master_supports_dma)]
    use esp_hal::{dma_rx_buffer, dma_tx_buffer};
    use esp_hal::{
        gpio::{Flex, interconnect::InputSignal},
        pcnt::{channel::EdgeMode, unit::Unit},
        spi::master::{Address, Command, DataMode, Spi},
    };

    use super::*;

    #[cfg(spi_master_supports_dma)]
    type DmaChannel<'a> = cfg_select! {
        spi_master_dma_engine = "SPI_DMA" => {
            esp_hal::peripherals::DMA_SPI2<'a>
        },
        spi_master_dma_engine = "AHB_GDMA" => {
            esp_hal::peripherals::DMA_CH0<'a>
        },
        spi_master_dma_engine = "AXI_GDMA" => {
            esp_hal::peripherals::DMA_AXI_CH0<'a>
        },
    };

    struct Context {
        spi: Spi<'static, Blocking>,
        pcnt_unit: Unit<'static>,
        pcnt_source: InputSignal<'static>,
        cs_unit: Unit<'static>,
        cs_source: InputSignal<'static>,
        sclk_unit: Unit<'static>,

        #[cfg(spi_master_supports_dma)]
        dma_channel: DmaChannel<'static>,
    }

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        let (mosi, _) = hil_test::common_test_pins!(peripherals);
        let (sclk, cs) = hil_test::i2c_pins!(peripherals);

        #[cfg(spi_master_supports_dma)]
        let dma_channel = cfg_select! {
            spi_master_dma_engine = "SPI_DMA" => peripherals.DMA_SPI2,
            spi_master_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            spi_master_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };

        let mut mosi = Flex::new(mosi);
        mosi.set_input_enable(true);
        mosi.set_output_enable(true);
        let mosi_loopback = mosi.peripheral_input();

        let mut cs = Flex::new(cs);
        cs.set_input_enable(true);
        cs.set_output_enable(true);
        let cs_loopback = cs.peripheral_input();

        let mut sclk = Flex::new(sclk);
        sclk.set_input_enable(true);
        sclk.set_output_enable(true);

        // Connecting an input through the GPIO matrix selects the GPIO function of the pin. Where
        // the pin has SCLK as IO MUX function, this must happen before the SPI driver selects it.
        let sclk_unit = Unit::new(peripherals.PCNT0_UNIT2);
        sclk_unit.set_filter(Some(10)).unwrap();
        sclk_unit.channel0.set_edge_signal(sclk.peripheral_input());
        sclk_unit
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let spi = Spi::new(peripherals.SPI2, half_duplex_config())
            .unwrap()
            .with_sck(sclk)
            .with_sio0(mosi)
            .with_cs(cs);

        Context {
            spi,
            pcnt_unit: Unit::new(peripherals.PCNT0_UNIT0),
            pcnt_source: mosi_loopback,
            cs_unit: Unit::new(peripherals.PCNT0_UNIT1),
            cs_source: cs_loopback,
            sclk_unit,
            #[cfg(spi_master_supports_dma)]
            dma_channel,
        }
    }

    const PATTERN: u8 = 0b0110_1010;
    const PATTERN_EDGES: usize = 3;
    const COMMAND_ADDRESS_BYTES: usize = 4;

    fn command(mode: DataMode) -> Command {
        Command::_8Bit(PATTERN as u16, mode)
    }

    fn address(mode: DataMode) -> Address {
        Address::_24Bit(u32::from_be_bytes([0, PATTERN, PATTERN, PATTERN]), mode)
    }

    struct BusCounters {
        mosi: Unit<'static>,
        cs: Unit<'static>,
        sclk: Unit<'static>,
    }

    impl BusCounters {
        fn clear(&self) {
            self.mosi.clear();
            self.cs.clear();
            self.sclk.clear();
        }

        #[track_caller]
        fn assert_command_address_write(&self, data_bytes: usize, dummy: u8) {
            let bytes = COMMAND_ADDRESS_BYTES + data_bytes;
            assert_eq!(self.sclk.value(), (8 * bytes + dummy as usize) as _);
            assert_eq!(self.mosi.value(), (PATTERN_EDGES * bytes) as _);
            assert_eq!(self.cs.value(), 1);
        }
    }

    struct Parts {
        spi: Spi<'static, Blocking>,
        counters: BusCounters,
        #[cfg(spi_master_supports_dma)]
        dma_channel: DmaChannel<'static>,
    }

    impl Context {
        fn into_parts(self) -> Parts {
            for (unit, source) in [
                (&self.pcnt_unit, self.pcnt_source),
                (&self.cs_unit, self.cs_source),
            ] {
                unit.channel0.set_edge_signal(source);
                unit.channel0
                    .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
            }

            Parts {
                spi: self.spi,
                counters: BusCounters {
                    mosi: self.pcnt_unit,
                    cs: self.cs_unit,
                    sclk: self.sclk_unit,
                },
                #[cfg(spi_master_supports_dma)]
                dma_channel: self.dma_channel,
            }
        }
    }

    fn perform_spi_command_address_writes_are_correctly_by_pcnt(ctx: Context, mode: DataMode) {
        let Parts {
            mut spi, counters, ..
        } = ctx.into_parts();
        let tx_buf = [PATTERN; 145];

        for dummy in [0, 4] {
            for data_bytes in [0, 1, tx_buf.len()] {
                counters.clear();
                spi.half_duplex_write(
                    mode,
                    command(mode),
                    address(mode),
                    dummy,
                    &tx_buf[..data_bytes],
                )
                .unwrap();
                counters.assert_command_address_write(data_bytes, dummy);
            }
        }
    }

    async fn perform_spi_command_address_writes_are_correctly_by_pcnt_async(
        ctx: Context,
        mode: DataMode,
    ) {
        let Parts { spi, counters, .. } = ctx.into_parts();
        let mut spi = spi.into_async();
        let tx_buf = [PATTERN; 145];

        for dummy in [0, 4] {
            for data_bytes in [0, 1, tx_buf.len()] {
                counters.clear();
                spi.half_duplex_write_async(
                    mode,
                    command(mode),
                    address(mode),
                    dummy,
                    &tx_buf[..data_bytes],
                )
                .await
                .unwrap();
                counters.assert_command_address_write(data_bytes, dummy);
            }
        }
    }

    #[cfg(spi_master_supports_dma)]
    fn perform_spidma_command_address_writes_are_correctly_by_pcnt(ctx: Context, mode: DataMode) {
        const DMA_BUFFER_SIZE: usize = 4;

        let Parts {
            spi,
            counters,
            dma_channel,
        } = ctx.into_parts();
        let mut spi = spi.with_dma(dma_channel);
        let mut dma_tx_buf = dma_tx_buffer!(DMA_BUFFER_SIZE).unwrap();
        dma_tx_buf.fill(&[PATTERN; DMA_BUFFER_SIZE]);

        for dummy in [0, 4] {
            for data_bytes in [0, 1, DMA_BUFFER_SIZE] {
                dma_tx_buf.set_length(data_bytes);
                counters.clear();
                let transfer = spi
                    .half_duplex_write_buffer(
                        mode,
                        command(mode),
                        address(mode),
                        dummy,
                        data_bytes,
                        dma_tx_buf,
                    )
                    .map_err(|e| e.0)
                    .unwrap();
                (spi, dma_tx_buf) = transfer.wait();
                counters.assert_command_address_write(data_bytes, dummy);
            }
        }
    }

    fn perform_spi_writes_are_correctly_by_pcnt(ctx: Context, mode: DataMode) {
        const BUFFER_SIZE: usize = 145;

        let tx_buf = &mut [0; BUFFER_SIZE];
        let unit = ctx.pcnt_unit;
        let cs_unit = ctx.cs_unit;
        let mut spi = ctx.spi;

        unit.channel0.set_edge_signal(ctx.pcnt_source);
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        cs_unit.channel0.set_edge_signal(ctx.cs_source);
        cs_unit
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        tx_buf.fill(0b0110_1010);

        spi.half_duplex_write(mode, Command::None, Address::None, 0, tx_buf)
            .unwrap();

        assert_eq!(unit.value(), (3 * BUFFER_SIZE) as _);
        assert_eq!(cs_unit.value(), 1);

        spi.half_duplex_write(mode, Command::None, Address::None, 0, tx_buf)
            .unwrap();

        assert_eq!(unit.value(), (6 * BUFFER_SIZE) as _);
        assert_eq!(cs_unit.value(), 2);
    }

    async fn perform_spi_writes_are_correctly_by_pcnt_async(ctx: Context, mode: DataMode) {
        const BUFFER_SIZE: usize = 145;

        let mut tx_buf = [0; BUFFER_SIZE];
        let unit = ctx.pcnt_unit;
        let cs_unit = ctx.cs_unit;
        let mut spi = ctx.spi.into_async();

        unit.channel0.set_edge_signal(ctx.pcnt_source);
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);
        cs_unit.channel0.set_edge_signal(ctx.cs_source);
        cs_unit
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        tx_buf.fill(0b0110_1010);

        spi.half_duplex_write_async(mode, Command::None, Address::None, 0, &tx_buf)
            .await
            .unwrap();

        assert_eq!(unit.value(), (3 * BUFFER_SIZE) as _);
        assert_eq!(cs_unit.value(), 1);
    }

    #[cfg(spi_master_supports_dma)]
    fn perform_spidma_writes_are_correctly_by_pcnt(ctx: Context, mode: DataMode) {
        const DMA_BUFFER_SIZE: usize = 4;

        let mut dma_tx_buf = dma_tx_buffer!(DMA_BUFFER_SIZE).unwrap();
        let unit = ctx.pcnt_unit;
        let mut spi = ctx.spi.with_dma(ctx.dma_channel);

        unit.channel0.set_edge_signal(ctx.pcnt_source);
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        dma_tx_buf.fill(&[0b0110_1010; DMA_BUFFER_SIZE]);

        let transfer = spi
            .half_duplex_write_buffer(
                mode,
                Command::None,
                Address::None,
                0,
                dma_tx_buf.len(),
                dma_tx_buf,
            )
            .map_err(|e| e.0)
            .unwrap();
        (spi, dma_tx_buf) = transfer.wait();

        assert_eq!(unit.value(), (3 * DMA_BUFFER_SIZE) as _);

        let transfer = spi
            .half_duplex_write_buffer(
                mode,
                Command::None,
                Address::None,
                0,
                dma_tx_buf.len(),
                dma_tx_buf,
            )
            .map_err(|e| e.0)
            .unwrap();
        let (_spi, _) = transfer.wait();

        assert_eq!(unit.value(), (6 * DMA_BUFFER_SIZE) as _);
    }

    #[cfg(spi_master_supports_dma)]
    fn perform_spidmabus_writes_are_correctly_by_pcnt(ctx: Context, mode: DataMode) {
        const DMA_BUFFER_SIZE: usize = 4;

        let dma_rx_buf = dma_rx_buffer!(DMA_BUFFER_SIZE).unwrap();
        let dma_tx_buf = dma_tx_buffer!(DMA_BUFFER_SIZE).unwrap();
        let unit = ctx.pcnt_unit;
        let mut spi = ctx
            .spi
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf);

        unit.channel0.set_edge_signal(ctx.pcnt_source);
        unit.channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let buffer = [0b0110_1010; DMA_BUFFER_SIZE];
        spi.half_duplex_write(mode, Command::None, Address::None, 0, &buffer)
            .unwrap();

        assert_eq!(unit.value(), (3 * DMA_BUFFER_SIZE) as _);

        spi.half_duplex_write(mode, Command::None, Address::None, 0, &buffer)
            .unwrap();

        assert_eq!(unit.value(), (6 * DMA_BUFFER_SIZE) as _);
    }

    #[test]
    fn test_spi_writes_are_correctly_by_pcnt(ctx: Context) {
        perform_spi_writes_are_correctly_by_pcnt(ctx, DataMode::SingleTwoDataLines);
    }

    #[test]
    async fn test_spi_writes_are_correctly_by_pcnt_async(ctx: Context) {
        perform_spi_writes_are_correctly_by_pcnt_async(ctx, DataMode::SingleTwoDataLines).await;
    }

    #[test]
    fn test_spi_writes_are_correctly_by_pcnt_tree_wire(ctx: Context) {
        perform_spi_writes_are_correctly_by_pcnt(ctx, DataMode::SingleTwoDataLines);
    }

    #[test]
    fn test_spi_writes_are_correctly_by_pcnt_four_wire(ctx: Context) {
        perform_spi_writes_are_correctly_by_pcnt(ctx, DataMode::Single);
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidma_writes_are_correctly_by_pcnt(ctx: Context) {
        perform_spidma_writes_are_correctly_by_pcnt(ctx, DataMode::SingleTwoDataLines);
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidmabus_writes_are_correctly_by_pcnt(ctx: Context) {
        perform_spidmabus_writes_are_correctly_by_pcnt(ctx, DataMode::SingleTwoDataLines);
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidma_writes_are_correctly_by_pcnt_tree_wire(ctx: Context) {
        perform_spidma_writes_are_correctly_by_pcnt(ctx, DataMode::SingleTwoDataLines);
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidmabus_writes_are_correctly_by_pcnt_tree_wire(ctx: Context) {
        perform_spidmabus_writes_are_correctly_by_pcnt(ctx, DataMode::SingleTwoDataLines);
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidma_writes_are_correctly_by_pcnt_four_wire(ctx: Context) {
        perform_spidma_writes_are_correctly_by_pcnt(ctx, DataMode::Single);
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidmabus_writes_are_correctly_by_pcnt_four_wire(ctx: Context) {
        perform_spidmabus_writes_are_correctly_by_pcnt(ctx, DataMode::Single);
    }

    #[test]
    fn test_spi_command_address_writes_are_correctly_by_pcnt(ctx: Context) {
        perform_spi_command_address_writes_are_correctly_by_pcnt(ctx, DataMode::SingleTwoDataLines);
    }

    #[test]
    fn test_spi_command_address_writes_are_correctly_by_pcnt_single(ctx: Context) {
        perform_spi_command_address_writes_are_correctly_by_pcnt(ctx, DataMode::Single);
    }

    #[test]
    async fn test_spi_command_address_writes_are_correctly_by_pcnt_async(ctx: Context) {
        perform_spi_command_address_writes_are_correctly_by_pcnt_async(
            ctx,
            DataMode::SingleTwoDataLines,
        )
        .await;
    }

    #[test]
    async fn test_spi_command_address_writes_are_correctly_by_pcnt_single_async(ctx: Context) {
        perform_spi_command_address_writes_are_correctly_by_pcnt_async(ctx, DataMode::Single).await;
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidma_command_address_writes_are_correctly_by_pcnt(ctx: Context) {
        perform_spidma_command_address_writes_are_correctly_by_pcnt(
            ctx,
            DataMode::SingleTwoDataLines,
        );
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidma_command_address_writes_are_correctly_by_pcnt_single(ctx: Context) {
        perform_spidma_command_address_writes_are_correctly_by_pcnt(ctx, DataMode::Single);
    }

    #[test]
    fn test_spi_quad_address_dummy_without_data_by_pcnt(ctx: Context) {
        let Parts {
            mut spi, counters, ..
        } = ctx.into_parts();
        let cmd = Command::_8Bit(PATTERN as u16, DataMode::SingleTwoDataLines);
        let addr = Address::_24Bit(0x10_10_10, DataMode::Quad);

        for dummy in [0, 5] {
            counters.clear();
            spi.half_duplex_write(DataMode::Quad, cmd, addr, dummy, &[])
                .unwrap();
            // 8 SCLK cycles for 1-line command + 6 SCLK cycles for 24-bit quad address + dummy.
            assert_eq!(counters.sclk.value(), (8 + 6 + dummy as usize) as _);
            assert_eq!(counters.cs.value(), 1);
        }
    }

    #[test]
    async fn test_spi_quad_address_dummy_without_data_by_pcnt_async(ctx: Context) {
        let Parts { spi, counters, .. } = ctx.into_parts();
        let mut spi = spi.into_async();
        let cmd = Command::_8Bit(PATTERN as u16, DataMode::SingleTwoDataLines);
        let addr = Address::_24Bit(0x10_10_10, DataMode::Quad);

        for dummy in [0, 5] {
            counters.clear();
            spi.half_duplex_write_async(DataMode::Quad, cmd, addr, dummy, &[])
                .await
                .unwrap();
            assert_eq!(counters.sclk.value(), (8 + 6 + dummy as usize) as _);
            assert_eq!(counters.cs.value(), 1);
        }
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    fn test_spidma_quad_address_dummy_without_data_by_pcnt(ctx: Context) {
        let Parts {
            spi,
            counters,
            dma_channel,
        } = ctx.into_parts();
        let mut spi = spi.with_dma(dma_channel);
        let mut dma_tx_buf = dma_tx_buffer!(4).unwrap();
        dma_tx_buf.set_length(0);
        let cmd = Command::_8Bit(PATTERN as u16, DataMode::SingleTwoDataLines);
        let addr = Address::_24Bit(0x10_10_10, DataMode::Quad);

        for dummy in [0, 5] {
            counters.clear();
            let transfer = spi
                .half_duplex_write_buffer(DataMode::Quad, cmd, addr, dummy, 0, dma_tx_buf)
                .map_err(|e| e.0)
                .unwrap();
            (spi, dma_tx_buf) = transfer.wait();
            assert_eq!(counters.sclk.value(), (8 + 6 + dummy as usize) as _);
            assert_eq!(counters.cs.value(), 1);
        }
    }

    #[test]
    #[cfg(spi_master_supports_dma)]
    async fn test_spidma_quad_address_dummy_without_data_by_pcnt_async(ctx: Context) {
        let Parts {
            spi,
            counters,
            dma_channel,
        } = ctx.into_parts();
        let mut spi = spi.with_dma(dma_channel).into_async();
        let cmd = Command::_8Bit(PATTERN as u16, DataMode::SingleTwoDataLines);
        let addr = Address::_24Bit(0x10_10_10, DataMode::Quad);

        for dummy in [0, 5] {
            counters.clear();
            spi.half_duplex_write_async(DataMode::Quad, cmd, addr, dummy, &[])
                .await
                .unwrap();
            assert_eq!(counters.sclk.value(), (8 + 6 + dummy as usize) as _);
            assert_eq!(counters.cs.value(), 1);
        }
    }
}

#[embedded_test::tests(default_timeout = 10, executor = hil_test::Executor::new())]
#[cfg(all(spi_slave_supports_dma, feature = "unstable"))]
mod spi_slave {
    #[cfg(spi_slave_supports_dma)]
    use esp_hal::{dma_rx_buffer, dma_tx_buffer};
    use esp_hal::{
        gpio::{Flex, Input, InputConfig, Level, OutputConfig, Pull},
        spi::{Mode, slave::Spi},
    };

    use super::*;

    #[cfg(spi_slave_supports_dma)]
    type DmaChannel<'a> = cfg_select! {
        spi_slave_dma_engine = "SPI_DMA" => {
            esp_hal::peripherals::DMA_SPI2<'a>
        },
        spi_slave_dma_engine = "AHB_GDMA" => {
            esp_hal::peripherals::DMA_CH0<'a>
        },
        spi_slave_dma_engine = "AXI_GDMA" => {
            esp_hal::peripherals::DMA_AXI_CH0<'a>
        },
    };

    struct Context {
        spi: Spi<'static, Blocking>,
        #[cfg(spi_slave_supports_dma)]
        dma_channel: DmaChannel<'static>,
        bitbang_spi: BitbangSpi,
    }

    struct BitbangSpi {
        sclk: Flex<'static>,
        mosi: Flex<'static>,
        miso: Input<'static>,
        cs: Flex<'static>,
    }

    impl BitbangSpi {
        fn new(
            sclk: Flex<'static>,
            mosi: Flex<'static>,
            miso: Input<'static>,
            cs: Flex<'static>,
        ) -> Self {
            Self {
                sclk,
                mosi,
                miso,
                cs,
            }
        }

        fn assert_cs(&mut self) {
            self.sclk.set_level(Level::Low);
            self.cs.set_level(Level::Low);
        }

        fn deassert_cs(&mut self) {
            self.sclk.set_level(Level::Low);
            self.cs.set_level(Level::High);
        }

        fn shift_bit(&mut self, bit: bool) -> bool {
            self.mosi.set_level(Level::from(bit));
            self.sclk.set_level(Level::High);
            let miso = self.miso.level().into();
            self.sclk.set_level(Level::Low);
            miso
        }

        fn shift_byte(&mut self, byte: u8) -> u8 {
            let mut out = 0;
            for i in 0..8 {
                let shift = 7 - i;
                out |= (self.shift_bit((byte >> shift) & 1 != 0) as u8) << shift;
            }
            out
        }

        fn transfer_buf(&mut self, rx: &mut [u8], tx: &[u8]) {
            self.assert_cs();
            for (tx, rx) in tx.iter().zip(rx.iter_mut()) {
                *rx = self.shift_byte(*tx);
            }
            self.deassert_cs();
        }
    }

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        let (mosi_pin, miso_pin) = hil_test::i2c_pins!(peripherals);
        let (sclk_pin, _) = hil_test::common_test_pins!(peripherals);
        let cs_pin = hil_test::unconnected_pin!(peripherals);

        #[cfg(spi_slave_supports_dma)]
        let dma_channel = cfg_select! {
            spi_slave_dma_engine = "SPI_DMA" => peripherals.DMA_SPI2,
            spi_slave_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            spi_slave_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };

        let mut mosi_gpio = Flex::new(mosi_pin);
        mosi_gpio.apply_output_config(&OutputConfig::default());
        mosi_gpio.set_level(Level::Low);
        mosi_gpio.set_output_enable(true);

        let mut cs_gpio = Flex::new(cs_pin);
        cs_gpio.apply_output_config(&OutputConfig::default());
        cs_gpio.set_level(Level::High);
        cs_gpio.set_output_enable(true);

        let mut sclk_gpio = Flex::new(sclk_pin);
        sclk_gpio.apply_output_config(&OutputConfig::default());
        sclk_gpio.set_level(Level::Low);
        sclk_gpio.set_output_enable(true);

        let mut miso_gpio = Flex::new(miso_pin);
        miso_gpio.set_input_enable(true);
        miso_gpio.apply_input_config(&InputConfig::default().with_pull(Pull::None));
        miso_gpio.apply_output_config(&OutputConfig::default());

        let cs = cs_gpio.peripheral_input();
        let sclk = sclk_gpio.peripheral_input();
        let mosi = mosi_gpio.peripheral_input();
        let (miso_in, miso_out) = unsafe { miso_gpio.split_into_drivers() };

        Context {
            spi: Spi::new(peripherals.SPI2, Mode::_1)
                .with_sck(sclk)
                .with_mosi(mosi)
                .with_miso(miso_out)
                .with_cs(cs),
            bitbang_spi: BitbangSpi::new(sclk_gpio, mosi_gpio, miso_in, cs_gpio),
            #[cfg(spi_slave_supports_dma)]
            dma_channel,
        }
    }

    #[test]
    fn test_basic_dma(mut ctx: Context) {
        const DMA_SIZE: usize = 32;

        let mut slave_receive = dma_rx_buffer!(DMA_SIZE).unwrap();
        let mut slave_send = dma_tx_buffer!(DMA_SIZE).unwrap();

        let spi = ctx.spi.with_dma(ctx.dma_channel);

        let master_send = &mut [0u8; DMA_SIZE];
        let master_receive = &mut [0xFFu8; DMA_SIZE];

        for (i, v) in master_send.iter_mut().enumerate() {
            *v = (i % 255) as u8;
        }
        for (i, v) in slave_send.as_mut_slice().iter_mut().enumerate() {
            *v = (254 - (i % 255)) as u8;
        }
        slave_receive.as_mut_slice().fill(0xFF);

        let transfer = spi
            .transfer(DMA_SIZE, slave_receive, DMA_SIZE, slave_send)
            .unwrap();

        ctx.bitbang_spi.transfer_buf(master_receive, master_send);

        (_, (slave_receive, slave_send)) = transfer.wait();

        assert_eq!(slave_receive.as_slice(), master_send);
        assert_eq!(master_receive, slave_send.as_slice());
    }

    #[test]
    #[cfg(any(spi_slave_dma_engine = "AHB_GDMA", spi_slave_dma_engine = "AXI_GDMA"))]
    fn test_dma_retries_after_tx_start_error(mut ctx: Context) {
        const MASTER_DATA: [u8; 4] = [0xde, 0xad, 0xbe, 0xef];
        const SLAVE_DATA: [u8; 4] = [0x12, 0x34, 0x56, 0x78];

        let rx = dma_rx_buffer!(MASTER_DATA.len()).unwrap();
        let mut tx = RejectingTxBuffer {
            buffer: dma_tx_buffer!(SLAVE_DATA.len()).unwrap(),
            reject: true,
        };
        tx.buffer.fill(&SLAVE_DATA);
        let spi = ctx.spi.with_dma(ctx.dma_channel);

        let Err((error, spi, rx, mut tx)) =
            spi.transfer(MASTER_DATA.len(), rx, SLAVE_DATA.len(), tx)
        else {
            panic!("Expected a TX descriptor error");
        };
        assert_eq!(
            error,
            esp_hal::spi::Error::DmaError(esp_hal::dma::DmaError::DescriptorError)
        );

        tx.reject = false;
        tx.buffer.fill(&SLAVE_DATA);
        let transfer = spi
            .write(SLAVE_DATA.len(), tx)
            .map_err(|(error, _, _)| error)
            .unwrap();
        let mut master_receive = [0u8; SLAVE_DATA.len()];
        ctx.bitbang_spi
            .transfer_buf(&mut master_receive, &MASTER_DATA);
        transfer.wait();

        assert_eq!(rx.as_slice(), &[0; MASTER_DATA.len()]);
        assert_eq!(master_receive, SLAVE_DATA);
    }
}

#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
#[cfg(all(spi_master_supports_dma, feature = "unstable"))]
mod qspi_dma {
    #[cfg(pcnt_driver_supported)]
    use esp_hal::gpio::Flex;
    #[cfg(pcnt_driver_supported)]
    use esp_hal::{
        Async,
        pcnt::{channel::EdgeMode, unit::Unit},
        peripherals::{PCNT0_UNIT0, PCNT0_UNIT1},
    };
    use esp_hal::{
        dma::{DmaRxBuf, DmaTxBuf},
        dma_rx_buffer,
        dma_tx_buffer,
        gpio::{AnyPin, Input, InputConfig, Level, Output, OutputConfig, Pull},
        spi::master::{Address, Command, Config, DataMode, Spi, SpiDma},
    };

    use super::*;

    type DmaChannel0<'a> = cfg_select! {
        spi_master_dma_engine = "SPI_DMA" => {
            esp_hal::peripherals::DMA_SPI2<'a>
        },
        spi_master_dma_engine = "AHB_GDMA" => {
            esp_hal::peripherals::DMA_CH0<'a>
        },
        spi_master_dma_engine = "AXI_GDMA" => {
            esp_hal::peripherals::DMA_AXI_CH0<'a>
        },
    };

    cfg_select! {
        esp32 => {
            const COMMAND_DATA_MODES: [DataMode; 1] = [DataMode::SingleTwoDataLines];
        }
        _ => {
            const COMMAND_DATA_MODES: [DataMode; 2] =
                [DataMode::SingleTwoDataLines, DataMode::Quad];
        }
    }

    type SpiUnderTest<'a> = SpiDma<'a, Blocking>;

    struct Context {
        spi: Spi<'static, Blocking>,
        #[cfg(pcnt_driver_supported)]
        pcnt_u0: PCNT0_UNIT0<'static>,
        #[cfg(pcnt_driver_supported)]
        pcnt_u1: PCNT0_UNIT1<'static>,
        dma_channel: DmaChannel0<'static>,
        gpios: [AnyPin<'static>; 3],
    }

    fn transfer_read(
        spi: SpiUnderTest,
        dma_rx_buf: DmaRxBuf,
        command: Command,
    ) -> (SpiUnderTest, DmaRxBuf) {
        let transfer = spi
            .half_duplex_read_buffer(
                DataMode::Quad,
                command,
                Address::None,
                0,
                dma_rx_buf.len(),
                dma_rx_buf,
            )
            .map_err(|e| e.0)
            .unwrap();
        transfer.wait()
    }

    fn transfer_write(
        spi: SpiUnderTest,
        dma_tx_buf: DmaTxBuf,
        write: u8,
        command_data_mode: DataMode,
    ) -> (SpiUnderTest, DmaTxBuf) {
        let transfer = spi
            .half_duplex_write_buffer(
                DataMode::Quad,
                Command::_8Bit(write as u16, command_data_mode),
                Address::_24Bit(
                    write as u32 | (write as u32) << 8 | (write as u32) << 16,
                    DataMode::Quad,
                ),
                0,
                dma_tx_buf.len(),
                dma_tx_buf,
            )
            .map_err(|e| e.0)
            .unwrap();
        transfer.wait()
    }

    #[cfg(pcnt_driver_supported)]
    fn transfer_write_cpu<'s>(
        mut spi: Spi<'s, Blocking>,
        tx_buf: &[u8],
        write: u8,
        command_data_mode: DataMode,
    ) -> Spi<'s, Blocking> {
        spi.half_duplex_write(
            DataMode::Quad,
            Command::_8Bit(write as u16, command_data_mode),
            Address::_24Bit(
                write as u32 | (write as u32) << 8 | (write as u32) << 16,
                DataMode::Quad,
            ),
            0,
            tx_buf,
        )
        .unwrap();
        spi
    }

    fn execute_read(mut spi: SpiUnderTest, mut miso_mirror: Output<'static>, expected: u8) {
        const DMA_BUFFER_SIZE: usize = 4;

        let mut dma_rx_buf = dma_rx_buffer!(DMA_BUFFER_SIZE).unwrap();

        miso_mirror.set_low();
        (spi, dma_rx_buf) = transfer_read(spi, dma_rx_buf, Command::None);
        assert_eq!(dma_rx_buf.as_slice(), &[0; DMA_BUFFER_SIZE]);

        miso_mirror.set_high();
        (_, dma_rx_buf) = transfer_read(spi, dma_rx_buf, Command::None);
        assert_eq!(dma_rx_buf.as_slice(), &[expected; DMA_BUFFER_SIZE]);
    }

    fn execute_write_read(mut spi: SpiUnderTest, mut mosi_mirror: Output<'static>, expected: u8) {
        const DMA_BUFFER_SIZE: usize = 4;

        let mut dma_rx_buf = dma_rx_buffer!(DMA_BUFFER_SIZE).unwrap();
        let mut dma_tx_buf = dma_tx_buffer!(DMA_BUFFER_SIZE).unwrap();

        dma_tx_buf.fill(&[0x00; DMA_BUFFER_SIZE]);

        for command_data_mode in COMMAND_DATA_MODES {
            (spi, dma_tx_buf) = transfer_write(spi, dma_tx_buf, expected, command_data_mode);

            mosi_mirror.set_high();

            (spi, dma_rx_buf) = transfer_read(
                spi,
                dma_rx_buf,
                Command::_8Bit(expected as u16, command_data_mode),
            );
            assert_eq!(dma_rx_buf.as_slice(), &[expected; DMA_BUFFER_SIZE]);
        }
    }

    #[cfg(pcnt_driver_supported)]
    fn execute_write(
        unit0: Unit<'_>,
        unit1: Unit<'_>,
        mut spi: SpiUnderTest<'_>,
        write: u8,
        data_on_multiple_pins: bool,
    ) {
        const DMA_BUFFER_SIZE: usize = 4;

        let mut dma_tx_buf = dma_tx_buffer!(DMA_BUFFER_SIZE).unwrap();

        for command_data_mode in COMMAND_DATA_MODES {
            dma_tx_buf.fill(&[write; DMA_BUFFER_SIZE]);

            unit0.clear();
            unit1.clear();
            (spi, dma_tx_buf) = transfer_write(spi, dma_tx_buf, write, command_data_mode);
            assert_eq!(unit0.value() + unit1.value(), 8);

            if data_on_multiple_pins {
                if command_data_mode == DataMode::SingleTwoDataLines {
                    assert_eq!(unit0.value(), 1);
                    assert_eq!(unit1.value(), 7);
                } else {
                    assert_eq!(unit0.value(), 0);
                    assert_eq!(unit1.value(), 8);
                }
            }

            dma_tx_buf.set_length(0);
            unit0.clear();
            unit1.clear();
            (spi, dma_tx_buf) = transfer_write(spi, dma_tx_buf, write, command_data_mode);
            assert_eq!(unit0.value() + unit1.value(), 4);

            if data_on_multiple_pins {
                if command_data_mode == DataMode::SingleTwoDataLines {
                    assert_eq!(unit0.value(), 1);
                    assert_eq!(unit1.value(), 3);
                } else {
                    assert_eq!(unit0.value(), 0);
                    assert_eq!(unit1.value(), 4);
                }
            }
        }
    }

    #[cfg(pcnt_driver_supported)]
    async fn execute_write_async(
        unit0: Unit<'_>,
        unit1: Unit<'_>,
        mut spi: SpiDma<'_, esp_hal::Async>,
        write: u8,
        data_on_multiple_pins: bool,
    ) {
        const BUFFER_SIZE: usize = 4;

        let tx_buf = [write; BUFFER_SIZE];

        for command_data_mode in COMMAND_DATA_MODES {
            unit0.clear();
            unit1.clear();
            spi.half_duplex_write_async(
                DataMode::Quad,
                Command::_8Bit(write as u16, command_data_mode),
                Address::_24Bit(
                    write as u32 | (write as u32) << 8 | (write as u32) << 16,
                    DataMode::Quad,
                ),
                0,
                &tx_buf,
            )
            .await
            .unwrap();
            assert_eq!(unit0.value() + unit1.value(), 8);

            if data_on_multiple_pins {
                if command_data_mode == DataMode::SingleTwoDataLines {
                    assert_eq!(unit0.value(), 1);
                    assert_eq!(unit1.value(), 7);
                } else {
                    assert_eq!(unit0.value(), 0);
                    assert_eq!(unit1.value(), 8);
                }
            }

            unit0.clear();
            unit1.clear();
            spi.half_duplex_write_async(
                DataMode::Quad,
                Command::_8Bit(write as u16, command_data_mode),
                Address::_24Bit(
                    write as u32 | (write as u32) << 8 | (write as u32) << 16,
                    DataMode::Quad,
                ),
                0,
                &[],
            )
            .await
            .unwrap();
            assert_eq!(unit0.value() + unit1.value(), 4);

            if data_on_multiple_pins {
                if command_data_mode == DataMode::SingleTwoDataLines {
                    assert_eq!(unit0.value(), 1);
                    assert_eq!(unit1.value(), 3);
                } else {
                    assert_eq!(unit0.value(), 0);
                    assert_eq!(unit1.value(), 4);
                }
            }
        }
    }

    #[cfg(pcnt_driver_supported)]
    fn execute_write_with_cpu(
        unit0: Unit<'_>,
        unit1: Unit<'_>,
        mut spi: Spi<'_, Blocking>,
        write: u8,
        data_on_multiple_pins: bool,
    ) {
        const BUFFER_SIZE: usize = 145;

        let tx_buf = [write; BUFFER_SIZE];

        for command_data_mode in COMMAND_DATA_MODES {
            unit0.clear();
            unit1.clear();
            spi = transfer_write_cpu(spi, &tx_buf, write, command_data_mode);
            assert_eq!(unit0.value() + unit1.value(), (BUFFER_SIZE + 4) as _);

            if data_on_multiple_pins {
                if command_data_mode == DataMode::SingleTwoDataLines {
                    assert_eq!(unit0.value(), 1);
                    assert_eq!(unit1.value(), (BUFFER_SIZE + 3) as _);
                } else {
                    assert_eq!(unit0.value(), 0);
                    assert_eq!(unit1.value(), (BUFFER_SIZE + 4) as _);
                }
            }

            unit0.clear();
            unit1.clear();
            spi = transfer_write_cpu(spi, &[], write, command_data_mode);
            assert_eq!(unit0.value() + unit1.value(), 4);

            if data_on_multiple_pins {
                if command_data_mode == DataMode::SingleTwoDataLines {
                    assert_eq!(unit0.value(), 1);
                    assert_eq!(unit1.value(), 3);
                } else {
                    assert_eq!(unit0.value(), 0);
                    assert_eq!(unit1.value(), 4);
                }
            }
        }
    }

    #[cfg(pcnt_driver_supported)]
    async fn execute_write_with_cpu_async(
        unit0: Unit<'_>,
        unit1: Unit<'_>,
        mut spi: Spi<'_, Async>,
        write: u8,
        data_on_multiple_pins: bool,
    ) {
        const BUFFER_SIZE: usize = 145;

        let tx_buf = [write; BUFFER_SIZE];

        for command_data_mode in COMMAND_DATA_MODES {
            unit0.clear();
            unit1.clear();
            spi.half_duplex_write_async(
                DataMode::Quad,
                Command::_8Bit(write as u16, command_data_mode),
                Address::_24Bit(
                    write as u32 | (write as u32) << 8 | (write as u32) << 16,
                    DataMode::Quad,
                ),
                0,
                &tx_buf,
            )
            .await
            .unwrap();
            assert_eq!(unit0.value() + unit1.value(), (BUFFER_SIZE + 4) as _);

            if data_on_multiple_pins {
                if command_data_mode == DataMode::SingleTwoDataLines {
                    assert_eq!(unit0.value(), 1);
                    assert_eq!(unit1.value(), (BUFFER_SIZE + 3) as _);
                } else {
                    assert_eq!(unit0.value(), 0);
                    assert_eq!(unit1.value(), (BUFFER_SIZE + 4) as _);
                }
            }
        }
    }

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(esp_hal::Config::default());
        hil_test::init_logger!(peripherals);

        let (mut pin, mut pin_mirror) = hil_test::common_test_pins!(peripherals);
        let mut unconnected_pin = hil_test::unconnected_pin!(peripherals);

        let config = InputConfig::default().with_pull(Pull::Down);
        let _ = Input::new(pin.reborrow(), config);
        let _ = Input::new(pin_mirror.reborrow(), config);
        let _ = Input::new(unconnected_pin.reborrow(), config);

        let dma_channel = cfg_select! {
            spi_master_dma_engine = "SPI_DMA" => peripherals.DMA_SPI2,
            spi_master_dma_engine = "AHB_GDMA" => peripherals.DMA_CH0,
            spi_master_dma_engine = "AXI_GDMA" => peripherals.DMA_AXI_CH0,
        };

        let spi = Spi::new(peripherals.SPI2, half_duplex_config()).unwrap();

        Context {
            spi,
            #[cfg(pcnt_driver_supported)]
            pcnt_u0: peripherals.PCNT0_UNIT0,
            #[cfg(pcnt_driver_supported)]
            pcnt_u1: peripherals.PCNT0_UNIT1,
            dma_channel,
            gpios: [pin.into(), pin_mirror.into(), unconnected_pin.into()],
        }
    }

    #[test]
    fn test_spi_reads_correctly_from_gpio_pin_0(ctx: Context) {
        let [pin, pin_mirror, _] = ctx.gpios;
        let pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        let spi = ctx.spi.with_sio0(pin).with_dma(ctx.dma_channel);
        execute_read(spi, pin_mirror, 0b0001_0001);
    }

    #[test]
    fn test_spi_reads_correctly_from_gpio_pin_0_with_cpu(ctx: Context) {
        const BUFFER_SIZE: usize = 145;

        let [pin, pin_mirror, _] = ctx.gpios;
        let _pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        let mut spi = ctx.spi.with_sio0(pin);
        let mut buffer = [0; BUFFER_SIZE];

        spi.half_duplex_read(DataMode::Quad, Command::None, Address::None, 0, &mut buffer)
            .unwrap();

        assert_eq!(buffer, [0b0001_0001; BUFFER_SIZE]);
    }

    #[test]
    async fn test_spi_reads_correctly_from_gpio_pin_0_with_cpu_async(ctx: Context) {
        const BUFFER_SIZE: usize = 145;

        let [pin, pin_mirror, _] = ctx.gpios;
        let _pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        let mut spi = ctx.spi.with_sio0(pin).into_async();
        let mut buffer = [0; BUFFER_SIZE];

        spi.half_duplex_read_async(DataMode::Quad, Command::None, Address::None, 0, &mut buffer)
            .await
            .unwrap();

        assert_eq!(buffer, [0b0001_0001; BUFFER_SIZE]);
    }

    #[test]
    async fn test_spi_reads_correctly_from_gpio_pin_0_async(ctx: Context) {
        const BUFFER_SIZE: usize = 4;

        let [pin, pin_mirror, _] = ctx.gpios;
        let mut pin_mirror = Output::new(pin_mirror, Level::Low, OutputConfig::default());

        let dma_rx_buf = dma_rx_buffer!(BUFFER_SIZE).unwrap();
        let dma_tx_buf = dma_tx_buffer!(BUFFER_SIZE).unwrap();
        let mut spi = ctx
            .spi
            .with_sio0(pin)
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf)
            .into_async();

        let mut buffer = [0; BUFFER_SIZE];
        spi.half_duplex_read_async(DataMode::Quad, Command::None, Address::None, 0, &mut buffer)
            .await
            .unwrap();
        assert_eq!(buffer, [0; BUFFER_SIZE]);

        pin_mirror.set_high();
        spi.half_duplex_read_async(DataMode::Quad, Command::None, Address::None, 0, &mut buffer)
            .await
            .unwrap();
        assert_eq!(buffer, [0b0001_0001; BUFFER_SIZE]);
    }

    #[test]
    async fn test_spi_reads_correctly_from_gpio_pin_0_async_with_cpu_fallback(mut ctx: Context) {
        const BUFFER_SIZE: usize = 145;

        let [pin, pin_mirror, _] = ctx.gpios;
        let _pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        ctx.spi
            .apply_config(
                &Config::default().with_min_async_transfer_size(BUFFER_SIZE.saturating_add(1)),
            )
            .unwrap();
        let mut spi = ctx
            .spi
            .with_sio0(pin)
            .with_dma(ctx.dma_channel)
            .into_async();
        let mut buffer = [0; BUFFER_SIZE];

        spi.half_duplex_read_async(DataMode::Quad, Command::None, Address::None, 0, &mut buffer)
            .await
            .unwrap();

        assert_eq!(buffer, [0b0001_0001; BUFFER_SIZE]);
    }

    #[test]
    fn test_spi_reads_correctly_from_gpio_pin_1(ctx: Context) {
        let [pin, pin_mirror, _] = ctx.gpios;
        let pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        let spi = ctx.spi.with_sio1(pin).with_dma(ctx.dma_channel);
        execute_read(spi, pin_mirror, 0b0010_0010);
    }

    #[test]
    fn test_spi_reads_correctly_from_gpio_pin_2(ctx: Context) {
        let [pin, pin_mirror, _] = ctx.gpios;
        let pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        let spi = ctx.spi.with_sio2(pin).with_dma(ctx.dma_channel);
        execute_read(spi, pin_mirror, 0b0100_0100);
    }

    #[test]
    fn test_spi_reads_correctly_from_gpio_pin_3(ctx: Context) {
        let [pin, pin_mirror, _] = ctx.gpios;
        let pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        let spi = ctx.spi.with_sio3(pin).with_dma(ctx.dma_channel);
        execute_read(spi, pin_mirror, 0b1000_1000);
    }

    #[test]
    fn test_spi_writes_and_reads_correctly_pin_0(ctx: Context) {
        let [pin, pin_mirror, _] = ctx.gpios;
        let pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        let spi = ctx.spi.with_sio0(pin).with_dma(ctx.dma_channel);
        execute_write_read(spi, pin_mirror, 0b0001_0001);
    }

    #[test]
    fn test_spi_writes_and_reads_correctly_pin_1(ctx: Context) {
        let [pin, pin_mirror, _] = ctx.gpios;
        let pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        let spi = ctx.spi.with_sio1(pin).with_dma(ctx.dma_channel);
        execute_write_read(spi, pin_mirror, 0b0010_0010);
    }

    #[test]
    fn test_spi_writes_and_reads_correctly_pin_2(ctx: Context) {
        let [pin, pin_mirror, _] = ctx.gpios;
        let pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        let spi = ctx.spi.with_sio2(pin).with_dma(ctx.dma_channel);
        execute_write_read(spi, pin_mirror, 0b0100_0100);
    }

    #[test]
    fn test_spi_writes_and_reads_correctly_pin_3(ctx: Context) {
        let [pin, pin_mirror, _] = ctx.gpios;
        let pin_mirror = Output::new(pin_mirror, Level::High, OutputConfig::default());
        let spi = ctx.spi.with_sio3(pin).with_dma(ctx.dma_channel);
        execute_write_read(spi, pin_mirror, 0b1000_1000);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_spi_writes_correctly_to_pin_0(ctx: Context) {
        let [_, _, mosi] = ctx.gpios;
        let unit0 = Unit::new(ctx.pcnt_u0);
        let unit1 = Unit::new(ctx.pcnt_u1);

        let mut mosi = Flex::new(mosi);
        mosi.set_input_enable(true);
        mosi.set_output_enable(true);
        let mosi_loopback = mosi.peripheral_input();

        unit0.channel0.set_edge_signal(mosi_loopback);
        unit0
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let spi = ctx.spi.with_sio0(mosi).with_dma(ctx.dma_channel);
        execute_write(unit0, unit1, spi, 0b0000_0001, false);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    async fn test_spi_writes_correctly_to_pin_0_async(ctx: Context) {
        const BUFFER_SIZE: usize = 4;

        let [_, _, mosi] = ctx.gpios;
        let unit0 = Unit::new(ctx.pcnt_u0);
        let unit1 = Unit::new(ctx.pcnt_u1);

        let mut mosi = Flex::new(mosi);
        mosi.set_input_enable(true);
        mosi.set_output_enable(true);
        let mosi_loopback = mosi.peripheral_input();

        unit0.channel0.set_edge_signal(mosi_loopback);
        unit0
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let dma_rx_buf = dma_rx_buffer!(BUFFER_SIZE).unwrap();
        let dma_tx_buf = dma_tx_buffer!(BUFFER_SIZE).unwrap();
        let spi = ctx
            .spi
            .with_sio0(mosi)
            .with_dma(ctx.dma_channel)
            .with_buffers(dma_rx_buf, dma_tx_buf)
            .into_async();

        execute_write_async(unit0, unit1, spi, 0b0000_0001, false).await;
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_spi_writes_correctly_to_pin_1(ctx: Context) {
        let [gpio, _, mosi] = ctx.gpios;
        test_spi_writes_correctly_to_pin_x(
            ctx.spi,
            ctx.dma_channel,
            ctx.pcnt_u0,
            ctx.pcnt_u1,
            gpio,
            mosi,
            |spi, sio_n| spi.with_sio1(sio_n),
            0b0000_0010,
        );
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_spi_writes_correctly_to_pin_2(ctx: Context) {
        let [gpio, _, mosi] = ctx.gpios;
        test_spi_writes_correctly_to_pin_x(
            ctx.spi,
            ctx.dma_channel,
            ctx.pcnt_u0,
            ctx.pcnt_u1,
            gpio,
            mosi,
            |spi, sio_n| spi.with_sio2(sio_n),
            0b0000_0100,
        );
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_spi_writes_correctly_to_pin_3(ctx: Context) {
        let [gpio, _, mosi] = ctx.gpios;
        test_spi_writes_correctly_to_pin_x(
            ctx.spi,
            ctx.dma_channel,
            ctx.pcnt_u0,
            ctx.pcnt_u1,
            gpio,
            mosi,
            |spi, sio_n| spi.with_sio3(sio_n),
            0b0000_1000,
        );
    }

    #[cfg(pcnt_driver_supported)]
    fn test_spi_writes_correctly_to_pin_x(
        spi: Spi<'_, Blocking>,
        dma_channel: DmaChannel0<'_>,
        pcnt_u0: PCNT0_UNIT0<'_>,
        pcnt_u1: PCNT0_UNIT1<'_>,
        gpio: AnyPin<'_>,
        mosi: AnyPin<'_>,
        set_pin: impl for<'a> FnOnce(Spi<'a, Blocking>, Flex<'a>) -> Spi<'a, Blocking>,
        write: u8,
    ) {
        let unit0 = Unit::new(pcnt_u0);
        let unit1 = Unit::new(pcnt_u1);

        let mut mosi = Flex::new(mosi);
        mosi.set_input_enable(true);
        mosi.set_output_enable(true);
        let mosi_loopback = mosi.peripheral_input();

        let mut sio_n = Flex::new(gpio);
        sio_n.set_input_enable(true);
        sio_n.set_output_enable(true);
        let sio3_loopback = sio_n.peripheral_input();

        unit0.channel0.set_edge_signal(mosi_loopback);
        unit0
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        unit1.channel0.set_edge_signal(sio3_loopback);
        unit1
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let spi = set_pin(spi, sio_n).with_sio0(mosi).with_dma(dma_channel);
        execute_write(unit0, unit1, spi, write, true);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_spi_writes_correctly_to_pin_0_with_cpu(ctx: Context) {
        let [_, _, mosi] = ctx.gpios;
        let unit0 = Unit::new(ctx.pcnt_u0);
        let unit1 = Unit::new(ctx.pcnt_u1);

        let mut mosi = Flex::new(mosi);
        mosi.set_input_enable(true);
        mosi.set_output_enable(true);
        let mosi_loopback = mosi.peripheral_input();

        unit0.channel0.set_edge_signal(mosi_loopback);
        unit0
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let spi = ctx.spi.with_sio0(mosi);
        execute_write_with_cpu(unit0, unit1, spi, 0b0000_0001, false);
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    async fn test_spi_writes_correctly_to_pin_0_with_cpu_async(ctx: Context) {
        let [_, _, mosi] = ctx.gpios;
        let unit0 = Unit::new(ctx.pcnt_u0);
        let unit1 = Unit::new(ctx.pcnt_u1);

        let mut mosi = Flex::new(mosi);
        mosi.set_input_enable(true);
        mosi.set_output_enable(true);
        let mosi_loopback = mosi.peripheral_input();

        unit0.channel0.set_edge_signal(mosi_loopback);
        unit0
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let spi = ctx.spi.with_sio0(mosi).into_async();
        execute_write_with_cpu_async(unit0, unit1, spi, 0b0000_0001, false).await;
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_spi_writes_correctly_to_pin_1_with_cpu(ctx: Context) {
        let [gpio, _, mosi] = ctx.gpios;
        test_spi_writes_correctly_to_pin_x_with_cpu(
            ctx.spi,
            ctx.pcnt_u0,
            ctx.pcnt_u1,
            gpio,
            mosi,
            |spi, sio_n| spi.with_sio1(sio_n),
            0b0000_0010,
        );
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_spi_writes_correctly_to_pin_2_with_cpu(ctx: Context) {
        let [gpio, _, mosi] = ctx.gpios;
        test_spi_writes_correctly_to_pin_x_with_cpu(
            ctx.spi,
            ctx.pcnt_u0,
            ctx.pcnt_u1,
            gpio,
            mosi,
            |spi, sio_n| spi.with_sio2(sio_n),
            0b0000_0100,
        );
    }

    #[test]
    #[cfg(pcnt_driver_supported)]
    fn test_spi_writes_correctly_to_pin_3_with_cpu(ctx: Context) {
        let [gpio, _, mosi] = ctx.gpios;
        test_spi_writes_correctly_to_pin_x_with_cpu(
            ctx.spi,
            ctx.pcnt_u0,
            ctx.pcnt_u1,
            gpio,
            mosi,
            |spi, sio_n| spi.with_sio3(sio_n),
            0b0000_1000,
        );
    }

    #[cfg(pcnt_driver_supported)]
    fn test_spi_writes_correctly_to_pin_x_with_cpu(
        spi: Spi<'_, Blocking>,
        pcnt_u0: PCNT0_UNIT0<'_>,
        pcnt_u1: PCNT0_UNIT1<'_>,
        gpio: AnyPin<'_>,
        mosi: AnyPin<'_>,
        set_pin: impl for<'a> FnOnce(Spi<'a, Blocking>, Flex<'a>) -> Spi<'a, Blocking>,
        write: u8,
    ) {
        let unit0 = Unit::new(pcnt_u0);
        let unit1 = Unit::new(pcnt_u1);

        let mut mosi = Flex::new(mosi);
        mosi.set_input_enable(true);
        mosi.set_output_enable(true);
        let mosi_loopback = mosi.peripheral_input();

        let mut sio_n = Flex::new(gpio);
        sio_n.set_input_enable(true);
        sio_n.set_output_enable(true);
        let sio3_loopback = sio_n.peripheral_input();

        unit0.channel0.set_edge_signal(mosi_loopback);
        unit0
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        unit1.channel0.set_edge_signal(sio3_loopback);
        unit1
            .channel0
            .set_input_mode(EdgeMode::Hold, EdgeMode::Increment);

        let spi = set_pin(spi, sio_n).with_sio0(mosi);
        execute_write_with_cpu(unit0, unit1, spi, write, true);
    }
}

/// Tests that use only stable API. The `unstable` configuration runs the rest.
#[cfg(not(feature = "unstable"))]
#[embedded_test::tests(default_timeout = 3, executor = hil_test::Executor::new())]
mod stable {
    use hil_test::assert_eq;

    use super::*;

    struct Context {
        spi: Spi<'static, Blocking>,
        rx_buffer: &'static mut [u8],
        tx_buffer: &'static mut [u8],
    }

    #[init]
    fn init() -> Context {
        let peripherals = esp_hal::init(
            esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()),
        );
        hil_test::init_logger!(peripherals);

        let (mosi, miso) = hil_test::common_test_pins!(peripherals);
        let sclk = hil_test::unconnected_pin!(peripherals);

        static mut TX_BUFFER: [u8; 4096] = [0; 4096];
        static mut RX_BUFFER: [u8; 4096] = [0; 4096];

        let tx_buffer = unsafe { (&raw mut TX_BUFFER).as_mut().unwrap() };
        let rx_buffer = unsafe { (&raw mut RX_BUFFER).as_mut().unwrap() };

        // Need to set miso first so that mosi can overwrite the
        // output connection (because we are using the same pin to loop back)
        let spi = Spi::new(
            peripherals.SPI2,
            Config::default().with_frequency(Rate::from_mhz(10)),
        )
        .unwrap()
        .with_sck(sclk)
        .with_miso(miso)
        .with_mosi(mosi);

        Context {
            spi,
            rx_buffer,
            tx_buffer,
        }
    }
    #[test]
    fn max_output_frequency_is_attainable_by_default(mut ctx: Context) {
        let max_mhz = cfg_select! {
            any(esp32, esp32c2) => 40,
            any(esp32h2, esp32h4) => 48, // and H21
            any(
                esp32c3, esp32c5, esp32c6, esp32c61, esp32p4, esp32s2, esp32s3, esp32s31
            ) => 80,
        };
        ctx.spi
            .apply_config(&Config::default().with_frequency(Rate::from_mhz(max_mhz)))
            .unwrap();
    }

    #[test]
    fn test_symmetric_transfer(mut ctx: Context) {
        let write = [0xde, 0xad, 0xbe, 0xef];
        let mut read: [u8; 4] = [0x00u8; 4];

        SpiBus::transfer(&mut ctx.spi, &mut read[..], &write[..])
            .expect("Symmetric transfer failed");
        assert_eq!(write, read);
    }

    #[test]
    async fn test_async_symmetric_transfer(ctx: Context) {
        let write = [0xde, 0xad, 0xbe, 0xef];
        let mut read: [u8; 4] = [0x00u8; 4];

        let mut spi = ctx.spi.into_async();
        SpiBusAsync::transfer(&mut spi, &mut read[..], &write[..])
            .await
            .expect("Symmetric transfer failed");
        assert_eq!(write, read);
    }

    #[test]
    fn test_symmetric_transfer_huge_buffer(mut ctx: Context) {
        let write = &mut ctx.tx_buffer[0..4096];
        for byte in 0..write.len() {
            write[byte] = byte as u8;
        }
        let read = &mut ctx.rx_buffer[0..4096];

        SpiBus::transfer(&mut ctx.spi, &mut read[..], &write[..]).expect("Huge transfer failed");
        assert_eq!(write, read);
    }

    #[test]
    async fn test_async_symmetric_transfer_huge_buffer(ctx: Context) {
        let write = &mut ctx.tx_buffer[0..4096];
        for byte in 0..write.len() {
            write[byte] = byte as u8;
        }
        let read = &mut ctx.rx_buffer[0..4096];

        let mut spi = ctx.spi.into_async();
        SpiBusAsync::transfer(&mut spi, &mut read[..], &write[..])
            .await
            .expect("Huge transfer failed");
        for idx in 0..write.len() {
            assert_eq!(write[idx], read[idx], "Mismatch at index {}", idx);
        }
    }

    #[test]
    fn test_symmetric_transfer_huge_buffer_in_place(mut ctx: Context) {
        let write = &mut ctx.tx_buffer[0..4096];
        for byte in 0..write.len() {
            write[byte] = byte as u8;
        }

        ctx.spi
            .transfer_in_place(&mut write[..])
            .expect("Huge transfer failed");
        for byte in 0..write.len() {
            assert_eq!(write[byte], byte as u8);
        }
    }

    #[test]
    async fn test_async_symmetric_transfer_huge_buffer_in_place(ctx: Context) {
        let write = &mut ctx.tx_buffer[0..4096];
        for byte in 0..write.len() {
            write[byte] = byte as u8;
        }

        let mut spi = ctx.spi.into_async();
        SpiBusAsync::transfer_in_place(&mut spi, &mut write[..])
            .await
            .expect("Huge transfer failed");
        for byte in 0..write.len() {
            assert_eq!(write[byte], byte as u8);
        }
    }
}
