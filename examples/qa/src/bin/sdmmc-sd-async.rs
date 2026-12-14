//! SDMMC async SD-card test (interrupt-driven) on a FAT volume via embedded-fatfs.
//!
//! Initializes an SD card through the `sdio` crate's `MmcBus` integration, mounts
//! the first FAT partition (or a superfloppy volume), then performs a
//! non-destructive create/update/read/delete cycle on a test-owned file that is
//! assumed not to exist. The cycle includes a multi-block payload so both the
//! single-block (CMD24/CMD17) and multi-block (CMD25/CMD18, with auto-stop)
//! transfer paths are written and read back. No raw blocks are overwritten.
//!
//! Build with `SDMMC_FORMAT=1` to erase the card first: the test writes an MBR
//! with one FAT32 partition and formats it. This destroys all data on the card.
//!
//! Pins:
//!
//! | Signal | ESP32-S3 (1-bit) | ESP32 (4-bit) | ESP32-S31 (4-bit) | ESP32-P4 (4-bit, slot 0)
//! | ------ | ---------------  | ------------- | ----------------- | ------------------------
//! | CLK    | GPIO39           | GPIO14        | GPIO24            | GPIO43
//! | CMD    | GPIO38           | GPIO15        | GPIO25            | GPIO44
//! | DAT0   | GPIO40           | GPIO2         | GPIO20            | GPIO39
//! | DAT1   | -                | GPIO4         | GPIO21            | GPIO40
//! | DAT2   | -                | GPIO12        | GPIO22            | GPIO41
//! | DAT3   | -                | GPIO13        | GPIO23            | GPIO42

//% CHIP_FILTER: sdmmc_driver_supported

#![no_std]
#![no_main]

use block_device_adapters::BufStream;
use embassy_executor::Spawner;
use embassy_time::Delay;
use embedded_fatfs::{FatType, FileSystem, FormatVolumeOptions, FsOptions, ReadWriteSeek};
use embedded_io_async::{Read, Seek, SeekFrom, Write};
use embedded_partitions::mbr::Scheme;
use esp_backtrace as _;
#[cfg(any(feature = "esp32s3", feature = "esp32p4"))]
use esp_hal::sdmmc::DelayPhase;
use esp_hal::{
    gpio::{Input, InputConfig, Pull},
    sdmmc::{Config, SdHostController, SlotConfig},
    timer::timg::TimerGroup,
};
use sdio::{Addressable, BlockDevice, sd::Card};

esp_bootloader_esp_idf::esp_app_desc!();

/// Target card clock. 40 MHz exercises the SD high-speed (SDR25) path.
const CARD_HZ: u32 = 40_000_000;

/// Input sampling phase for the high-speed path (esp32s3/p4 only). If 40 MHz
/// init fails with a timeout, try `_1`, `_2`, then `_3`.
#[cfg(any(feature = "esp32s3", feature = "esp32p4"))]
const INPUT_DELAY_PHASE: DelayPhase = DelayPhase::_0;

/// Erase and format the card before the test when set at compile time.
const FORMAT: bool = option_env!("SDMMC_FORMAT").is_some();

/// First block of the FAT32 partition that the format step creates.
const PART_START: u32 = 2048;

/// Test-owned file (8.3 name); assumed not to exist on the card.
const TEST_FILE: &str = "ESPQA.TXT";
const MSG_CREATE: &[u8] = b"esp-hal sdmmc async create\n";
const MSG_UPDATE: &[u8] = b"esp-hal sdmmc async update (longer payload)\n";

/// Length of the multi-block payload. Spans several 512-byte blocks so the
/// write and read take the multi-block path (CMD25 / CMD18), which appends an
/// auto-stop (CMD12) the single-block path does not.
const MULTIBLOCK_LEN: usize = 2048;

/// Deterministic, position-dependent byte for the multi-block payload. The
/// prime modulus keeps the pattern from lining up with 512-byte block
/// boundaries, so a dropped or mis-ordered block is caught on read-back.
const fn pattern_byte(i: usize) -> u8 {
    (i % 251) as u8
}

#[esp_hal::main]
async fn main(_spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    esp_log::init_uart!(peripherals);
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    let controller = SdHostController::new(peripherals.SDHOST, Config::default()).unwrap();
    let slot_config = SlotConfig::default();
    cfg_select! {
        feature = "esp32s3" => {
            let slot = controller.slot(
                peripherals.SDMMC_SLOT1,
                slot_config.with_input_delay_phase(INPUT_DELAY_PHASE),
            );
            let slot = slot
                .with_clk(peripherals.GPIO39)
                .with_cmd(peripherals.GPIO38)
                .with_data0(peripherals.GPIO40);
        }
        feature = "esp32s31" => {
            let slot = controller.slot(peripherals.SDMMC_SLOT0, slot_config);
            let slot = slot
                .with_clk(peripherals.GPIO24)
                .with_cmd(peripherals.GPIO25)
                .with_data0(peripherals.GPIO20)
                .with_data1(peripherals.GPIO21)
                .with_data2(peripherals.GPIO22)
                .with_data3(peripherals.GPIO23);
        }
        feature = "esp32" => {
            let slot = controller.slot(peripherals.SDMMC_SLOT1, slot_config);
            let slot = slot
                .with_clk(peripherals.GPIO14)
                .with_cmd(peripherals.GPIO15)
                .with_data0(peripherals.GPIO2)
                .with_data1(peripherals.GPIO4)
                .with_data2(peripherals.GPIO12)
                .with_data3(peripherals.GPIO13);
        }
        feature = "esp32p4" => {
            let slot = controller.slot(
                peripherals.SDMMC_SLOT0,
                slot_config.with_input_delay_phase(INPUT_DELAY_PHASE),
            );
            let slot = slot
                .with_clk(peripherals.GPIO43)
                .with_cmd(peripherals.GPIO44)
                .with_data0(peripherals.GPIO39)
                .with_data1(peripherals.GPIO40)
                .with_data2(peripherals.GPIO41)
                .with_data3(peripherals.GPIO42);
        }
    }

    let slot = slot.into_async();

    let mut card: BlockDevice<Card, _, _, 512> = BlockDevice::new_sd_card(slot, CARD_HZ, Delay)
        .await
        .unwrap();
    log::info!("card initialized: {:?}", card.card());

    if FORMAT {
        let blocks = card.card().block_count();
        log::info!("Formatting card ({blocks} blocks)");

        let mut mbr = [0u8; 512];
        let entry = &mut mbr[446..462];
        entry[1..4].copy_from_slice(&[0xFE, 0xFF, 0xFF]);
        entry[4] = 0x0C; // FAT32 (LBA)
        entry[5..8].copy_from_slice(&[0xFE, 0xFF, 0xFF]);
        entry[8..12].copy_from_slice(&PART_START.to_le_bytes());
        entry[12..16].copy_from_slice(&(blocks - PART_START).to_le_bytes());
        mbr[510] = 0x55;
        mbr[511] = 0xAA;

        let mut stream = BufStream::<_, 512>::new(&mut card);
        stream.write_all(&mbr).await.unwrap();
        stream.flush().await.unwrap();

        let Ok(Scheme::Mbr(mut mbr)) = Scheme::open(stream).await else {
            panic!("MBR not detected after write");
        };
        let mut part = RamWrites(mbr.open_partition(0).await.unwrap());
        embedded_fatfs::format_volume(
            &mut part,
            FormatVolumeOptions::new().fat_type(FatType::Fat32),
        )
        .await
        .unwrap();
        part.flush().await.unwrap();
        part.seek(SeekFrom::Start(0)).await.unwrap();
        let fs = FileSystem::new(&mut part, FsOptions::new()).await.unwrap();
        log::info!("Formatted: {:?}", fs.fat_type());
        fs.unmount().await.unwrap();
    }

    let mut button = Input::new(
        cfg_select! {
            feature = "esp32p4" => peripherals.GPIO35,
            feature = "esp32s31" => peripherals.GPIO61,
            _ => peripherals.GPIO0,
        },
        InputConfig::default().with_pull(Pull::Up),
    );
    log::info!("Press the BOOT button to run the SD card test.");

    loop {
        button.wait_for_falling_edge().await;

        let stream = BufStream::<_, 512>::new(&mut card);
        match Scheme::open(stream).await {
            Ok(Scheme::Mbr(mut mbr)) => {
                let fat_idx = mbr.iter_used().find(|(_, p)| p.is_fat()).map(|(i, _)| i);
                match fat_idx {
                    Some(idx) => match mbr.open_partition(idx).await {
                        Ok(slice) => fat_crud(slice).await,
                        Err(e) => log::info!("open_partition failed: {e:?}"),
                    },
                    None => log::info!("no FAT partition found"),
                }
            }
            Ok(Scheme::Superfloppy(io)) => fat_crud(io).await,
            Ok(Scheme::Unknown(_)) => log::info!("unrecognised volume layout"),
            Err(e) => log::info!("partition scan failed: {e:?}"),
        }

        log::info!("Press the BOOT button to re-run.");
        button.wait_for_high().await;
    }
}

/// Copies each write into RAM in pieces shorter than a block.
///
/// `format_volume` writes zeros from a constant in flash, and the SDMMC DMA
/// cannot read flash. `BufStream` sends whole-block writes directly to the card
/// and does not update its cached block, so the cached block can overwrite them.
struct RamWrites<IO>(IO);

impl<IO: embedded_io_async::ErrorType> embedded_io_async::ErrorType for RamWrites<IO> {
    type Error = IO::Error;
}

impl<IO: Read> Read for RamWrites<IO> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        self.0.read(buf).await
    }
}

impl<IO: Write> Write for RamWrites<IO> {
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        let mut ram = [0u8; 256];
        let len = buf.len().min(ram.len());
        ram[..len].copy_from_slice(&buf[..len]);
        self.0.write(&ram[..len]).await
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        self.0.flush().await
    }
}

impl<IO: Seek> Seek for RamWrites<IO> {
    async fn seek(&mut self, pos: SeekFrom) -> Result<u64, Self::Error> {
        self.0.seek(pos).await
    }
}

/// Runs the CRUD cycle and reports the outcome.
async fn fat_crud<IO: ReadWriteSeek>(io: IO) {
    match fat_crud_inner(io).await {
        Ok(true) => log::info!("async FAT CRUD: PASS"),
        Ok(false) => log::info!("async FAT CRUD: FAIL (content mismatch)"),
        Err(e) => log::info!("async FAT CRUD: FAIL: {e:?}"),
    }
}

/// Creates, reads, updates and deletes [`TEST_FILE`]; returns whether every
/// round-tripped payload (single- and multi-block) matched.
async fn fat_crud_inner<IO: ReadWriteSeek>(
    io: IO,
) -> Result<bool, embedded_fatfs::Error<IO::Error>> {
    let fs = FileSystem::new(io, FsOptions::new()).await?;
    let ok = {
        let root = fs.root_dir();

        log::info!("Single-block create");
        let mut f = root.create_file(TEST_FILE).await?;
        f.truncate().await?;
        f.write_all(MSG_CREATE).await?;
        f.flush().await?;
        drop(f);
        let created_ok = verify(root.open_file(TEST_FILE).await?, MSG_CREATE.len(), |i| {
            MSG_CREATE[i]
        })
        .await?;
        log::info!("Single-block create: OK");

        log::info!("Single-block update");
        let mut f = root.open_file(TEST_FILE).await?;
        f.truncate().await?;
        f.write_all(MSG_UPDATE).await?;
        f.flush().await?;
        drop(f);
        let updated_ok = verify(root.open_file(TEST_FILE).await?, MSG_UPDATE.len(), |i| {
            MSG_UPDATE[i]
        })
        .await?;
        log::info!("Single-block update: OK");

        log::info!("Multi-block update");
        let mut payload = [0u8; MULTIBLOCK_LEN];
        for (i, b) in payload.iter_mut().enumerate() {
            *b = pattern_byte(i);
        }
        let mut f = root.open_file(TEST_FILE).await?;
        f.truncate().await?;
        f.write_all(&payload).await?;
        f.flush().await?;
        drop(f);
        let multiblock_ok = verify(
            root.open_file(TEST_FILE).await?,
            MULTIBLOCK_LEN,
            pattern_byte,
        )
        .await?;
        log::info!("Multi-block update: OK");

        log::info!("Delete file");
        root.remove(TEST_FILE).await?;
        created_ok && updated_ok && multiblock_ok
    };
    fs.unmount().await?;
    Ok(ok)
}

/// Reads exactly `len` bytes from `r` in chunks and checks each against
/// `expected(offset)`. Returns `Ok(false)` on any mismatch or a short read
/// (premature EOF), so it doubles as the multi-block read-back check.
async fn verify<R: Read>(
    mut r: R,
    len: usize,
    expected: impl Fn(usize) -> u8,
) -> Result<bool, R::Error> {
    let mut buf = [0u8; 64];
    let mut off = 0;
    while off < len {
        let want = (len - off).min(buf.len());
        let mut got = 0;
        while got < want {
            match r.read(&mut buf[got..want]).await? {
                0 => return Ok(false),
                n => got += n,
            }
        }
        if buf[..want]
            .iter()
            .enumerate()
            .any(|(i, &b)| b != expected(off + i))
        {
            return Ok(false);
        }
        off += want;
    }
    Ok(true)
}
