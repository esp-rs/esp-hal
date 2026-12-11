//! Runs the tests that probe-rs can't, like sleep tests, which stop the JTAG link or reset the
//! chip. espflash flashes them over the UART bridge, resets the chip with EN even in deep sleep,
//! and reads their result on UART0.

use std::{
    path::{Path, PathBuf},
    process::{Command, Stdio},
    time::Duration,
};

use anyhow::{Context as _, Result, bail};

use crate::metadata::Chip;

/// `hil-test` prints the result after this prefix.
const RESULT_MARKER: &str = "HIL-TEST-RESULT:";
const PASS: &str = "HIL-TEST-RESULT: PASS";

/// The time to flash the test and get its result.
const TIMEOUT: Duration = Duration::from_secs(120);
const PARK_TIMEOUT: Duration = Duration::from_secs(30);

/// The app offset of the default espflash partition table, and the sector with the app header.
const APP_OFFSET: &str = "0x10000";
const APP_HEADER_LENGTH: &str = "0x1000";

/// Runs the serial test `name` on `chip` `repeat` times. Skips it if no UART bridge has the chip.
///
/// `elf` builds the test only once a bridge is found.
pub fn run_test(
    name: &str,
    chip: Chip,
    repeat: usize,
    elf: impl FnOnce() -> Result<PathBuf>,
) -> Result<()> {
    log::info!("Running serial test '{name}' for '{chip}'");
    let result = crate::detect::uart_port_of(chip).and_then(|port| {
        let Some(port) = port else {
            return Ok(false);
        };
        let elf = elf()?;
        let result = (0..repeat).try_for_each(|_| run(&elf, chip, &port));
        park(chip, &port);
        result.map(|()| true)
    });
    match result {
        Ok(true) => log::info!("Serial test '{name}' passed"),
        Ok(false) => log::warn!(
            "Serial test '{name}' skipped, no UART bridge has the {chip}. Connect its UART port, \
             or set ESPFLASH_PORT."
        ),
        Err(error) => {
            log::error!("Serial test '{name}' failed: {error:#}");
            return Err(error);
        }
    }
    Ok(())
}

/// Flashes and starts the test, prints its log, and returns its result.
fn run(elf: &Path, chip: Chip, port: &str) -> Result<()> {
    let mut command = Command::new("espflash");
    command
        .args([
            "flash",
            "--monitor",
            "--non-interactive",
            "--skip-update-check",
        ])
        .args([
            "--chip",
            chip.as_ref(),
            "--port",
            port,
            "--log-format",
            "defmt",
        ])
        // The monitor resets the chip over UART, a reset after flashing would boot the test twice.
        .args(["--after", "no-reset"])
        .arg(elf)
        .stdin(Stdio::null())
        .stdout(Stdio::piped());
    detach(&mut command);
    let mut espflash = command.spawn().context("Failed to run espflash")?;

    let line = crate::wait_for_line(&mut espflash, "", TIMEOUT, |line| {
        line.contains(RESULT_MARKER)
    });
    let _ = espflash.kill();
    let _ = espflash.wait();
    if !line.context("The test reported no result")?.contains(PASS) {
        bail!("The test reported a failure, see its log");
    }
    Ok(())
}

/// Erases the test and resets the chip to boot from flash, so that the next probe-rs test finds it
/// awake. A chip left in the ROM bootloader stays there through the resets of probe-rs.
fn park(chip: Chip, port: &str) {
    let mut command = Command::new("espflash");
    command
        .args(["erase-region", "--non-interactive", "--skip-update-check"])
        .args([
            "--chip",
            chip.as_ref(),
            "--port",
            port,
            APP_OFFSET,
            APP_HEADER_LENGTH,
        ]);
    match crate::run_command_with_output_timeout(command, "espflash", PARK_TIMEOUT) {
        Ok(output) if output.status.success() => log::info!("Erased the test from the chip"),
        Ok(output) => log::warn!(
            "Failed to erase the test from the chip: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        ),
        Err(error) => log::warn!("Failed to erase the test from the chip: {error:#}"),
    }
}

/// Starts espflash without a terminal. Its monitor sets raw mode even with `--non-interactive`, and
/// a killed espflash leaves the terminal raw.
#[cfg(unix)]
fn detach(command: &mut Command) {
    use std::os::unix::process::CommandExt as _;

    // SAFETY: the closure only makes async-signal-safe calls.
    unsafe {
        command.pre_exec(|| {
            if libc::setsid() == -1 {
                return Err(std::io::Error::last_os_error());
            }
            // Ctrl+C no longer reaches espflash, so it dies with xtask.
            #[cfg(target_os = "linux")]
            libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGKILL as libc::c_ulong);
            Ok(())
        });
    }
}

#[cfg(windows)]
fn detach(command: &mut Command) {
    use std::os::windows::process::CommandExt as _;

    const DETACHED_PROCESS: u32 = 0x0000_0008;
    command.creation_flags(DETACHED_PROCESS);
}
