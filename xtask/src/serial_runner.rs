//! Runs the tests that report their result on the serial port.
//!
//! probe-rs cannot run a test that stops the JTAG link or resets the chip, for example a test that
//! sleeps. espflash flashes the test through the UART bridge of the board, resets the chip through
//! its EN pin even in deep sleep, and its monitor reads UART0 whatever the chip does.

use std::{
    fs,
    path::{Path, PathBuf},
    process::{Command, Stdio},
    time::Duration,
};

use anyhow::{Context as _, Result, bail};
use object::Object as _;

use crate::metadata::Chip;

/// The prefix of the line that reports the result. `hil-test` prints the same prefix.
const RESULT_MARKER: &str = "HIL-TEST-RESULT:";

/// The function of `hil-test` that reports the result. Only the serial tests have it.
const REPORT_SYMBOL: &str = "hil_test_report";

/// The time to flash the test and get its result.
const TIMEOUT: Duration = Duration::from_secs(120);
const PARK_TIMEOUT: Duration = Duration::from_secs(30);

/// Where the default partition table of espflash puts the app, and the flash sector that holds the
/// header of the app.
const APP_OFFSET: &str = "0x10000";
const APP_HEADER_LENGTH: &str = "0x1000";

/// Returns whether the ELF in `elf` is a serial test.
pub fn is_serial_test(elf: &Path) -> Result<bool> {
    let data = fs::read(elf).with_context(|| format!("Failed to read {}", elf.display()))?;
    let file = object::File::parse(&*data)
        .with_context(|| format!("Failed to parse {}", elf.display()))?;
    Ok(file.symbol_by_name(REPORT_SYMBOL).is_some())
}

/// Runs the serial test `name` on `chip` `repeat` times, and logs the result. Skips the test if no
/// UART bridge has the chip.
///
/// `elf` returns the ELF of the test, so a test that cannot run does not wait for a build.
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

/// Flashes the test, resets the chip into it, prints what the test writes, and returns its result.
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
    result_of(&line.context("The test reported no result")?)
}

/// Returns the result that `line` reports, with the reason of a failure.
fn result_of(line: &str) -> Result<()> {
    let result = line
        .split_once(RESULT_MARKER)
        .map_or(line, |(_, result)| result)
        .trim();
    if result != "PASS" {
        bail!("{}", result.trim_start_matches("FAIL:").trim());
    }
    Ok(())
}

/// Erases the test and resets the chip, so that the next probe-rs test finds it awake, whatever the
/// test left behind.
fn park(chip: Chip, port: &str) {
    // The resets of probe-rs do not read the boot mode pins again, so a chip left in the ROM
    // bootloader stays there. The reset after the erase boots from flash, where no test can start
    // a sleep again.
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

/// The monitor of espflash puts its terminal in raw mode even with `--non-interactive`, and a
/// killed espflash cannot restore the terminal. Without a terminal, espflash does not change one.
#[cfg(unix)]
fn detach(command: &mut Command) {
    use std::os::unix::process::CommandExt as _;

    // SAFETY: the closure only makes async-signal-safe calls.
    unsafe {
        command.pre_exec(|| {
            if libc::setsid() == -1 {
                return Err(std::io::Error::last_os_error());
            }
            // Outside the session of the terminal, Ctrl+C does not reach espflash.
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_result() {
        assert!(result_of("0.001 INFO HIL-TEST-RESULT: PASS").is_ok());
        assert_eq!(
            result_of("HIL-TEST-RESULT: FAIL: light sleep 3 was refused")
                .unwrap_err()
                .to_string(),
            "light sleep 3 was refused"
        );
    }
}
