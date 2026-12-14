use std::{
    io::{BufRead, BufReader},
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

use anyhow::{Result, anyhow, bail};

use crate::cargo::BuiltCommand;

/// Specification for the optional harness pre-step.
pub struct HarnessSpec<'a> {
    /// Path to the already-built harness firmware ELF.
    pub binary_path: &'a Path,
    /// Cargo target triple of the firmware.
    pub target: &'a str,
}

/// Run a radio HIL test.
///
/// This is the entry point for radio HIL test orchestration. It takes the
/// regular `cargo run` command for the DUT and, when a harness specification
/// is supplied, performs the pre-step of flashing the support firmware on a
/// secondary probe before handing back to the normal `cargo run` flow.
pub fn run_radio_test(
    dut_command: &BuiltCommand,
    harness: Option<HarnessSpec<'_>>,
    probes: Option<String>,
) -> Result<()> {
    let probes = detect_probes(probes)?;
    let (harness_probe, dut_probe) = match harness.as_ref() {
        Some(_) => {
            if probes.len() < 2 {
                bail!(
                    "Expected at least 2 probes for test + harness, found {}",
                    probes.len()
                );
            }
            (Some(probes[0].as_str()), probes[1].as_str())
        }
        None => {
            if probes.is_empty() {
                bail!("No probes detected");
            }
            (None, probes[0].as_str())
        }
    };

    let mut harness_guard = match (harness_probe, harness.as_ref()) {
        (Some(harness_probe), Some(spec)) => {
            if !spec.binary_path.exists() {
                bail!("Harness binary not found: {}", spec.binary_path.display());
            }
            Some(start_harness(spec.binary_path, harness_probe)?)
        }
        _ => None,
    };

    let mut dut_command = dut_command.clone();
    if let Some(spec) = harness.as_ref() {
        let runner_key = runner_env_key(spec.target);
        let runner_value = format!("probe-rs run --preverify --probe {}", dut_probe);
        log::debug!("Pinning DUT probe via {runner_key}={runner_value}");

        dut_command.env_vars.push((runner_key, runner_value));
    }

    let dut_result = dut_command.run(false);

    if let Some(guard) = harness_guard.as_mut() {
        guard.terminate();
    }

    dut_result.map(|_| ())
}

/// Run a radio HIL test directly from prebuilt ELFs.
///
/// Used by `elfs`, where there is no `cargo run` command to delegate to.
pub fn run_radio_test_elf(
    dut_binary_path: &Path,
    harness_binary_path: Option<&Path>,
    timeout_secs: u64,
    probes: Option<String>,
    test_filter: Option<&str>,
) -> Result<()> {
    if !dut_binary_path.exists() {
        bail!("DUT binary not found: {}", dut_binary_path.display());
    }

    if let Some(path) = harness_binary_path
        && !path.exists()
    {
        bail!("Harness binary not found: {}", path.display());
    }

    let probes = detect_probes(probes)?;
    let (harness_probe, dut_probe) = match harness_binary_path {
        Some(_) => {
            if probes.len() < 2 {
                bail!(
                    "Expected at least 2 probes for test + harness, found {}",
                    probes.len()
                );
            }
            (Some(probes[0].as_str()), probes[1].as_str())
        }
        None => {
            if probes.is_empty() {
                bail!("No probes detected");
            }
            (None, probes[0].as_str())
        }
    };

    let mut harness_guard = match (harness_probe, harness_binary_path) {
        (Some(harness_probe), Some(harness_binary_path)) => {
            Some(start_harness(harness_binary_path, harness_probe)?)
        }
        _ => None,
    };

    let mut dut_child = spawn_probe_run("DUT", dut_binary_path, dut_probe, test_filter)?;
    let timeout = Duration::from_secs(timeout_secs);
    let start = Instant::now();
    let dut_passed = loop {
        if let Some(guard) = harness_guard.as_mut()
            && let Some(status) = guard.child.try_wait()?
        {
            guard.terminate();
            terminate_child(&mut dut_child, "DUT");
            bail!("Harness firmware exited unexpectedly with status {status} before DUT finished");
        }

        if let Some(status) = dut_child.try_wait()? {
            break status.success();
        }

        if start.elapsed() > timeout {
            terminate_child(&mut dut_child, "DUT");
            if let Some(guard) = harness_guard.as_mut() {
                guard.terminate();
            }
            bail!("DUT timed out after {}s", timeout_secs);
        }

        thread::sleep(Duration::from_millis(100));
    };

    if let Some(guard) = harness_guard.as_mut() {
        guard.terminate();
    }

    if !dut_passed {
        bail!("DUT test failed");
    }

    Ok(())
}

/// Locate a built artifact in `target/<triple>/release/`.
pub fn resolve_release_binary(workspace: &Path, target: &str, artifact_name: &str) -> PathBuf {
    let release_dir = workspace.join("target").join(target).join("release");
    let exact = release_dir.join(artifact_name);
    if exact.exists() {
        return exact;
    }

    let base_name = artifact_name
        .split('_')
        .take_while(|part| *part != "has" && *part != "no")
        .collect::<Vec<_>>()
        .join("_");
    release_dir.join(base_name)
}

// Maximum time we wait for the harness firmware to flash and signal readiness
// via semihosting before giving up.
const HARNESS_BOOT_TIMEOUT: Duration = Duration::from_secs(90);
const HARNESS_READY_MARKER: &str = "[HARNESS-READY]";
const PROBE_LIST_TIMEOUT: Duration = Duration::from_secs(15);
#[cfg(unix)]
const STOP_TIMEOUT: Duration = Duration::from_secs(5);

/// Starts the harness, and starts it once more if that fails. No test has run at that point, and
/// the USB link of the probe now and then times out while flashing.
fn start_harness(binary_path: &Path, probe: &str) -> Result<HarnessGuard> {
    log::info!(
        "Starting support firmware on harness probe ({probe}): {}",
        binary_path.display()
    );
    let child = spawn_harness_and_wait_until_ready(binary_path, probe).or_else(|error| {
        log::warn!("{error:#}, retrying once");
        spawn_harness_and_wait_until_ready(binary_path, probe)
    })?;
    Ok(HarnessGuard { child })
}

/// Spawn `probe-rs run` for the harness, capture its stdout, and block
/// until the firmware prints a `[HARNESS-READY]` semihosting line (i.e.
/// flashing is complete and the support firmware is actually running).
fn spawn_harness_and_wait_until_ready(binary_path: &Path, probe: &str) -> Result<Child> {
    log::info!(
        "[HARNESS] probe-rs run --preverify --probe {probe} {} (waiting for {HARNESS_READY_MARKER}, timeout {}s)",
        binary_path.display(),
        HARNESS_BOOT_TIMEOUT.as_secs(),
    );

    let mut child = Command::new("probe-rs")
        .args(["run", "--preverify", "--probe", probe])
        .arg(binary_path)
        .stdout(Stdio::piped())
        .stderr(Stdio::inherit())
        .spawn()
        .map_err(|e| anyhow!("[HARNESS] failed to spawn probe-rs run: {e}"))?;

    let stdout = child
        .stdout
        .take()
        .ok_or_else(|| anyhow!("[HARNESS] could not capture probe-rs stdout"))?;

    let (ready_tx, ready_rx) = mpsc::channel::<()>();
    thread::spawn(move || {
        let mut reader = BufReader::new(stdout);
        let mut line = String::new();
        let mut signaled = false;
        loop {
            line.clear();
            match reader.read_line(&mut line) {
                Ok(0) => break,
                Ok(_) => {
                    print!("[HARNESS] {line}");
                    if !signaled && line.contains(HARNESS_READY_MARKER) {
                        let _ = ready_tx.send(());
                        signaled = true;
                    }
                }
                Err(_) => break,
            }
        }
    });

    match ready_rx.recv_timeout(HARNESS_BOOT_TIMEOUT) {
        Ok(()) => {
            log::info!("[HARNESS] firmware booted; starting DUT");
            Ok(child)
        }
        Err(mpsc::RecvTimeoutError::Timeout) => {
            let _ = child.kill();
            let _ = child.wait();
            bail!(
                "[HARNESS] firmware did not signal readiness within {}s",
                HARNESS_BOOT_TIMEOUT.as_secs()
            );
        }
        Err(mpsc::RecvTimeoutError::Disconnected) => {
            let _ = child.kill();
            let _ = child.wait();
            bail!("[HARNESS] probe-rs exited before firmware signaled readiness");
        }
    }
}

struct HarnessGuard {
    child: Child,
}

impl HarnessGuard {
    fn terminate(&mut self) {
        terminate_child(&mut self.child, "HARNESS");
    }
}

impl Drop for HarnessGuard {
    fn drop(&mut self) {
        self.terminate();
    }
}

fn runner_env_key(target: &str) -> String {
    format!(
        "CARGO_TARGET_{}_RUNNER",
        target.replace(['-', '.'], "_").to_uppercase()
    )
}

fn spawn_probe_run(
    name: &str,
    binary_path: &Path,
    probe: &str,
    test_filter: Option<&str>,
) -> Result<Child> {
    let filter_suffix = test_filter
        .map(|filter| format!(" {filter}"))
        .unwrap_or_default();
    log::info!(
        "[{name}] probe-rs run --preverify --probe {probe} {}{}",
        binary_path.display(),
        filter_suffix,
    );
    let mut command = Command::new("probe-rs");
    command
        .args(["run", "--preverify", "--probe", probe])
        .arg(binary_path);
    if let Some(test_filter) = test_filter {
        command.arg(test_filter);
    }

    command
        .spawn()
        .map_err(|e| anyhow!("[{name}] failed to spawn probe-rs run: {e}"))
}

/// Stops `child` with SIGTERM, on which probe-rs detaches from the chip and turns its debug module
/// off, and kills it if it does not exit.
fn terminate_child(child: &mut Child, name: &str) {
    if child.try_wait().ok().flatten().is_none() {
        #[cfg(unix)]
        {
            // SAFETY: `child` is not reaped yet, so no other process has its PID.
            unsafe { libc::kill(child.id() as libc::pid_t, libc::SIGTERM) };
            let start = Instant::now();
            while start.elapsed() < STOP_TIMEOUT && child.try_wait().ok().flatten().is_none() {
                thread::sleep(Duration::from_millis(50));
            }
        }
        let _ = child.kill();
    }
    let _ = child.wait();
    log::debug!("[{name}] process terminated");
}

fn detect_probes(probes: Option<String>) -> Result<Vec<String>> {
    if let Some(p) = probes {
        let parsed = p
            .split([',', ' ', '\n', '\t'])
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(ToString::to_string)
            .collect::<Vec<_>>();
        if parsed.is_empty() {
            bail!("Provided probe list is empty");
        }
        return Ok(parsed);
    }

    let mut command = Command::new("probe-rs");
    command.args(["list"]);
    let output =
        crate::run_command_with_output_timeout(command, "probe-rs list", PROBE_LIST_TIMEOUT)?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        bail!("Failed to run `probe-rs list`: {}", stderr.trim());
    }

    let list_output = String::from_utf8_lossy(&output.stdout);
    let mut discovered = Vec::<String>::new();

    for line in list_output.lines() {
        if let Some((_, suffix)) = line.split_once("--")
            && let Some(serial) = suffix.split_whitespace().next()
        {
            let serial = serial.trim().to_string();
            if !serial.is_empty() && !discovered.iter().any(|s| s == &serial) {
                discovered.push(serial);
            }
        }
    }

    if discovered.is_empty() {
        bail!("No probes were discovered from `probe-rs list` output");
    }

    Ok(discovered)
}
