//! Chip inference from a connected device.
//!
//! When the chip is omitted, `run` uses [`with_espflash`] and `test` uses [`with_probe_rs`], so
//! that detection picks the port or probe the command is about to drive.
//!
//! Detection shells out to tools already on `PATH`, this crate does not link them. With several
//! devices attached, a terminal gets a prompt and everything else gets an error.

use std::{fmt, io::IsTerminal, process::Command, str::FromStr, time::Duration};

use anyhow::{Context as _, Result};
use inquire::Select;
use serde::Deserialize;

use crate::metadata::Chip;

const SHORT_TIMEOUT: Duration = Duration::from_secs(10);
const ESPFLASH_TIMEOUT: Duration = Duration::from_secs(20);

/// Infer the chip via `espflash`, used by `run` because it resets the board anyway.
pub fn with_espflash() -> Result<Option<Chip>> {
    pick_connected(detect_via_espflash())
}

/// Infer the chip via `probe-rs`, used by `test` because it runs through the probe anyway.
pub fn with_probe_rs() -> Result<Option<Chip>> {
    pick_connected(detect_via_probe_rs())
}

/// Infer the chip via `espflash` again, for a retry.
///
/// Looks at every port instead of the one in `ESPFLASH_PORT`, because a board comes back on a port
/// of its own, the same cable names it differently over UART than over USB-JTAG.
pub fn rescan_with_espflash() -> Result<Option<Chip>> {
    pick_connected(identify(espflash_ports()))
}

/// Returns the port in `ESPFLASH_PORT`, else asks espflash which UART bridge `chip` is on, and
/// puts that into `ESPFLASH_PORT` for the next call. `None` if no bridge has the chip, an error if
/// espflash does not run or `ESPFLASH_PORT` is a USB-Serial-JTAG port.
pub fn uart_port_of(chip: Chip) -> Result<Option<String>> {
    let ports = list_ports().context("The serial tests need espflash")?;
    if let Ok(port) = std::env::var("ESPFLASH_PORT")
        && !port.is_empty()
    {
        // `--port` of espflash follows symlinks, like the ones in `/dev/serial/by-id`.
        let resolved = std::fs::canonicalize(&port)
            .map_or_else(|_| port.clone(), |path| path.to_string_lossy().into_owned());
        let resolved = normalize_port(&resolved);
        if ports
            .iter()
            .any(|listed| listed.usb_serial_jtag && listed.name == resolved)
        {
            anyhow::bail!(
                "ESPFLASH_PORT is {port}, a USB-Serial-JTAG port. Serial tests read UART0, set \
                 ESPFLASH_PORT to the UART bridge of the {chip}."
            );
        }
        return Ok(Some(port));
    }

    let bridges = ports
        .into_iter()
        .filter(|port| !port.usb_serial_jtag)
        .map(|port| port.name)
        .collect();
    let devices = identify(bridges)
        .into_iter()
        .filter(|device| device.chip == chip)
        .collect::<Vec<_>>();
    let found = devices.len();
    match select(devices)? {
        Some(ConnectedDevice {
            via: Connection::Serial(port),
            ..
        }) => Ok(Some(port)),
        Some(_) => unreachable!("espflash only finds serial ports"),
        None if found > 1 => {
            anyhow::bail!("{found} UART bridges have a {chip}. Set ESPFLASH_PORT to one of them.")
        }
        None => Ok(None),
    }
}

fn pick_connected(devices: Vec<ConnectedDevice>) -> Result<Option<Chip>> {
    Ok(select(devices)?.map(|device| device.chip))
}

/// Picks one of `devices`, and tells the tools to use it.
fn select(devices: Vec<ConnectedDevice>) -> Result<Option<ConnectedDevice>> {
    let device = match devices.len() {
        0 => return Ok(None),
        1 => devices.into_iter().next().unwrap(),
        _ => match pick_device(devices)? {
            Some(device) => device,
            None => return Ok(None),
        },
    };
    export_connection(&device);
    log::info!("Using connected chip {device}");
    Ok(Some(device))
}

/// `Ok(None)` when there is nobody to ask. Cancelling the prompt is an answer of its own, and stops
/// the command rather than leaving it to guess.
fn pick_device(devices: Vec<ConnectedDevice>) -> Result<Option<ConnectedDevice>> {
    let summary = devices
        .iter()
        .map(|device| device.to_string())
        .collect::<Vec<_>>()
        .join(", ");
    if !std::io::stdin().is_terminal() {
        log::info!(
            "Multiple ESP devices connected ({summary}). Pass the chip name, or run from a terminal to pick one."
        );
        return Ok(None);
    }
    Ok(Some(
        Select::new("Select the connected chip:", devices).prompt()?,
    ))
}

/// Tells the tools which device to use, through the env vars they read for it. A retry can find the
/// board on a new port, so whatever is in there is replaced.
fn export_connection(device: &ConnectedDevice) {
    let (key, value) = match &device.via {
        Connection::Serial(port) => ("ESPFLASH_PORT", port),
        Connection::Probe { selector, .. } => ("PROBE_RS_PROBE", selector),
    };
    unsafe { std::env::set_var(key, value) };
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct ConnectedDevice {
    chip: Chip,
    via: Connection,
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum Connection {
    Serial(String),
    Probe { selector: String, name: String },
}

impl fmt::Display for ConnectedDevice {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.via {
            Connection::Serial(port) => write!(f, "{} on {port}", self.chip),
            Connection::Probe { name, selector } if selector.is_empty() => {
                write!(f, "{} via {name}", self.chip)
            }
            Connection::Probe { name, selector } => {
                write!(f, "{} via {name} ({selector})", self.chip)
            }
        }
    }
}

fn detect_via_probe_rs() -> Vec<ConnectedDevice> {
    if let Ok(selector) = std::env::var("PROBE_RS_PROBE")
        && !selector.is_empty()
    {
        return probe_rs_mi_info(Some(&selector), "probe")
            .into_iter()
            .collect();
    }

    let probes = probe_rs_list();
    if probes.is_empty() {
        return probe_rs_mi_info(None, "probe").into_iter().collect();
    }

    probes
        .into_iter()
        .filter_map(|probe| probe_rs_mi_info(Some(&probe.selector), &probe.name))
        .collect()
}

struct ProbeRef {
    name: String,
    selector: String,
}

fn probe_rs_list() -> Vec<ProbeRef> {
    let Some(output) = run_cli("probe-rs", &["list"], SHORT_TIMEOUT) else {
        return Vec::new();
    };
    if !output.status.success() {
        log::debug!(
            "probe-rs list failed: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        );
        return Vec::new();
    }
    parse_probe_list(&String::from_utf8_lossy(&output.stdout))
}

fn probe_rs_mi_info(probe: Option<&str>, name: &str) -> Option<ConnectedDevice> {
    let mut args = vec!["mi", "info", "--non-interactive"];
    if let Some(probe) = probe {
        args.extend_from_slice(&["--probe", probe]);
    }
    let output = run_cli("probe-rs", &args, SHORT_TIMEOUT)?;
    if !output.status.success() {
        log::debug!(
            "probe-rs mi info failed: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        );
        return None;
    }
    let chip = chip_from_mi_info(&String::from_utf8_lossy(&output.stdout))?;
    Some(ConnectedDevice {
        chip,
        via: Connection::Probe {
            selector: probe.unwrap_or_default().to_string(),
            name: name.to_string(),
        },
    })
}

fn detect_via_espflash() -> Vec<ConnectedDevice> {
    let ports = match std::env::var("ESPFLASH_PORT") {
        Ok(port) if !port.is_empty() => vec![port],
        _ => espflash_ports(),
    };
    identify(ports)
}

fn identify(ports: Vec<String>) -> Vec<ConnectedDevice> {
    if ports.len() > 1 {
        log::info!("Identifying {} connected serial devices…", ports.len());
    }
    ports
        .into_iter()
        .filter_map(|port| {
            let chip = espflash_board_info(&port)?;
            Some(ConnectedDevice {
                chip,
                via: Connection::Serial(port),
            })
        })
        .collect()
}

fn espflash_board_info(port: &str) -> Option<Chip> {
    let output = run_cli(
        "espflash",
        &[
            "board-info",
            "--non-interactive",
            "--skip-update-check",
            "-p",
            port,
        ],
        ESPFLASH_TIMEOUT,
    )?;
    if !output.status.success() {
        log::debug!(
            "espflash board-info {port} failed: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        );
        return None;
    }
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    chip_from_board_info(&stdout).or_else(|| chip_from_board_info(&stderr))
}

fn espflash_ports() -> Vec<String> {
    match list_ports() {
        Ok(ports) => ports.into_iter().map(|port| port.name).collect(),
        Err(error) => {
            log::debug!("{error:#}");
            Vec::new()
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
struct ListedPort {
    name: String,
    usb_serial_jtag: bool,
}

fn list_ports() -> Result<Vec<ListedPort>> {
    let mut command = Command::new("espflash");
    command.args(["list-ports", "--skip-update-check"]);
    let output = crate::run_command_with_output_timeout(command, "espflash", SHORT_TIMEOUT)?;
    if !output.status.success() {
        anyhow::bail!(
            "espflash list-ports failed: {}",
            String::from_utf8_lossy(&output.stderr).trim()
        );
    }
    Ok(parse_list_ports(&String::from_utf8_lossy(&output.stdout)))
}

/// Parses the lines of `espflash list-ports`, `<port> <PID>:<VID> <manufacturer> <product>`.
/// Skips the line without a port, `No known serial ports found.`
fn parse_list_ports(text: &str) -> Vec<ListedPort> {
    let mut ports = Vec::<ListedPort>::new();
    for line in text.lines() {
        let mut columns = line.split_whitespace();
        let (Some(name), Some(id)) = (columns.next(), columns.next().filter(|id| id.contains(':')))
        else {
            continue;
        };
        let name = normalize_port(name);
        if ports.iter().any(|port| port.name == name) {
            continue;
        }
        ports.push(ListedPort {
            name,
            usb_serial_jtag: id.eq_ignore_ascii_case("1001:303a"),
        });
    }
    ports
}

/// `/dev/cu.foo` and `/dev/tty.foo` are the same UART on macOS, prefer `cu`.
fn normalize_port(name: &str) -> String {
    match name.strip_prefix("/dev/tty.") {
        Some(rest) => format!("/dev/cu.{rest}"),
        None => name.to_string(),
    }
}

fn run_cli(program: &str, args: &[&str], timeout: Duration) -> Option<std::process::Output> {
    let mut command = Command::new(program);
    command.args(args);
    match crate::run_command_with_output_timeout(command, program, timeout) {
        Ok(output) => Some(output),
        Err(err) => {
            log::debug!("{err:#}");
            None
        }
    }
}

#[derive(Debug, Deserialize)]
struct MiInfo {
    chip: String,
}

fn chip_from_mi_info(stdout: &str) -> Option<Chip> {
    let info: MiInfo = serde_json::from_str(stdout.trim()).ok()?;
    chip_from_tool_name(&info.chip)
}

fn chip_from_board_info(text: &str) -> Option<Chip> {
    for line in text.lines() {
        let Some(rest) = line.trim().strip_prefix("Chip type:") else {
            continue;
        };
        let name = rest.trim().split_whitespace().next()?;
        return chip_from_tool_name(name);
    }
    None
}

fn chip_from_tool_name(name: &str) -> Option<Chip> {
    let mut normalized = name.trim().to_ascii_lowercase();
    if let Some(stripped) = normalized.strip_suffix("_lp") {
        normalized = stripped.to_string();
    }
    normalized.retain(|c| c != '-');
    Chip::from_str(&normalized).ok()
}

fn parse_probe_list(stdout: &str) -> Vec<ProbeRef> {
    stdout.lines().filter_map(parse_probe_list_line).collect()
}

fn parse_probe_list_line(line: &str) -> Option<ProbeRef> {
    let rest = line.trim().strip_prefix('[')?;
    let (_index, rest) = rest.split_once(']')?;
    let rest = rest.strip_prefix(':')?.trim();

    // `ESP JTAG -- 303a:1001:30:ED:A0:E4:19:20 (EspJtag)`
    if let Some((name, rest)) = rest.split_once(" -- ") {
        let selector = rest
            .rsplit_once(" (")
            .map(|(selector, _)| selector)
            .unwrap_or(rest)
            .trim()
            .to_string();
        if selector.is_empty() {
            return None;
        }
        return Some(ProbeRef {
            name: name.trim().to_string(),
            selector,
        });
    }

    // Older: `ESP JTAG (VID: 303a, PID: 1001, Serial: …, EspJtag)`
    let (name, paren) = rest.rsplit_once(" (")?;
    let paren = paren.strip_suffix(')')?;

    let mut vid = None;
    let mut pid = None;
    let mut serial = None;
    for part in paren.split(", ") {
        if let Some(value) = part.strip_prefix("VID: ") {
            vid = Some(value);
        } else if let Some(value) = part.strip_prefix("PID: ") {
            pid = Some(value);
        } else if let Some(value) = part.strip_prefix("Serial: ") {
            serial = Some(value);
        }
    }
    let vid = vid?;
    let pid = pid?;
    let selector = match serial {
        Some(serial) if !serial.is_empty() => format!("{vid}:{pid}:{serial}"),
        _ => format!("{vid}:{pid}"),
    };
    Some(ProbeRef {
        name: name.to_string(),
        selector,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tells_usb_serial_jtag_from_uart_bridges() {
        let text = "\
/dev/cu.usbmodem11301    1001:303A  Espressif     USB JTAG/serial debug unit
/dev/cu.usbserial-1110   EA60:10C4  Silicon Labs  CP2102N USB to UART Bridge Controller
/dev/tty.usbmodem11301   1001:303A  Espressif     USB JTAG/serial debug unit
/dev/tty.usbserial-1110  EA60:10C4  Silicon Labs  CP2102N USB to UART Bridge Controller
";
        assert_eq!(
            parse_list_ports(text),
            [
                ListedPort {
                    name: "/dev/cu.usbmodem11301".to_string(),
                    usb_serial_jtag: true,
                },
                ListedPort {
                    name: "/dev/cu.usbserial-1110".to_string(),
                    usb_serial_jtag: false,
                },
            ]
        );
        assert_eq!(parse_list_ports("No known serial ports found.\n"), []);
    }
}
