//! Thin NetworkManager adapter for the deployment page.
//!
//! The service never edits network profiles directly. `nmcli` is the same
//! interface the provisioning scripts use, so the UI and the boot script agree.

use std::process::Stdio;

use serde::Serialize;
use tokio::process::Command;

const INTERFACES: [&str; 3] = ["eth0", "wlan0", "uap0"];

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct NetworkSnapshot {
    pub available: bool,
    pub error: Option<String>,
    pub interfaces: Vec<InterfaceInfo>,
    pub active_connection: Option<String>,
    pub ap_ssid: Option<String>,
    /// Wi-Fi role of `wlan0`: access point or a station attached to an SSID.
    pub wifi: Option<WifiInfo>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WifiInfo {
    /// `access-point` or `station`.
    pub mode: &'static str,
    pub ssid: Option<String>,
    /// Signal quality in percent; the access point role has no meaningful value.
    pub signal: Option<u8>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct InterfaceInfo {
    pub name: String,
    pub state: String,
    pub ipv4: String,
    pub mac: String,
    pub connection: String,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WifiNetwork {
    pub ssid: String,
    pub signal: u8,
    pub security: String,
}

pub async fn snapshot() -> NetworkSnapshot {
    let mut interfaces = Vec::new();
    let mut error = None;
    let mut active_connection = None;
    for name in INTERFACES {
        match interface(name).await {
            Ok(info) => {
                if name == "wlan0" && info.state != "unmanaged" {
                    active_connection = if info.connection.is_empty() {
                        None
                    } else {
                        Some(info.connection.clone())
                    };
                }
                if info.state != "unavailable" || !info.mac.is_empty() {
                    interfaces.push(info);
                }
            }
            Err(message) => error = Some(message),
        }
    }
    NetworkSnapshot {
        available: error.is_none(),
        error,
        wifi: wifi_status(active_connection.as_deref().unwrap_or_default()).await,
        interfaces,
        active_connection,
        ap_ssid: ap_ssid().await,
    }
}

pub async fn scan() -> Result<Vec<WifiNetwork>, String> {
    let output = run(&[
        "--terse",
        "--fields",
        "SSID,SIGNAL,SECURITY",
        "device",
        "wifi",
        "list",
    ])
    .await?;
    let mut networks: Vec<WifiNetwork> = output.lines().filter_map(parse_scan_line).collect();
    networks.sort_by_key(|network| std::cmp::Reverse(network.signal));
    networks.dedup_by(|left, right| left.ssid == right.ssid);
    Ok(networks)
}

pub async fn connect(ssid: &str, password: &str) -> Result<String, String> {
    if ssid.is_empty() || ssid.chars().count() > 32 || ssid.chars().any(char::is_control) {
        return Err("SSID must contain 1..=32 printable characters".to_owned());
    }
    if !password.is_empty() && !(8..=63).contains(&password.chars().count()) {
        return Err("Wi-Fi password must contain 8..=63 characters".to_owned());
    }
    let mut command = Command::new("nmcli");
    command.args(["device", "wifi", "connect", ssid]);
    if !password.is_empty() {
        command.args(["password", password]);
    }
    let output = command
        .stdin(Stdio::null())
        .output()
        .await
        .map_err(|error| format!("cannot run nmcli: {error}"))?;
    if output.status.success() {
        Ok(format!("connected to {ssid}"))
    } else {
        Err(command_error(&output))
    }
}

async fn interface(name: &str) -> Result<InterfaceInfo, String> {
    let state = value(&["-g", "GENERAL.STATE", "device", "show", name]).await;
    let ipv4 = value(&["-g", "IP4.ADDRESS", "device", "show", name]).await;
    let connection = value(&["-g", "GENERAL.CONNECTION", "device", "show", name]).await;
    let mac = tokio::fs::read_to_string(format!("/sys/class/net/{name}/address"))
        .await
        .map(|text| text.trim().to_owned())
        .unwrap_or_default();
    let state = state?;
    if state.is_empty() && mac.is_empty() {
        return Err(format!("interface {name} is not present"));
    }
    Ok(InterfaceInfo {
        name: name.to_owned(),
        state: if state.is_empty() {
            "unknown".to_owned()
        } else {
            state
        },
        ipv4: ipv4
            .unwrap_or_default()
            .lines()
            .next()
            .unwrap_or_default()
            .trim()
            .to_owned(),
        mac,
        connection: connection.unwrap_or_default(),
    })
}

async fn value(args: &[&str]) -> Result<String, String> {
    Ok(run(args)
        .await?
        .lines()
        .next()
        .unwrap_or_default()
        .trim()
        .to_owned())
}

async fn ap_ssid() -> Option<String> {
    let text = tokio::fs::read_to_string("/etc/xbot/network.conf")
        .await
        .ok()?;
    // Current installer writes `SSID`; keep `AP_SSID` for cards provisioned by
    // the earlier script so the AP name still resolves after an upgrade.
    parse_shell_value(&text, "SSID").or_else(|| parse_shell_value(&text, "AP_SSID"))
}

/// Reads the role of the active `wlan0` profile. Signal is only asked for a
/// station: an access point has no uplink to measure.
async fn wifi_status(connection: &str) -> Option<WifiInfo> {
    if connection.is_empty() {
        return None;
    }
    let mode = value(&[
        "-g",
        "802-11-wireless.mode",
        "connection",
        "show",
        connection,
    ])
    .await
    .unwrap_or_default();
    let ssid = value(&[
        "-g",
        "802-11-wireless.ssid",
        "connection",
        "show",
        connection,
    ])
    .await
    .unwrap_or_default();
    let access_point = mode == "ap";
    Some(WifiInfo {
        mode: if access_point {
            "access-point"
        } else {
            "station"
        },
        ssid: Some(if ssid.is_empty() {
            connection.to_owned()
        } else {
            ssid
        }),
        signal: if access_point {
            None
        } else {
            active_signal().await
        },
    })
}

async fn active_signal() -> Option<u8> {
    let listing = run(&[
        "-t",
        "-g",
        "IN-USE,SIGNAL",
        "device",
        "wifi",
        "list",
        "--rescan",
        "no",
    ])
    .await
    .ok()?;
    listing.lines().find_map(parse_active_signal)
}

fn parse_active_signal(line: &str) -> Option<u8> {
    let (in_use, signal) = line.rsplit_once(':')?;
    let in_use = in_use.trim();
    if in_use != "*" && in_use != "yes" {
        return None;
    }
    signal.trim().parse::<u8>().ok()
}

async fn run(args: &[&str]) -> Result<String, String> {
    let output = Command::new("nmcli")
        .args(args)
        .stdin(Stdio::null())
        .output()
        .await
        .map_err(|error| format!("cannot run nmcli: {error}"))?;
    if output.status.success() {
        Ok(String::from_utf8_lossy(&output.stdout).into_owned())
    } else {
        Err(command_error(&output))
    }
}

fn command_error(output: &std::process::Output) -> String {
    let stderr = String::from_utf8_lossy(&output.stderr);
    let trimmed = stderr.trim();
    if trimmed.is_empty() {
        format!("nmcli exited with {}", output.status)
    } else {
        trimmed.chars().take(500).collect()
    }
}

fn parse_scan_line(line: &str) -> Option<WifiNetwork> {
    let mut fields = line.rsplitn(3, ':');
    let security = unescape_terse(fields.next()?.trim());
    let signal = fields.next()?.trim().parse::<u8>().ok()?;
    let ssid = unescape_terse(fields.next().unwrap_or_default().trim());
    if ssid.is_empty() {
        return None;
    }
    Some(WifiNetwork {
        ssid,
        signal,
        security,
    })
}

fn unescape_terse(text: &str) -> String {
    let mut output = String::with_capacity(text.len());
    let mut characters = text.chars();
    while let Some(character) = characters.next() {
        if character == '\\' {
            if let Some(next) = characters.next() {
                output.push(next);
            }
        } else {
            output.push(character);
        }
    }
    output
}

fn parse_shell_value(text: &str, key: &str) -> Option<String> {
    text.lines().find_map(|line| {
        let line = line.trim();
        if line.starts_with('#') {
            return None;
        }
        let (name, value) = line.split_once('=')?;
        if name.trim() != key {
            return None;
        }
        Some(value.trim().trim_matches('"').trim_matches('\'').to_owned())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scan_lines_drop_empty_ssids_and_unescape_colons() {
        let first = parse_scan_line("XBOT_1A2B:74:WPA2").unwrap();
        assert_eq!(first.ssid, "XBOT_1A2B");
        assert_eq!(first.signal, 74);
        assert_eq!(first.security, "WPA2");

        let escaped = parse_scan_line("Lab\\:bench:55:WPA2").unwrap();
        assert_eq!(escaped.ssid, "Lab:bench");

        assert!(parse_scan_line(":10:WPA2").is_none());
        assert!(parse_scan_line("bad").is_none());
    }

    #[test]
    fn shell_values_ignore_comments_and_quotes() {
        let text = "# comment\nAP_SSID=\"XBOT_TEST\"\nAP_PASSWORD='secret'\n";
        assert_eq!(
            parse_shell_value(text, "AP_SSID").as_deref(),
            Some("XBOT_TEST")
        );
        assert_eq!(
            parse_shell_value(text, "AP_PASSWORD").as_deref(),
            Some("secret")
        );
        assert_eq!(parse_shell_value(text, "MISSING"), None);
    }

    #[test]
    fn only_the_active_wifi_row_yields_a_signal() {
        let listing = "*:78\n:42\n*:not-a-number\n";
        assert_eq!(listing.lines().find_map(parse_active_signal), Some(78));
        assert_eq!(parse_active_signal(":91"), None);
        assert_eq!(parse_active_signal("yes:55"), Some(55));
        assert_eq!(parse_active_signal("no:55"), None);
    }
}
