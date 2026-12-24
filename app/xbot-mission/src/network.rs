//! Thin NetworkManager adapter for the deployment page.
//!
//! The service never edits network profiles directly. `nmcli` is the same
//! interface the provisioning scripts use, so the UI and the boot script agree.

use std::collections::HashMap;
use std::net::IpAddr;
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
    /// Interface currently serving the access point, `uap0` or `wlan0`.
    pub ap_interface: Option<String>,
    /// Stations associated with the access point.
    pub clients: Vec<ApClient>,
    /// Saved station profiles the operator can switch to or delete.
    pub profiles: Vec<SavedProfile>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WifiInfo {
    /// `access-point` or `station`.
    pub mode: &'static str,
    pub ssid: Option<String>,
    /// Signal quality in percent; the access point role has no meaningful value.
    pub signal: Option<u8>,
    pub rssi_dbm: Option<i16>,
    pub channel: Option<u16>,
    pub frequency_mhz: Option<u32>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct InterfaceInfo {
    pub name: String,
    pub state: String,
    pub ipv4: String,
    pub mac: String,
    pub connection: String,
    /// Radio channel when the interface is Wi-Fi, `None` for Ethernet.
    pub channel: Option<u16>,
    pub frequency_mhz: Option<u32>,
    /// Station link quality; an access point has no uplink of its own.
    pub signal: Option<u8>,
    pub rssi_dbm: Option<i16>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WifiNetwork {
    pub ssid: String,
    pub signal: u8,
    pub security: String,
    pub channel: Option<u16>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ApClient {
    pub mac: String,
    /// DHCP hostname from the dnsmasq lease file, when the client offered one.
    pub hostname: Option<String>,
    /// IPv4 lease resolved from the neighbour table or DHCP leases; absent
    /// until the client has received an address through the AP.
    pub ip: Option<String>,
    pub rssi_dbm: i16,
    pub signal_percent: u8,
    pub connected_seconds: Option<u64>,
    pub rx_bitrate_mbps: Option<f64>,
    pub tx_bitrate_mbps: Option<f64>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SavedProfile {
    pub uuid: String,
    /// NetworkManager profile name, not necessarily the SSID.
    pub name: String,
    pub ssid: String,
    pub active: bool,
    pub autoconnect: bool,
    /// Unix seconds of the last successful activation, `None` if never used.
    pub last_used: Option<i64>,
}

#[derive(Clone, Copy, Default)]
struct IwInfo {
    channel: Option<u16>,
    frequency_mhz: Option<u32>,
}

struct ProfileRow {
    name: String,
    uuid: String,
    kind: String,
    autoconnect: bool,
    last_used: Option<i64>,
}

/// Signal sample for one radio path.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct LinkSignal {
    pub rssi_dbm: i16,
    pub signal_percent: u8,
}

impl LinkSignal {
    fn from_rssi(rssi_dbm: i16) -> Self {
        Self {
            rssi_dbm,
            signal_percent: signal_percent(rssi_dbm),
        }
    }
}

/// Signal of the radio path between the Pi and the controlling browser. In
/// access-point mode this is the requesting client's own RSSI; in station mode
/// it is the Pi uplink, because the client's link to the router is not visible
/// from this side. `uplink` always carries the Pi↔router station link when one
/// exists, so the page can show it beside a control path that uses the AP.
#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ClientLink {
    /// `client` for a direct AP association, `uplink` for the Pi's station link.
    pub scope: &'static str,
    pub rssi_dbm: i16,
    pub signal_percent: u8,
    pub uplink: Option<LinkSignal>,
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
    let ap_interface = ap_interface().await;
    let clients = match ap_interface.as_deref() {
        Some(name) => ap_clients(name).await,
        None => Vec::new(),
    };
    NetworkSnapshot {
        available: error.is_none(),
        error,
        wifi: wifi_status(active_connection.as_deref().unwrap_or_default()).await,
        interfaces,
        active_connection,
        ap_ssid: ap_ssid().await,
        ap_interface,
        clients,
        profiles: saved_profiles().await.unwrap_or_default(),
    }
}

/// Best-effort Wi-Fi signals for the browser that owns `ip`. Returns `None` when
/// the Pi is not on Wi-Fi or the driver does not expose per-station data; the
/// signal chips hide while WEB keeps its own round-trip measurement.
pub async fn client_link(ip: IpAddr) -> Option<ClientLink> {
    let uplink_rssi = link_signal().await;
    let uplink = uplink_rssi.map(LinkSignal::from_rssi);
    // A client associated with the access point is measured on the AP
    // interface, which is `uap0` whenever the radio can serve both roles.
    if let Some(interface) = ap_interface().await {
        if let Some(mac) = neighbor_mac(ip, &interface).await {
            if let Some(rssi_dbm) = station_signal(&mac, &interface).await {
                let signal = LinkSignal::from_rssi(rssi_dbm);
                return Some(ClientLink {
                    scope: "client",
                    rssi_dbm: signal.rssi_dbm,
                    signal_percent: signal.signal_percent,
                    uplink,
                });
            }
        }
    }
    // Otherwise this browser reached the Pi over the station uplink; its own
    // link to the router is not visible from this side.
    let signal = uplink?;
    Some(ClientLink {
        scope: "uplink",
        rssi_dbm: signal.rssi_dbm,
        signal_percent: signal.signal_percent,
        uplink: Some(signal),
    })
}

async fn neighbor_mac(ip: IpAddr, interface: &str) -> Option<String> {
    let address = ip.to_string();
    let listing =
        command_output("ip", &["-4", "neigh", "show", &address, "dev", interface]).await?;
    parse_neighbor_mac(&listing)
}

async fn station_signal(mac: &str, interface: &str) -> Option<i16> {
    let dump = command_output("iw", &["dev", interface, "station", "dump"]).await?;
    parse_station_signal(&dump, mac)
}

async fn link_signal() -> Option<i16> {
    let link = command_output("iw", &["dev", "wlan0", "link"]).await?;
    parse_link_signal(&link)
}

async fn command_output(program: &str, args: &[&str]) -> Option<String> {
    let output = Command::new(program)
        .args(args)
        .stdin(Stdio::null())
        .output()
        .await
        .ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).into_owned())
}

fn parse_neighbor_mac(text: &str) -> Option<String> {
    text.lines().find_map(|line| {
        let mut previous = None;
        for token in line.split_whitespace() {
            if previous == Some("lladdr") {
                return Some(token.to_ascii_lowercase());
            }
            previous = Some(token);
        }
        None
    })
}

fn parse_station_signal(text: &str, mac: &str) -> Option<i16> {
    let mut current = false;
    for line in text.lines() {
        let line = line.trim();
        if let Some(rest) = line.strip_prefix("Station ") {
            current = rest
                .split_whitespace()
                .next()
                .is_some_and(|station| station.eq_ignore_ascii_case(mac));
            continue;
        }
        if current {
            if let Some(value) = line.strip_prefix("signal:") {
                return parse_dbm(value);
            }
        }
    }
    None
}

fn parse_link_signal(text: &str) -> Option<i16> {
    text.lines()
        .find_map(|line| line.trim().strip_prefix("signal:").and_then(parse_dbm))
}

fn parse_dbm(text: &str) -> Option<i16> {
    text.split_whitespace().next()?.parse().ok()
}

fn signal_percent(rssi_dbm: i16) -> u8 {
    // -50 dBm and better is a full-scale link; -100 dBm is unusable. This is
    // the same two-point mapping NetworkManager reports as SIGNAL.
    let clamped = rssi_dbm.clamp(-100, -50);
    ((i32::from(clamped) + 100) * 2) as u8
}

pub async fn scan() -> Result<Vec<WifiNetwork>, String> {
    let output = run(&[
        "--terse",
        "--fields",
        "SSID,SIGNAL,SECURITY,CHAN",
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

/// Saved station profiles. The access point profile is rebuilt on every boot,
/// so it is not part of the operator-managed list.
async fn saved_profiles() -> Result<Vec<SavedProfile>, String> {
    let active = run(&["-t", "-f", "UUID,DEVICE", "connection", "show", "--active"])
        .await
        .map(|text| parse_active_profiles(&text))
        .unwrap_or_default();
    let listing = run(&[
        "-t",
        "-f",
        "NAME,UUID,TYPE,AUTOCONNECT,TIMESTAMP",
        "connection",
        "show",
    ])
    .await?;
    let mut profiles = Vec::new();
    for line in listing.lines() {
        let Some(row) = parse_profile_line(line) else {
            continue;
        };
        if row.kind != "802-11-wireless" {
            continue;
        }
        let (mode, ssid) = profile_wifi(&row.uuid).await;
        // The access-point profile is rebuilt by the boot script; older
        // profiles may omit the mode and default to infrastructure.
        if !(mode.is_empty() || mode == "infrastructure") {
            continue;
        }
        profiles.push(SavedProfile {
            uuid: row.uuid.clone(),
            name: row.name,
            ssid: if ssid.is_empty() {
                row.uuid.clone()
            } else {
                ssid
            },
            active: active.contains_key(&row.uuid),
            autoconnect: row.autoconnect,
            last_used: row.last_used,
        });
    }
    profiles.sort_by(|left, right| {
        right
            .active
            .cmp(&left.active)
            .then_with(|| {
                right
                    .last_used
                    .unwrap_or(0)
                    .cmp(&left.last_used.unwrap_or(0))
            })
            .then_with(|| left.ssid.cmp(&right.ssid))
    });
    Ok(profiles)
}

pub async fn activate_profile(uuid: &str) -> Result<String, String> {
    let profile = station_profile(uuid).await?;
    let output = Command::new("nmcli")
        .args([
            "-w",
            "20",
            "connection",
            "up",
            "uuid",
            uuid,
            "ifname",
            "wlan0",
        ])
        .stdin(Stdio::null())
        .output()
        .await
        .map_err(|error| format!("cannot run nmcli: {error}"))?;
    if output.status.success() {
        // The access point the manager built follows the station channel, and
        // this station just moved to another one.
        refresh_access_point().await;
        Ok(format!("connected to {}", profile.ssid))
    } else {
        let message = command_error(&output);
        Err(missing_secret(&profile.ssid, &message).unwrap_or(message))
    }
}

pub async fn delete_profile(uuid: &str) -> Result<String, String> {
    let profile = station_profile(uuid).await?;
    if profile.active {
        // Deleting the live profile would drop the station link with no
        // replacement; the operator has to switch first.
        return Err("cannot delete the active profile; switch to another network first".to_owned());
    }
    run(&["connection", "delete", "uuid", uuid]).await?;
    Ok(format!("deleted {}", profile.ssid))
}

async fn station_profile(uuid: &str) -> Result<SavedProfile, String> {
    if !is_uuid(uuid) {
        return Err("invalid profile id".to_owned());
    }
    saved_profiles()
        .await?
        .into_iter()
        .find(|profile| profile.uuid == uuid)
        .ok_or_else(|| "unknown saved Wi-Fi profile".to_owned())
}

fn is_uuid(text: &str) -> bool {
    text.len() == 36
        && text.char_indices().all(|(index, character)| {
            if matches!(index, 8 | 13 | 18 | 23) {
                character == '-'
            } else {
                character.is_ascii_hexdigit()
            }
        })
}

async fn profile_wifi(uuid: &str) -> (String, String) {
    let Ok(text) = run(&[
        "-t",
        "-g",
        "802-11-wireless.mode,802-11-wireless.ssid",
        "connection",
        "show",
        "uuid",
        uuid,
    ])
    .await
    else {
        return (String::new(), String::new());
    };
    parse_profile_wifi(&text)
}

fn parse_profile_wifi(text: &str) -> (String, String) {
    let mut lines = text.lines();
    let first = lines.next().unwrap_or_default();
    // Terse output puts every requested field on one colon-separated line; a
    // build without terse support would return one value per line instead.
    if let Some(second) = lines.next() {
        return (first.trim().to_owned(), unescape_terse(second.trim()));
    }
    let (mode, ssid) = first.split_once(':').unwrap_or((first, ""));
    (mode.trim().to_owned(), unescape_terse(ssid.trim()))
}

fn parse_active_profiles(text: &str) -> HashMap<String, String> {
    text.lines()
        .filter_map(|line| {
            let (uuid, device) = line.rsplit_once(':')?;
            let device = device.trim();
            (!device.is_empty()).then(|| (uuid.trim().to_owned(), device.to_owned()))
        })
        .collect()
}

fn parse_profile_line(line: &str) -> Option<ProfileRow> {
    // The profile name is the only field that may contain an escaped colon, so
    // split the four fixed fields off the right.
    let mut fields = line.rsplitn(5, ':');
    let timestamp = fields.next()?.trim();
    let autoconnect = fields.next()?.trim() == "yes";
    let kind = fields.next()?.trim().to_owned();
    let uuid = fields.next()?.trim().to_owned();
    let name = unescape_terse(fields.next()?.trim());
    if uuid.is_empty() {
        return None;
    }
    Some(ProfileRow {
        name,
        uuid,
        kind,
        autoconnect,
        last_used: timestamp.parse::<i64>().ok().filter(|value| *value > 0),
    })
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
        store_secret(ssid, password).await;
        refresh_access_point().await;
        Ok(format!("connected to {ssid}"))
    } else {
        Err(command_error(&output))
    }
}

/// UUID of the saved station profile for `ssid`; the active entry wins when the
/// SSID is saved more than once.
async fn station_uuid(ssid: &str) -> Option<String> {
    let mut profiles = saved_profiles().await.ok()?;
    profiles.retain(|profile| profile.ssid == ssid);
    profiles.sort_by_key(|profile| std::cmp::Reverse(profile.active));
    profiles.into_iter().next().map(|profile| profile.uuid)
}

/// Puts the passphrase into the root-only keyfile. NetworkManager leaves the
/// secret in an agent keyring when a profile carries `psk-flags` 1 or 2, and
/// every activation path in this deployment runs `nmcli` with stdin closed, so
/// such a profile can never come up again. Writing the secret with flags 0
/// makes the profile self-contained without asking the operator to retype it.
async fn store_secret(ssid: &str, password: &str) {
    if password.is_empty() {
        return;
    }
    let Some(uuid) = station_uuid(ssid).await else {
        log::warn!("no saved profile for {ssid} after connecting");
        return;
    };
    let key_mgmt = value(&[
        "-g",
        "802-11-wireless-security.key-mgmt",
        "connection",
        "show",
        &uuid,
    ])
    .await
    .unwrap_or_default();
    let Some(property) = secret_property(&key_mgmt) else {
        log::warn!("profile {uuid} uses {key_mgmt:?}; the secret is not stored");
        return;
    };
    let secret = format!("802-11-wireless-security.{property}");
    let flags = format!("{secret}-flags");
    if let Err(error) = run(&[
        "connection",
        "modify",
        &uuid,
        &secret,
        password,
        &flags,
        "0",
    ])
    .await
    {
        log::warn!("cannot store the {ssid} secret: {error}");
    }
}

/// Security property that holds the passphrase for `key_mgmt`. Enterprise
/// profiles need credentials the page does not collect, so they stay as they
/// are.
fn secret_property(key_mgmt: &str) -> Option<&'static str> {
    match key_mgmt.trim() {
        "wpa-psk" => Some("psk"),
        "sae" => Some("sae-password"),
        _ => None,
    }
}

/// Rewrites NetworkManager's keyring verdict into an instruction. The page is
/// the only place that collects a passphrase, so it has to know that the
/// profile cannot be repaired from here.
fn missing_secret(ssid: &str, message: &str) -> Option<String> {
    let message = message.to_lowercase();
    let missing =
        message.contains("secrets were required") || message.contains("not given in 'passwd-file'");
    missing
        .then(|| format!("'{ssid}' has no saved password: enter it under Join network to store it"))
}

/// Rebuilds the access point after the station moved to another channel.
///
/// The manager derives the AP channel from the live station link at start-up,
/// so switching profiles leaves `uap0` on the old channel and every client
/// drops. Restarting the unit runs the manager again and re-creates the AP on
/// the new channel; `--no-block` keeps the HTTP answer independent from the
/// start timeout of this oneshot unit.
async fn refresh_access_point() {
    match Command::new("systemctl")
        .args(["--no-block", "restart", "xbot-wifi"])
        .stdin(Stdio::null())
        .output()
        .await
    {
        Ok(output) if output.status.success() => {}
        Ok(output) => log::warn!("cannot refresh the access point: {}", output.status),
        Err(error) => log::warn!("cannot run systemctl: {error}"),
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
    let radio = iw_info(name).await;
    let rssi_dbm = station_link(name).await;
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
        channel: radio.channel,
        frequency_mhz: radio.frequency_mhz,
        signal: rssi_dbm.map(signal_percent),
        rssi_dbm,
    })
}

async fn iw_info(name: &str) -> IwInfo {
    command_output("iw", &["dev", name, "info"])
        .await
        .as_deref()
        .map(parse_iw_info)
        .unwrap_or_default()
}

fn parse_iw_info(text: &str) -> IwInfo {
    for line in text.lines() {
        let Some(rest) = line.trim().strip_prefix("channel ") else {
            continue;
        };
        let mut parts = rest.split_whitespace();
        let channel = parts.next().and_then(|value| value.parse().ok());
        let frequency_mhz = parts
            .next()
            .and_then(|value| value.trim_start_matches('(').parse().ok());
        return IwInfo {
            channel,
            frequency_mhz,
        };
    }
    IwInfo::default()
}

/// Station link quality of a Wi-Fi interface. An access point reports "Not
/// connected", so the access-point role gets no uplink value.
async fn station_link(name: &str) -> Option<i16> {
    let link = command_output("iw", &["dev", name, "link"]).await?;
    parse_link_signal(&link)
}

/// Interface currently serving the access point. The manager prefers the
/// virtual `uap0`; `wlan0` only carries the AP when the radio cannot split.
async fn ap_interface() -> Option<String> {
    if let Some(listing) = command_output("iw", &["dev"]).await {
        let interfaces = parse_ap_interfaces(&listing);
        let preferred = interfaces
            .iter()
            .find(|name| name.as_str() == "uap0")
            .cloned()
            .or_else(|| interfaces.into_iter().next());
        if preferred.is_some() {
            return preferred;
        }
    }
    // `iw dev` reports the real nl80211 type, which is "AP" even for an
    // interface created with the `type __ap` spelling.
    let info = command_output("iw", &["dev", "wlan0", "info"]).await?;
    info.lines()
        .any(|line| {
            let line = line.trim();
            line.eq_ignore_ascii_case("type ap") || line == "type __ap"
        })
        .then(|| "wlan0".to_owned())
}

fn parse_ap_interfaces(text: &str) -> Vec<String> {
    let mut interfaces = Vec::new();
    let mut current: Option<&str> = None;
    for line in text.lines() {
        let line = line.trim();
        if let Some(name) = line.strip_prefix("Interface ") {
            current = Some(name);
        } else if line.eq_ignore_ascii_case("type ap") || line == "type __ap" {
            if let Some(name) = current {
                interfaces.push(name.to_owned());
            }
        }
    }
    interfaces
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct DhcpLease {
    ip: String,
    hostname: Option<String>,
}

async fn ap_clients(interface: &str) -> Vec<ApClient> {
    let Some(dump) = command_output("iw", &["dev", interface, "station", "dump"]).await else {
        return Vec::new();
    };
    let neighbors = command_output("ip", &["-4", "neigh", "show", "dev", interface])
        .await
        .map(|text| parse_neighbor_ips(&text))
        .unwrap_or_default();
    let leases = dhcp_leases(interface).await;
    let mut clients = parse_station_dump(&dump);
    for client in &mut clients {
        let lease = leases.get(&client.mac);
        client.ip = neighbors.get(&client.mac).cloned().or_else(|| {
            lease
                .map(|lease| lease.ip.clone())
                .filter(|ip| !ip.is_empty())
        });
        client.hostname = lease.and_then(|lease| lease.hostname.clone());
    }
    clients.sort_by_key(|client| std::cmp::Reverse(client.rssi_dbm));
    clients
}

/// NetworkManager's shared-mode dnsmasq writes one lease line per client:
/// `<expiry> <mac> <ip> <hostname> <client-id>`. Older Debian images keep the
/// default lease file in `/var/lib/misc`; both layouts are merged because the
/// service may run on either. Unreadable or missing files are simply ignored.
async fn dhcp_leases(interface: &str) -> HashMap<String, DhcpLease> {
    let paths = [
        format!("/var/lib/NetworkManager/dnsmasq-{interface}.leases"),
        format!("/var/lib/NetworkManager/dnsmasq.{interface}.leases"),
        format!("/run/NetworkManager/dnsmasq-{interface}.leases"),
        format!("/var/lib/misc/dnsmasq.{interface}.leases"),
        "/var/lib/misc/dnsmasq.leases".to_owned(),
    ];
    let mut leases = HashMap::new();
    for path in paths {
        let Ok(text) = tokio::fs::read_to_string(path).await else {
            continue;
        };
        leases.extend(parse_dnsmasq_leases(&text));
    }
    leases
}

fn parse_dnsmasq_leases(text: &str) -> HashMap<String, DhcpLease> {
    let mut leases = HashMap::new();
    for line in text.lines() {
        let tokens: Vec<&str> = line.split_whitespace().collect();
        if tokens.len() < 4 {
            continue;
        }
        let mac = tokens[1].to_ascii_lowercase();
        let ip = tokens[2];
        if mac.is_empty() || ip.is_empty() {
            continue;
        }
        let hostname = (!matches!(tokens[3], "*" | "-") && !tokens[3].is_empty())
            .then(|| tokens[3].to_owned());
        leases.insert(
            mac,
            DhcpLease {
                ip: ip.to_owned(),
                hostname,
            },
        );
    }
    leases
}

fn parse_station_dump(text: &str) -> Vec<ApClient> {
    let mut clients: Vec<ApClient> = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        if let Some(rest) = line.strip_prefix("Station ") {
            if let Some(mac) = rest.split_whitespace().next() {
                clients.push(ApClient {
                    mac: mac.to_ascii_lowercase(),
                    hostname: None,
                    ip: None,
                    rssi_dbm: 0,
                    signal_percent: 0,
                    connected_seconds: None,
                    rx_bitrate_mbps: None,
                    tx_bitrate_mbps: None,
                });
            }
            continue;
        }
        let Some(client) = clients.last_mut() else {
            continue;
        };
        if let Some(value) = line.strip_prefix("signal:") {
            if let Some(rssi_dbm) = parse_dbm(value) {
                client.rssi_dbm = rssi_dbm;
                client.signal_percent = signal_percent(rssi_dbm);
            }
        } else if let Some(value) = line.strip_prefix("connected time:") {
            client.connected_seconds = value
                .split_whitespace()
                .next()
                .and_then(|value| value.parse().ok());
        } else if let Some(value) = line.strip_prefix("rx bitrate:") {
            client.rx_bitrate_mbps = parse_mbps(value);
        } else if let Some(value) = line.strip_prefix("tx bitrate:") {
            client.tx_bitrate_mbps = parse_mbps(value);
        }
    }
    clients
}

fn parse_neighbor_ips(text: &str) -> HashMap<String, String> {
    let mut addresses = HashMap::new();
    for line in text.lines() {
        let tokens: Vec<&str> = line.split_whitespace().collect();
        let Some(ip) = tokens.first() else {
            continue;
        };
        let Some(position) = tokens.iter().position(|token| *token == "lladdr") else {
            continue;
        };
        if let Some(mac) = tokens.get(position + 1) {
            addresses.insert(mac.to_ascii_lowercase(), (*ip).to_owned());
        }
    }
    addresses
}

fn parse_mbps(text: &str) -> Option<f64> {
    text.split_whitespace().next()?.parse().ok()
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
    let mut radio = iw_info(if access_point { "uap0" } else { "wlan0" }).await;
    if radio.channel.is_none() {
        radio = iw_info("wlan0").await;
    }
    let rssi_dbm = if access_point {
        None
    } else {
        station_link("wlan0").await
    };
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
            rssi_dbm.map(signal_percent).or(active_signal().await)
        },
        rssi_dbm,
        channel: radio.channel,
        frequency_mhz: radio.frequency_mhz,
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
    let mut fields = line.rsplitn(4, ':');
    let channel = parse_channel(fields.next()?.trim());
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
        channel,
    })
}

fn parse_channel(text: &str) -> Option<u16> {
    // nmcli prints a bare number, but some builds append the band.
    text.split_whitespace().next()?.parse().ok()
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
        let first = parse_scan_line("XBOT_1A2B:74:WPA2:6").unwrap();
        assert_eq!(first.ssid, "XBOT_1A2B");
        assert_eq!(first.signal, 74);
        assert_eq!(first.security, "WPA2");
        assert_eq!(first.channel, Some(6));

        let escaped = parse_scan_line("Lab\\:bench:55:WPA2:11").unwrap();
        assert_eq!(escaped.ssid, "Lab:bench");

        assert_eq!(parse_scan_line("Open:42::3").unwrap().channel, Some(3));
        assert_eq!(parse_scan_line("NoChan:42:WPA2:").unwrap().channel, None);
        assert!(parse_scan_line(":10:WPA2:1").is_none());
        assert!(parse_scan_line("bad").is_none());
    }

    #[test]
    fn iw_info_reports_channel_and_frequency() {
        let info = parse_iw_info(
            "Interface wlan0\n\taddr aa:bb:cc:dd:ee:ff\n\ttype managed\n\
             \tchannel 7 (2442 MHz), width: 20 MHz, center1: 2442 MHz\n",
        );
        assert_eq!(info.channel, Some(7));
        assert_eq!(info.frequency_mhz, Some(2442));
        assert_eq!(parse_iw_info("Interface eth0\n").channel, None);
    }

    #[test]
    fn only_ap_interfaces_are_listed() {
        let listing = "\
phy#0
\tInterface wlan0
\t\tifindex 3
\t\ttype managed
phy#1
\tInterface uap0
\t\tifindex 4
\t\ttype AP
";
        assert_eq!(parse_ap_interfaces(listing), vec!["uap0".to_owned()]);
    }

    #[test]
    fn station_dump_yields_one_client_per_station() {
        let dump = "\
Station aa:bb:cc:dd:ee:01 (on uap0)
\tsignal: -80 [-83, -81] dBm
\tconnected time: 120 seconds
\trx bitrate: 72.2 MBit/s
\ttx bitrate: 65.0 MBit/s
Station aa:bb:cc:dd:ee:ff (on uap0)
\tsignal: -47 [-52, -48] dBm
\tconnected time: 5 seconds
";
        let clients = parse_station_dump(dump);
        assert_eq!(clients.len(), 2);
        assert_eq!(clients[0].mac, "aa:bb:cc:dd:ee:01");
        assert_eq!(clients[0].rssi_dbm, -80);
        assert_eq!(clients[0].signal_percent, 40);
        assert_eq!(clients[0].connected_seconds, Some(120));
        assert_eq!(clients[0].rx_bitrate_mbps, Some(72.2));
        assert_eq!(clients[1].signal_percent, 100);
        assert_eq!(clients[1].tx_bitrate_mbps, None);
    }

    #[test]
    fn neighbour_table_maps_mac_to_ipv4() {
        let listing = "\
192.168.11.23 dev uap0 lladdr AA:BB:CC:DD:EE:FF REACHABLE
192.168.11.24 dev uap0 FAILED
";
        let addresses = parse_neighbor_ips(listing);
        assert_eq!(
            addresses.get("aa:bb:cc:dd:ee:ff").map(String::as_str),
            Some("192.168.11.23")
        );
        assert_eq!(addresses.len(), 1);
    }

    #[test]
    fn dnsmasq_leases_map_mac_to_hostname_and_address() {
        let leases = parse_dnsmasq_leases(
            "1720000000 AA:BB:CC:DD:EE:FF 192.168.11.23 iPhone 01:aa:bb:cc:dd:ee:ff\n\
             1720000000 11:22:33:44:55:66 192.168.11.24 * *\n\
             malformed\n",
        );
        assert_eq!(
            leases.get("aa:bb:cc:dd:ee:ff"),
            Some(&DhcpLease {
                ip: "192.168.11.23".to_owned(),
                hostname: Some("iPhone".to_owned()),
            })
        );
        assert_eq!(
            leases.get("11:22:33:44:55:66"),
            Some(&DhcpLease {
                ip: "192.168.11.24".to_owned(),
                hostname: None,
            })
        );
        assert_eq!(leases.len(), 2);
    }

    #[test]
    fn profile_lines_split_off_the_fixed_fields() {
        let row = parse_profile_line(
            "Lab\\:bench:0f2e3d4c-1111-2222-3333-444455556666:802-11-wireless:yes:1712345678",
        )
        .unwrap();
        assert_eq!(row.name, "Lab:bench");
        assert_eq!(row.uuid, "0f2e3d4c-1111-2222-3333-444455556666");
        assert_eq!(row.kind, "802-11-wireless");
        assert!(row.autoconnect);
        assert_eq!(row.last_used, Some(1_712_345_678));

        let unused =
            parse_profile_line("Home:0f2e3d4c-1111-2222-3333-444455556666:802-11-wireless:no:0")
                .unwrap();
        assert!(!unused.autoconnect);
        assert_eq!(unused.last_used, None);
    }

    #[test]
    fn only_canonical_uuids_are_accepted() {
        assert!(is_uuid("0f2e3d4c-1111-2222-3333-444455556666"));
        assert!(!is_uuid("0f2e3d4c111122223333444455556666"));
        assert!(!is_uuid("0f2e3d4c-1111-2222-3333-44445555666g"));
        assert!(!is_uuid("--delete-everything--"));
    }

    #[test]
    fn profile_wifi_reads_terse_and_plain_field_output() {
        assert_eq!(
            parse_profile_wifi("infrastructure:Lab\\:bench\n"),
            ("infrastructure".to_owned(), "Lab:bench".to_owned())
        );
        assert_eq!(
            parse_profile_wifi("infrastructure\nHome\n"),
            ("infrastructure".to_owned(), "Home".to_owned())
        );
        assert_eq!(
            parse_profile_wifi("ap:XBOT_1A2B\n"),
            ("ap".to_owned(), "XBOT_1A2B".to_owned())
        );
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

    #[test]
    fn neighbor_mac_is_read_from_the_ap_arp_entry() {
        let listing = "192.168.11.23 dev wlan0 lladdr AA:BB:CC:DD:EE:FF REACHABLE\n";
        assert_eq!(
            parse_neighbor_mac(listing).as_deref(),
            Some("aa:bb:cc:dd:ee:ff")
        );
        assert_eq!(parse_neighbor_mac("192.168.11.23 dev wlan0 FAILED\n"), None);
    }

    #[test]
    fn station_signal_is_matched_by_mac_and_survives_multiple_chains() {
        let dump = "\
Station aa:bb:cc:dd:ee:01 (on wlan0)
\tsignal: -80 [-83, -81] dBm
Station aa:bb:cc:dd:ee:ff (on wlan0)
\tsignal: -47 [-52, -48] dBm
\tbitrate: 54.0 MBit/s
";
        assert_eq!(parse_station_signal(dump, "aa:bb:cc:dd:ee:ff"), Some(-47));
        assert_eq!(parse_station_signal(dump, "AA:BB:CC:DD:EE:01"), Some(-80));
        assert_eq!(parse_station_signal(dump, "aa:bb:cc:dd:ee:02"), None);
    }

    #[test]
    fn link_signal_is_read_from_iw_link() {
        let link = "Connected to aa:bb:cc:dd:ee:ff (on wlan0)\n\tsignal: -61 dBm\n";
        assert_eq!(parse_link_signal(link), Some(-61));
        assert_eq!(parse_link_signal("Not connected.\n"), None);
    }

    #[test]
    fn rssi_maps_to_the_networkmanager_percent_scale() {
        assert_eq!(signal_percent(-47), 100);
        assert_eq!(signal_percent(-50), 100);
        assert_eq!(signal_percent(-75), 50);
        assert_eq!(signal_percent(-100), 0);
        assert_eq!(signal_percent(-110), 0);
    }

    #[test]
    fn missing_secrets_become_a_repair_instruction() {
        let nmcli = "Warning: password for '802-11-wireless-security.psk' not given in \
                     'passwd-file' and nmcli cannot ask without '--ask' option.\n\
                     Error: Connection activation failed: Secrets were required, but not \
                     provided";
        let message = missing_secret("Towersemi-guest", nmcli).unwrap();
        assert!(message.contains("Towersemi-guest"));
        assert!(message.contains("no saved password"));
        assert!(missing_secret("lab", "Error: unknown connection ''.").is_none());
    }

    #[test]
    fn secrets_are_written_for_the_matching_key_management() {
        assert_eq!(secret_property("wpa-psk"), Some("psk"));
        assert_eq!(secret_property(" sae "), Some("sae-password"));
        assert_eq!(secret_property("wpa-eap"), None);
        assert_eq!(secret_property(""), None);
    }
}
