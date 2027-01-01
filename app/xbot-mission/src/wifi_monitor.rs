//! Passive 802.11 capture from a monitor-mode interface.
//!
//! The robot's stock radio serves the uplink and access point, so a monitor VIF
//! usually comes from a dedicated adapter already configured in monitor mode.
//! Capture is receive-only: it never injects frames and never retunes the radio
//! when the monitor interface shares a physical device with `wlan0`/`uap0`.

#![cfg_attr(not(target_os = "linux"), allow(dead_code))]

#[cfg(target_os = "linux")]
use std::collections::HashMap;
use std::time::Duration;

use serde::Serialize;

use crate::config::WifiMonitorConfig;

const MIN_DWELL_MS: u64 = 1_500;
const MAX_SCAN_CHANNELS: usize = 12;
const LINKTYPE_IEEE80211: u32 = 801;
const LINKTYPE_IEEE80211_RADIOTAP: u32 = 803;
const CAPTURE_BUFFER_LEN: usize = 8192;

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MonitorScanResult {
    pub interface: String,
    pub duration_ms: u64,
    pub channels: Vec<u16>,
    pub frames: u64,
    pub clients: Vec<MonitorClient>,
    /// Age of the completed scan, filled in while diagnostics are serialized.
    pub age_ms: u64,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct MonitorClient {
    pub bssid: String,
    pub mac: String,
    pub channel: u16,
    pub locally_administered: bool,
    pub data_frames: u64,
    pub assoc_requests: u64,
    pub auth_frames: u64,
    /// Age of the last captured frame at scan completion.
    pub last_seen_ms: u64,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct IwInterface {
    pub name: String,
    pub phy: String,
    pub mode: String,
    pub address: Option<String>,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MonitorSelection {
    pub interface: String,
    pub same_phy: bool,
    pub own_macs: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChannelCandidate {
    pub frequency_mhz: u32,
    pub channel: u16,
    pub rssi_dbm: Option<i16>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameKind {
    Data,
    Assoc,
    Auth,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FrameObservation {
    pub kind: FrameKind,
    pub bssid: String,
    pub mac: String,
}

/// Parses `iw dev` into interfaces with their physical radio and mode.
pub fn parse_iw_dev(text: &str) -> Vec<IwInterface> {
    let mut interfaces = Vec::new();
    let mut current_phy = String::new();
    let mut current: Option<IwInterface> = None;
    for raw in text.lines() {
        let line = raw.trim();
        if let Some(rest) = line.strip_prefix("phy#") {
            if let Some(interface) = current.take() {
                interfaces.push(interface);
            }
            current_phy = format!("phy#{}", rest.trim());
        } else if let Some(rest) = line.strip_prefix("Interface ") {
            if let Some(interface) = current.take() {
                interfaces.push(interface);
            }
            current = Some(IwInterface {
                name: rest.trim().to_owned(),
                phy: current_phy.clone(),
                ..IwInterface::default()
            });
        } else if let Some(interface) = current.as_mut() {
            if let Some(value) = line.strip_prefix("addr ") {
                interface.address = Some(value.trim().to_ascii_lowercase());
            } else if let Some(value) = line.strip_prefix("type ") {
                interface.mode = value.trim().to_ascii_lowercase();
            }
        }
    }
    if let Some(interface) = current.take() {
        interfaces.push(interface);
    }
    interfaces
}

/// Selects the monitor interface and notes whether it shares a radio with the
/// robot's own interfaces. A shared radio cannot hop channels without breaking
/// the uplink or access point.
pub fn resolve_monitor_interface(
    config: &WifiMonitorConfig,
    listing: Option<&str>,
) -> Result<MonitorSelection, String> {
    let Some(listing) = listing else {
        return Err("iw dev is unavailable or no wireless interfaces were reported".to_owned());
    };
    let interfaces = parse_iw_dev(listing);
    if interfaces.is_empty() {
        return Err("iw dev reported no wireless interfaces".to_owned());
    }
    let configured = config.interface.trim();
    let selected = if configured.is_empty() {
        interfaces
            .iter()
            .find(|interface| interface.mode == "monitor")
            .ok_or_else(|| {
                "no monitor-mode interface found; attach a dedicated Wi-Fi adapter and put it \
                 in monitor mode, or set [wifi_monitor] interface"
                    .to_owned()
            })?
    } else {
        let selected = interfaces
            .iter()
            .find(|interface| interface.name == configured)
            .ok_or_else(|| format!("configured monitor interface '{configured}' is not present"))?;
        if selected.mode != "monitor" {
            return Err(format!(
                "configured interface '{configured}' is in {} mode, not monitor mode",
                if selected.mode.is_empty() {
                    "unknown"
                } else {
                    selected.mode.as_str()
                }
            ));
        }
        selected
    };
    let own_phys: Vec<&str> = interfaces
        .iter()
        .filter(|interface| interface.name == "wlan0" || interface.name == "uap0")
        .map(|interface| interface.phy.as_str())
        .filter(|phy| !phy.is_empty())
        .collect();
    let same_phy = !selected.phy.is_empty() && own_phys.contains(&selected.phy.as_str());
    let mut own_macs: Vec<String> = interfaces
        .iter()
        .filter_map(|interface| interface.address.clone())
        .collect();
    own_macs.sort();
    own_macs.dedup();
    Ok(MonitorSelection {
        interface: selected.name.clone(),
        same_phy,
        own_macs,
    })
}

/// Ranks channels from the active radio and scan cache. When the monitor VIF
/// shares the robot radio only the active channel is used.
pub fn plan_channels(
    duration: Duration,
    active: &[ChannelCandidate],
    nearby: &[ChannelCandidate],
    same_phy: bool,
) -> Vec<ChannelCandidate> {
    struct Ranked {
        candidate: ChannelCandidate,
        active_rank: Option<usize>,
        count: u32,
        best_rssi: Option<i16>,
    }

    let mut ranked: Vec<Ranked> = Vec::new();
    let mut active_rank = 0usize;
    for candidate in active {
        if candidate.frequency_mhz == 0 || candidate.channel == 0 {
            continue;
        }
        if let Some(existing) = ranked
            .iter_mut()
            .find(|entry| entry.candidate.frequency_mhz == candidate.frequency_mhz)
        {
            if existing.active_rank.is_none() {
                existing.active_rank = Some(active_rank);
                active_rank += 1;
            }
            continue;
        }
        ranked.push(Ranked {
            candidate: candidate.clone(),
            active_rank: Some(active_rank),
            count: 0,
            best_rssi: None,
        });
        active_rank += 1;
    }
    if same_phy {
        return ranked
            .into_iter()
            .next()
            .map(|entry| entry.candidate)
            .into_iter()
            .collect();
    }
    for candidate in nearby {
        if candidate.frequency_mhz == 0 || candidate.channel == 0 {
            continue;
        }
        if let Some(existing) = ranked
            .iter_mut()
            .find(|entry| entry.candidate.frequency_mhz == candidate.frequency_mhz)
        {
            existing.count += 1;
            existing.best_rssi = strongest(existing.best_rssi, candidate.rssi_dbm);
        } else {
            ranked.push(Ranked {
                candidate: candidate.clone(),
                active_rank: None,
                count: 1,
                best_rssi: candidate.rssi_dbm,
            });
        }
    }
    ranked.sort_by(|left, right| {
        left.active_rank
            .is_none()
            .cmp(&right.active_rank.is_none())
            .then_with(|| left.active_rank.cmp(&right.active_rank))
            .then_with(|| right.count.cmp(&left.count))
            .then_with(|| {
                right
                    .best_rssi
                    .unwrap_or(i16::MIN)
                    .cmp(&left.best_rssi.unwrap_or(i16::MIN))
            })
            .then_with(|| left.candidate.channel.cmp(&right.candidate.channel))
    });
    let duration_ms = duration.as_millis().max(1000) as u64;
    let max_channels = ((duration_ms / MIN_DWELL_MS).max(1) as usize).min(MAX_SCAN_CHANNELS);
    ranked.truncate(max_channels);
    ranked.into_iter().map(|entry| entry.candidate).collect()
}

fn strongest(left: Option<i16>, right: Option<i16>) -> Option<i16> {
    match (left, right) {
        (Some(left), Some(right)) => Some(left.max(right)),
        (Some(value), None) | (None, Some(value)) => Some(value),
        (None, None) => None,
    }
}

/// Removes the radiotap header from a monitor-mode packet.
pub fn strip_radiotap(packet: &[u8]) -> Option<&[u8]> {
    if packet.len() < 8 || packet[0] != 0 {
        return None;
    }
    let length = u16::from_le_bytes([packet[2], packet[3]]) as usize;
    if length < 8 || length > packet.len() {
        return None;
    }
    Some(&packet[length..])
}

/// Extracts an address pair from an 802.11 data or association/auth frame.
/// Only unicast, non-zero addresses are returned; IBSS/WDS frames carry no
/// unambiguous access-point/client pair and are ignored.
pub fn parse_80211_frame(frame: &[u8]) -> Option<FrameObservation> {
    if frame.len() < 24 {
        return None;
    }
    let control = u16::from_le_bytes([frame[0], frame[1]]);
    if control & 0x0003 != 0 {
        return None;
    }
    let frame_type = (control >> 2) & 0x3;
    let subtype = (control >> 4) & 0xf;
    let flags = (control >> 8) as u8;
    let addr1 = &frame[4..10];
    let addr2 = &frame[10..16];
    let addr3 = &frame[16..22];
    match frame_type {
        2 => {
            let to_ds = flags & 0x01 != 0;
            let from_ds = flags & 0x02 != 0;
            let (bssid_bytes, client_bytes) = match (to_ds, from_ds) {
                (true, false) => (addr1, addr2),
                (false, true) => (addr2, addr1),
                _ => return None,
            };
            let bssid = format_unicast_mac(bssid_bytes)?;
            let mac = format_unicast_mac(client_bytes)?;
            (bssid != mac).then_some(FrameObservation {
                kind: FrameKind::Data,
                bssid,
                mac,
            })
        }
        0 => match subtype {
            0 | 2 => {
                if addr1 != addr3 {
                    return None;
                }
                let bssid = format_unicast_mac(addr3)?;
                let mac = format_unicast_mac(addr2)?;
                (bssid != mac).then_some(FrameObservation {
                    kind: FrameKind::Assoc,
                    bssid,
                    mac,
                })
            }
            11 => {
                if addr1 != addr3 {
                    return None;
                }
                let bssid = format_unicast_mac(addr3)?;
                let mac = format_unicast_mac(addr2)?;
                (bssid != mac).then_some(FrameObservation {
                    kind: FrameKind::Auth,
                    bssid,
                    mac,
                })
            }
            _ => None,
        },
        _ => None,
    }
}

fn format_unicast_mac(bytes: &[u8]) -> Option<String> {
    if bytes.len() != 6 || bytes.iter().all(|byte| *byte == 0) || bytes[0] & 0x01 != 0 {
        return None;
    }
    Some(
        bytes
            .iter()
            .map(|byte| format!("{byte:02x}"))
            .collect::<Vec<_>>()
            .join(":"),
    )
}

fn is_locally_administered(mac: &str) -> bool {
    mac.split(':')
        .next()
        .and_then(|octet| u8::from_str_radix(octet, 16).ok())
        .is_some_and(|octet| octet & 0x02 != 0)
}

fn decode_link_frame(packet: &[u8], link_type: u32) -> Option<&[u8]> {
    match link_type {
        LINKTYPE_IEEE80211_RADIOTAP => strip_radiotap(packet),
        LINKTYPE_IEEE80211 => Some(packet),
        _ => None,
    }
}

fn iw_channel_frequency(text: &str) -> Option<u32> {
    for line in text.lines() {
        let line = line.trim();
        if let Some(rest) = line.strip_prefix("channel ") {
            let (_, after) = rest.split_once('(')?;
            return after
                .split_whitespace()
                .next()
                .and_then(|value| value.parse().ok());
        }
    }
    None
}

struct ClientAccumulator {
    channel: u16,
    data_frames: u64,
    assoc_requests: u64,
    auth_frames: u64,
    last_seen: std::time::Instant,
}

/// Runs a passive monitor capture. On non-Linux hosts the capture socket is
/// unavailable and the caller receives an explicit error.
pub async fn capture(
    selection: MonitorSelection,
    duration: Duration,
    active: &[ChannelCandidate],
    nearby: &[ChannelCandidate],
) -> Result<MonitorScanResult, String> {
    #[cfg(target_os = "linux")]
    {
        let active = active.to_vec();
        let nearby = nearby.to_vec();
        tokio::task::spawn_blocking(move || {
            capture_blocking(&selection, duration, &active, &nearby)
        })
        .await
        .map_err(|error| format!("monitor capture task failed: {error}"))?
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (selection, duration, active, nearby);
        Err("monitor-mode capture requires Linux AF_PACKET support".to_owned())
    }
}

#[cfg(target_os = "linux")]
fn capture_blocking(
    selection: &MonitorSelection,
    duration: Duration,
    active: &[ChannelCandidate],
    nearby: &[ChannelCandidate],
) -> Result<MonitorScanResult, String> {
    let interface = selection.interface.as_str();
    let plans = plan_channels(duration, active, nearby, selection.same_phy);
    if plans.is_empty() {
        return Err(
            "no channel available for monitor capture; run an active scan or configure the \
             monitor interface channel"
                .to_owned(),
        );
    }
    let link_type = read_link_type(interface)?;
    if !matches!(link_type, LINKTYPE_IEEE80211 | LINKTYPE_IEEE80211_RADIOTAP) {
        return Err(format!(
            "monitor interface {interface} has unsupported link type {link_type}"
        ));
    }
    run_program("ip", &["link", "set", interface, "up"])?;
    let original_frequency = if selection.same_phy {
        None
    } else {
        run_program("iw", &["dev", interface, "info"])
            .ok()
            .as_deref()
            .and_then(iw_channel_frequency)
    };
    let socket = PacketSocket::open(interface)?;
    let started = std::time::Instant::now();
    let total_ms = duration.as_millis().max(1) as u64;
    let dwell = Duration::from_millis((total_ms / plans.len() as u64).max(1));
    let mut frames = 0u64;
    let mut channels = Vec::with_capacity(plans.len());
    let mut observations: HashMap<(String, String), ClientAccumulator> = HashMap::new();
    let mut buffer = vec![0u8; CAPTURE_BUFFER_LEN];
    for plan in &plans {
        if !selection.same_phy {
            let frequency = plan.frequency_mhz.to_string();
            run_program("iw", &["dev", interface, "set", "freq", &frequency])?;
            // Let the driver retune before attributing frames to this channel.
            std::thread::sleep(Duration::from_millis(25));
        }
        channels.push(plan.channel);
        let deadline = std::time::Instant::now() + dwell;
        loop {
            if std::time::Instant::now() >= deadline {
                break;
            }
            match socket.recv(&mut buffer) {
                Ok(0) => {}
                Ok(length) => {
                    let Some(frame) = decode_link_frame(&buffer[..length], link_type) else {
                        continue;
                    };
                    frames += 1;
                    let Some(observation) = parse_80211_frame(frame) else {
                        continue;
                    };
                    if selection
                        .own_macs
                        .iter()
                        .any(|mac| mac.eq_ignore_ascii_case(&observation.mac))
                    {
                        continue;
                    }
                    let entry = observations
                        .entry((observation.bssid, observation.mac))
                        .or_insert_with(|| ClientAccumulator {
                            channel: plan.channel,
                            data_frames: 0,
                            assoc_requests: 0,
                            auth_frames: 0,
                            last_seen: std::time::Instant::now(),
                        });
                    entry.channel = plan.channel;
                    entry.last_seen = std::time::Instant::now();
                    match observation.kind {
                        FrameKind::Data => entry.data_frames += 1,
                        FrameKind::Assoc => entry.assoc_requests += 1,
                        FrameKind::Auth => entry.auth_frames += 1,
                    }
                }
                Err(error)
                    if matches!(
                        error.kind(),
                        std::io::ErrorKind::WouldBlock
                            | std::io::ErrorKind::TimedOut
                            | std::io::ErrorKind::Interrupted
                    ) => {}
                Err(error) => return Err(format!("capture receive failed: {error}")),
            }
        }
    }
    if let Some(frequency) = original_frequency {
        let frequency = frequency.to_string();
        let _ = run_program("iw", &["dev", interface, "set", "freq", &frequency]);
    }
    let completed = std::time::Instant::now();
    let mut clients: Vec<MonitorClient> = observations
        .into_iter()
        .map(|((bssid, mac), entry)| MonitorClient {
            locally_administered: is_locally_administered(&mac),
            bssid,
            mac,
            channel: entry.channel,
            data_frames: entry.data_frames,
            assoc_requests: entry.assoc_requests,
            auth_frames: entry.auth_frames,
            last_seen_ms: completed
                .saturating_duration_since(entry.last_seen)
                .as_millis() as u64,
        })
        .collect();
    clients.sort_by(|left, right| {
        left.bssid
            .cmp(&right.bssid)
            .then_with(|| {
                let left_total = left.data_frames + left.assoc_requests + left.auth_frames;
                let right_total = right.data_frames + right.assoc_requests + right.auth_frames;
                right_total.cmp(&left_total)
            })
            .then_with(|| left.mac.cmp(&right.mac))
    });
    Ok(MonitorScanResult {
        interface: interface.to_owned(),
        duration_ms: completed.saturating_duration_since(started).as_millis() as u64,
        channels,
        frames,
        clients,
        age_ms: 0,
    })
}

#[cfg(target_os = "linux")]
fn read_link_type(interface: &str) -> Result<u32, String> {
    std::fs::read_to_string(format!("/sys/class/net/{interface}/type"))
        .map_err(|error| format!("cannot read link type for {interface}: {error}"))?
        .trim()
        .parse()
        .map_err(|_| format!("invalid link type reported for {interface}"))
}

#[cfg(target_os = "linux")]
fn run_program(program: &str, args: &[&str]) -> Result<String, String> {
    let output = std::process::Command::new(program)
        .args(args)
        .stdin(std::process::Stdio::null())
        .output()
        .map_err(|error| format!("cannot run {program}: {error}"))?;
    if output.status.success() {
        Ok(String::from_utf8_lossy(&output.stdout).into_owned())
    } else {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let message = stderr.trim();
        Err(if message.is_empty() {
            format!("{program} exited with {}", output.status)
        } else {
            message.chars().take(300).collect()
        })
    }
}

#[cfg(target_os = "linux")]
struct PacketSocket {
    fd: libc::c_int,
}

#[cfg(target_os = "linux")]
impl PacketSocket {
    fn open(interface: &str) -> Result<Self, String> {
        let name = std::ffi::CString::new(interface)
            .map_err(|_| "invalid monitor interface name".to_owned())?;
        // SAFETY: the C string outlives the call and if_nametoindex does not
        // retain the pointer.
        let index = unsafe { libc::if_nametoindex(name.as_ptr()) };
        if index == 0 {
            return Err(format!(
                "cannot find interface {interface}: {}",
                std::io::Error::last_os_error()
            ));
        }
        let protocol = (libc::ETH_P_ALL as u16).to_be();
        // SAFETY: socket() has no pointer arguments.
        let fd = unsafe {
            libc::socket(
                libc::AF_PACKET,
                libc::SOCK_RAW | libc::SOCK_CLOEXEC,
                i32::from(protocol),
            )
        };
        if fd < 0 {
            return Err(format!(
                "cannot open packet socket: {}",
                std::io::Error::last_os_error()
            ));
        }
        let socket = Self { fd };
        let address = libc::sockaddr_ll {
            sll_family: libc::AF_PACKET as u16,
            sll_protocol: protocol,
            sll_ifindex: index as i32,
            sll_hatype: 0,
            sll_pkttype: 0,
            sll_halen: 0,
            sll_addr: [0; 8],
        };
        // SAFETY: the sockaddr_ll lives for the call and matches its size.
        let bound = unsafe {
            libc::bind(
                fd,
                &address as *const libc::sockaddr_ll as *const libc::sockaddr,
                std::mem::size_of::<libc::sockaddr_ll>() as libc::socklen_t,
            )
        };
        if bound < 0 {
            return Err(format!(
                "cannot bind packet socket to {interface}: {}",
                std::io::Error::last_os_error()
            ));
        }
        let timeout = libc::timeval {
            tv_sec: 0,
            tv_usec: 100_000,
        };
        // SAFETY: the timeval is valid for the duration of setsockopt.
        let configured = unsafe {
            libc::setsockopt(
                fd,
                libc::SOL_SOCKET,
                libc::SO_RCVTIMEO,
                &timeout as *const libc::timeval as *const libc::c_void,
                std::mem::size_of::<libc::timeval>() as libc::socklen_t,
            )
        };
        if configured < 0 {
            return Err(format!(
                "cannot configure capture timeout: {}",
                std::io::Error::last_os_error()
            ));
        }
        Ok(socket)
    }

    fn recv(&self, buffer: &mut [u8]) -> std::io::Result<usize> {
        // SAFETY: the buffer is writable for its declared length and the fd is
        // owned by this PacketSocket.
        let received = unsafe { libc::recv(self.fd, buffer.as_mut_ptr().cast(), buffer.len(), 0) };
        if received < 0 {
            Err(std::io::Error::last_os_error())
        } else {
            Ok(received as usize)
        }
    }
}

#[cfg(target_os = "linux")]
impl Drop for PacketSocket {
    fn drop(&mut self) {
        // SAFETY: the descriptor is owned by this guard and closed once.
        unsafe {
            libc::close(self.fd);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn iw_listing() -> &'static str {
        r#"phy#0
	Interface wlan0
		ifindex 3
		wdev 0x1
		addr b8:27:eb:11:22:33
		type managed
	Interface uap0
		ifindex 4
		wdev 0x2
		addr ba:27:eb:11:22:33
		type AP
phy#1
	Interface mon0
		ifindex 5
		wdev 0x1
		addr 00:c0:ca:11:22:33
		type monitor
"#
    }

    fn candidate(frequency_mhz: u32, channel: u16, rssi_dbm: Option<i16>) -> ChannelCandidate {
        ChannelCandidate {
            frequency_mhz,
            channel,
            rssi_dbm,
        }
    }

    fn frame(
        control_low: u8,
        control_high: u8,
        addr1: [u8; 6],
        addr2: [u8; 6],
        addr3: [u8; 6],
    ) -> Vec<u8> {
        let mut bytes = vec![0u8; 24];
        bytes[0] = control_low;
        bytes[1] = control_high;
        bytes[4..10].copy_from_slice(&addr1);
        bytes[10..16].copy_from_slice(&addr2);
        bytes[16..22].copy_from_slice(&addr3);
        bytes
    }

    const BSSID: [u8; 6] = [0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01];
    const CLIENT: [u8; 6] = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];

    #[test]
    fn iw_dev_parsing_tracks_phy_mode_and_addresses() {
        let interfaces = parse_iw_dev(iw_listing());
        assert_eq!(interfaces.len(), 3);
        assert_eq!(interfaces[0].name, "wlan0");
        assert_eq!(interfaces[0].phy, "phy#0");
        assert_eq!(interfaces[0].mode, "managed");
        assert_eq!(interfaces[0].address.as_deref(), Some("b8:27:eb:11:22:33"));
        assert_eq!(interfaces[1].name, "uap0");
        assert_eq!(interfaces[1].mode, "ap");
        assert_eq!(interfaces[2].name, "mon0");
        assert_eq!(interfaces[2].phy, "phy#1");
        assert_eq!(interfaces[2].mode, "monitor");
    }

    #[test]
    fn monitor_selection_auto_detects_dedicated_adapter() {
        let selection =
            resolve_monitor_interface(&WifiMonitorConfig::default(), Some(iw_listing())).unwrap();
        assert_eq!(selection.interface, "mon0");
        assert!(!selection.same_phy);
        assert!(selection.own_macs.contains(&"ba:27:eb:11:22:33".to_owned()));
    }

    #[test]
    fn monitor_selection_flags_a_vif_on_the_robot_radio() {
        let listing = iw_listing().replace("phy#1", "phy#0");
        let selection =
            resolve_monitor_interface(&WifiMonitorConfig::default(), Some(&listing)).unwrap();
        assert_eq!(selection.interface, "mon0");
        assert!(selection.same_phy);
    }

    #[test]
    fn configured_monitor_interface_must_exist_and_be_in_monitor_mode() {
        let config = WifiMonitorConfig {
            interface: "wlan0".to_owned(),
            ..WifiMonitorConfig::default()
        };
        let error = resolve_monitor_interface(&config, Some(iw_listing())).unwrap_err();
        assert!(error.contains("not monitor mode"), "{error}");

        let config = WifiMonitorConfig {
            interface: "mon9".to_owned(),
            ..WifiMonitorConfig::default()
        };
        let error = resolve_monitor_interface(&config, Some(iw_listing())).unwrap_err();
        assert!(error.contains("not present"), "{error}");

        let error = resolve_monitor_interface(&WifiMonitorConfig::default(), None).unwrap_err();
        assert!(error.contains("iw dev"), "{error}");
    }

    #[test]
    fn no_monitor_interface_reports_an_actionable_error() {
        let listing = "phy#0\n\tInterface wlan0\n\t\ttype managed\n";
        let error =
            resolve_monitor_interface(&WifiMonitorConfig::default(), Some(listing)).unwrap_err();
        assert!(error.contains("monitor-mode interface"), "{error}");
    }

    #[test]
    fn radiotap_header_is_stripped_and_validated() {
        let mut packet = vec![0u8; 16];
        packet[2..4].copy_from_slice(&8u16.to_le_bytes());
        packet[8] = 0x80;
        let frame = strip_radiotap(&packet).unwrap();
        assert_eq!(frame.len(), 8);
        assert_eq!(frame[0], 0x80);
        assert!(strip_radiotap(&packet[..4]).is_none());
        packet[2..4].copy_from_slice(&40u16.to_le_bytes());
        assert!(strip_radiotap(&packet).is_none());
    }

    #[test]
    fn data_frames_map_the_client_to_the_ap() {
        // Type 2 (data), subtype 0 -> control low byte 0x08.
        let to_ds = frame(0x08, 0x01, BSSID, CLIENT, [0xff; 6]);
        let observation = parse_80211_frame(&to_ds).unwrap();
        assert_eq!(observation.kind, FrameKind::Data);
        assert_eq!(observation.bssid, "aa:bb:cc:dd:ee:01");
        assert_eq!(observation.mac, "02:11:22:33:44:55");

        let from_ds = frame(0x08, 0x02, CLIENT, BSSID, [0xff; 6]);
        let observation = parse_80211_frame(&from_ds).unwrap();
        assert_eq!(observation.kind, FrameKind::Data);
        assert_eq!(observation.bssid, "aa:bb:cc:dd:ee:01");
        assert_eq!(observation.mac, "02:11:22:33:44:55");
    }

    #[test]
    fn association_and_authentication_requests_are_observed() {
        let assoc = frame(0x00, 0x00, BSSID, CLIENT, BSSID);
        let observation = parse_80211_frame(&assoc).unwrap();
        assert_eq!(observation.kind, FrameKind::Assoc);
        assert_eq!(observation.bssid, "aa:bb:cc:dd:ee:01");
        assert_eq!(observation.mac, "02:11:22:33:44:55");

        // Authentication frame: type 0, subtype 11.
        let auth = frame(0xb0, 0x00, BSSID, CLIENT, BSSID);
        let observation = parse_80211_frame(&auth).unwrap();
        assert_eq!(observation.kind, FrameKind::Auth);

        // AP-to-client authentication responses are not client identities.
        let response = frame(0xb0, 0x00, CLIENT, BSSID, BSSID);
        assert!(parse_80211_frame(&response).is_none());
    }

    #[test]
    fn multicast_and_wds_frames_are_ignored() {
        let broadcast = frame(0x08, 0x02, [0xff; 6], BSSID, [0xff; 6]);
        assert!(parse_80211_frame(&broadcast).is_none());
        let wds = frame(0x08, 0x03, BSSID, CLIENT, [0xaa; 6]);
        assert!(parse_80211_frame(&wds).is_none());
        let mut too_short = frame(0x08, 0x01, BSSID, CLIENT, BSSID);
        too_short.truncate(16);
        assert!(parse_80211_frame(&too_short).is_none());
    }

    #[test]
    fn channel_plan_starts_with_the_active_channel_and_ranks_neighbours() {
        let active = [candidate(2437, 6, None)];
        let nearby = [
            candidate(2412, 1, Some(-70)),
            candidate(2462, 11, Some(-60)),
            candidate(2462, 11, Some(-55)),
            candidate(2437, 6, Some(-40)),
            candidate(5180, 36, Some(-30)),
        ];
        let plan = plan_channels(Duration::from_secs(8), &active, &nearby, false);
        assert_eq!(plan.len(), 4);
        assert_eq!(plan[0].channel, 6);
        assert_eq!(plan[1].channel, 11);
        assert_eq!(plan[2].channel, 36);
        assert_eq!(plan[3].channel, 1);
    }

    #[test]
    fn shared_radio_capture_never_selects_a_second_channel() {
        let active = [candidate(2437, 6, None), candidate(2412, 1, None)];
        let nearby = [candidate(2462, 11, Some(-40))];
        let plan = plan_channels(Duration::from_secs(8), &active, &nearby, true);
        assert_eq!(plan.len(), 1);
        assert_eq!(plan[0].channel, 6);
        assert!(plan_channels(Duration::from_secs(8), &[], &nearby, true).is_empty());
    }

    #[test]
    fn channel_plan_caps_channels_by_dwell_time() {
        let nearby: Vec<ChannelCandidate> = (1..=11)
            .map(|channel| candidate(2407 + u32::from(channel) * 5, channel, Some(-60)))
            .collect();
        let plan = plan_channels(Duration::from_secs(1), &[], &nearby, false);
        assert_eq!(plan.len(), 1);
        let plan = plan_channels(Duration::from_secs(8), &[], &nearby, false);
        assert_eq!(plan.len(), 5);
        let plan = plan_channels(Duration::from_secs(30), &[], &nearby, false);
        assert_eq!(plan.len(), 11);
    }

    #[test]
    fn iw_channel_line_yields_the_frequency() {
        let text = "\tchannel 6 (2437 MHz), width: 20 MHz, center1: 2437 MHz\n";
        assert_eq!(iw_channel_frequency(text), Some(2437));
        assert_eq!(iw_channel_frequency("type monitor\n"), None);
    }
}
