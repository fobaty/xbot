//! Thin NetworkManager adapter for the deployment page.
//!
//! The service never edits network profiles directly. `nmcli` is the same
//! interface the provisioning scripts use, so the UI and the boot script agree.

use std::collections::HashMap;
use std::net::IpAddr;
use std::process::Stdio;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use serde::Serialize;
use tokio::process::Command;
use tokio::time::timeout;

use crate::config::WifiMonitorConfig;
use crate::wifi_monitor;

const INTERFACES: [&str; 3] = ["eth0", "wlan0", "uap0"];
const DIAGNOSTIC_INTERFACES: [&str; 3] = ["wlan0", "uap0", "eth0"];
const COMMAND_TIMEOUT: Duration = Duration::from_secs(3);
const MIN_RATE_INTERVAL_S: f64 = 0.2;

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

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WifiDiagnostics {
    pub available: bool,
    pub error: Option<String>,
    pub radios: Vec<RadioInfo>,
    pub uplink: Option<WifiLink>,
    pub stations: Vec<StationStats>,
    pub survey: Vec<ChannelSurvey>,
    pub nearby: Vec<NearbyNetwork>,
    pub interference: Option<InterferenceSummary>,
    pub traffic: Vec<InterfaceTraffic>,
    pub bluetooth: BluetoothStatus,
    pub monitor: WifiMonitorStatus,
    pub issues: Vec<WifiIssue>,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WifiMonitorStatus {
    pub available: bool,
    pub interface: Option<String>,
    /// The monitor VIF shares a phy with `wlan0`/`uap0`, so capture is
    /// limited to the current channel and never hops.
    pub shared_radio: bool,
    /// Why no monitor interface is available.
    pub error: Option<String>,
    pub scanning: bool,
    /// Error from the most recent monitor capture attempt, cleared on success.
    pub last_scan_error: Option<String>,
    pub scan: Option<wifi_monitor::MonitorScanResult>,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct BluetoothStatus {
    /// True when a Linux Bluetooth HCI device is exposed under sysfs.
    pub available: bool,
    pub detail: Option<String>,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct RadioInfo {
    pub interface: String,
    /// `station`, `access-point` or `other`.
    pub mode: String,
    pub ssid: Option<String>,
    pub mac: Option<String>,
    pub channel: Option<u16>,
    pub frequency_mhz: Option<u32>,
    pub band: Option<String>,
    pub width_mhz: Option<u32>,
    pub center_frequency_mhz: Option<u32>,
    pub tx_power_dbm: Option<f64>,
    pub power_save: Option<bool>,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WifiLink {
    pub interface: String,
    pub ssid: Option<String>,
    pub bssid: Option<String>,
    pub channel: Option<u16>,
    pub frequency_mhz: Option<u32>,
    pub band: Option<String>,
    pub width_mhz: Option<u32>,
    pub center_frequency_mhz: Option<u32>,
    pub rssi_dbm: Option<i16>,
    pub signal_percent: Option<u8>,
    pub noise_dbm: Option<i16>,
    pub rx_bitrate_mbps: Option<f64>,
    pub tx_bitrate_mbps: Option<f64>,
    pub rx_bitrate_detail: Option<String>,
    pub tx_bitrate_detail: Option<String>,
    pub expected_throughput_mbps: Option<f64>,
    pub connected_seconds: Option<u64>,
    pub inactive_ms: Option<u64>,
    pub tx_retries: Option<u64>,
    pub tx_failed: Option<u64>,
    pub rx_drop_misc: Option<u64>,
    pub rx_bytes: Option<u64>,
    pub tx_bytes: Option<u64>,
    pub rx_packets: Option<u64>,
    pub tx_packets: Option<u64>,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct StationStats {
    pub interface: String,
    /// `uplink` for the access point the Pi is joined to, `client` for an AP station.
    pub role: String,
    pub mac: String,
    /// AP client IPv4 address resolved from the neighbour table or a DHCP lease.
    pub ip: Option<String>,
    /// AP client DHCP hostname when the client offered one in its lease.
    pub hostname: Option<String>,
    /// True when the MAC has the locally administered bit set (private/random).
    pub locally_administered: bool,
    pub signal_dbm: Option<i16>,
    pub signal_avg_dbm: Option<i16>,
    pub signal_percent: Option<u8>,
    pub rx_bitrate_mbps: Option<f64>,
    pub tx_bitrate_mbps: Option<f64>,
    pub rx_bitrate_detail: Option<String>,
    pub tx_bitrate_detail: Option<String>,
    pub expected_throughput_mbps: Option<f64>,
    pub rx_bytes: Option<u64>,
    pub tx_bytes: Option<u64>,
    pub rx_packets: Option<u64>,
    pub tx_packets: Option<u64>,
    /// Per-poll traffic deltas derived from the station dump counters.
    pub rx_bytes_per_sec: Option<f64>,
    pub tx_bytes_per_sec: Option<f64>,
    pub rx_packets_per_sec: Option<f64>,
    pub tx_packets_per_sec: Option<f64>,
    pub sample_seconds: Option<f64>,
    pub tx_retries: Option<u64>,
    pub tx_failed: Option<u64>,
    pub rx_drop_misc: Option<u64>,
    pub inactive_ms: Option<u64>,
    pub connected_seconds: Option<u64>,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ChannelSurvey {
    pub interface: String,
    pub frequency_mhz: Option<u32>,
    pub channel: Option<u16>,
    pub band: Option<String>,
    pub in_use: bool,
    pub noise_dbm: Option<i16>,
    pub active_ms: Option<u64>,
    pub busy_ms: Option<u64>,
    pub rx_ms: Option<u64>,
    pub tx_ms: Option<u64>,
    pub busy_percent: Option<f32>,
    pub rx_percent: Option<f32>,
    pub tx_percent: Option<f32>,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct NearbyNetwork {
    pub bssid: String,
    pub ssid: String,
    pub rssi_dbm: i16,
    pub signal_percent: u8,
    pub channel: Option<u16>,
    pub frequency_mhz: Option<u32>,
    pub band: Option<String>,
    pub width_mhz: u32,
    pub center_frequency_mhz: Option<u32>,
    pub security: String,
    /// PHY generation inferred from the scan IEs, when the scan reported them.
    pub standard: Option<String>,
    /// Age of the cached scan entry at collection time, when reported.
    pub last_seen_ms: Option<u64>,
    /// True when the BSSID has the locally administered bit set.
    pub locally_administered: bool,
    pub associated: bool,
    pub same_channel: bool,
    pub adjacent_channel: bool,
    /// Fraction of our active channel width covered by this BSS, in percent.
    pub overlap_percent: Option<f32>,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct InterferenceSummary {
    pub channel: u16,
    pub frequency_mhz: u32,
    pub band: String,
    pub width_mhz: u32,
    pub same_channel_count: u32,
    pub adjacent_channel_count: u32,
    pub overlapping_count: u32,
    pub strongest_interferer_dbm: Option<i16>,
    pub noise_dbm: Option<i16>,
    pub busy_percent: Option<f32>,
    pub rx_percent: Option<f32>,
    pub tx_percent: Option<f32>,
    pub interference_percent: Option<u8>,
    /// `good`, `fair`, `poor` or `unknown`.
    pub quality: String,
    pub recommended_channel: Option<u16>,
    pub scan_available: bool,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct TrafficCounters {
    pub rx_bytes: u64,
    pub tx_bytes: u64,
    pub rx_packets: u64,
    pub tx_packets: u64,
    pub rx_errors: u64,
    pub tx_errors: u64,
    pub rx_dropped: u64,
    pub tx_dropped: u64,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct InterfaceTraffic {
    pub interface: String,
    #[serde(flatten)]
    pub counters: TrafficCounters,
    pub rx_bytes_per_sec: Option<f64>,
    pub tx_bytes_per_sec: Option<f64>,
    pub rx_packets_per_sec: Option<f64>,
    pub tx_packets_per_sec: Option<f64>,
    pub sample_seconds: Option<f64>,
}

#[derive(Clone, Debug, Default, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WifiIssue {
    pub code: String,
    /// `info`, `warn` or `bad`.
    pub severity: String,
    pub message: String,
}

#[derive(Clone, Copy, Default)]
struct StationCounters {
    rx_bytes: Option<u64>,
    tx_bytes: Option<u64>,
    rx_packets: Option<u64>,
    tx_packets: Option<u64>,
}

/// Holds the previous interface and station counters so throughput is a delta
/// between polls instead of a lifetime average. The optional monitor capture
/// keeps only the latest passive scan result in memory.
#[derive(Default)]
pub struct Monitor {
    previous: Mutex<HashMap<String, (Instant, TrafficCounters)>>,
    previous_stations: Mutex<HashMap<String, (Instant, StationCounters)>>,
    monitor_config: WifiMonitorConfig,
    monitor_scan: Mutex<Option<(wifi_monitor::MonitorScanResult, Instant)>>,
    monitor_error: Mutex<Option<String>>,
    monitor_scanning: AtomicBool,
}

impl Monitor {
    pub fn new(monitor_config: WifiMonitorConfig) -> Self {
        Self {
            monitor_config,
            ..Self::default()
        }
    }

    pub async fn monitor_scan(&self) -> Result<(), String> {
        struct Reset<'a>(&'a AtomicBool);
        impl Drop for Reset<'_> {
            fn drop(&mut self) {
                self.0.store(false, Ordering::SeqCst);
            }
        }
        if self.monitor_scanning.swap(true, Ordering::SeqCst) {
            return Err("a monitor-mode scan is already running".to_owned());
        }
        let _reset = Reset(&self.monitor_scanning);
        match self.run_monitor_scan().await {
            Ok(result) => {
                *self
                    .monitor_scan
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner()) =
                    Some((result, Instant::now()));
                *self
                    .monitor_error
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner()) = None;
                Ok(())
            }
            Err(error) => {
                *self
                    .monitor_error
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner()) = Some(error.clone());
                Err(error)
            }
        }
    }

    async fn run_monitor_scan(&self) -> Result<wifi_monitor::MonitorScanResult, String> {
        let listing = iw_output(&["dev"])
            .await
            .ok_or_else(|| "iw dev is unavailable".to_owned())?;
        let selection =
            wifi_monitor::resolve_monitor_interface(&self.monitor_config, Some(&listing))?;
        let interface = selection.interface.clone();
        let monitor_args = ["dev", interface.as_str(), "info"];
        let (wlan_info, uap_info, monitor_info, wlan_scan, uap_scan) = tokio::join!(
            iw_output(&["dev", "wlan0", "info"]),
            iw_output(&["dev", "uap0", "info"]),
            iw_output(&monitor_args),
            iw_output(&["dev", "wlan0", "scan", "dump"]),
            iw_output(&["dev", "uap0", "scan", "dump"]),
        );
        let mut active = Vec::new();
        for text in [
            wlan_info.as_deref(),
            uap_info.as_deref(),
            monitor_info.as_deref(),
        ]
        .into_iter()
        .flatten()
        {
            let info = parse_iw_info(text);
            if let Some(frequency) = info.frequency_mhz.filter(|frequency| *frequency > 0) {
                let channel = info
                    .channel
                    .or_else(|| freq_to_channel(frequency))
                    .unwrap_or(0);
                if channel > 0 {
                    active.push(wifi_monitor::ChannelCandidate {
                        frequency_mhz: frequency,
                        channel,
                        rssi_dbm: None,
                    });
                }
            }
        }
        let mut nearby = Vec::new();
        for text in [wlan_scan.as_deref(), uap_scan.as_deref()]
            .into_iter()
            .flatten()
        {
            for network in parse_scan_dump(text, None) {
                let channel = network
                    .channel
                    .or_else(|| network.frequency_mhz.and_then(freq_to_channel))
                    .unwrap_or(0);
                let frequency = network
                    .frequency_mhz
                    .or_else(|| channel_to_freq(channel, network.band.as_deref()))
                    .unwrap_or(0);
                if channel > 0 && frequency > 0 {
                    nearby.push(wifi_monitor::ChannelCandidate {
                        frequency_mhz: frequency,
                        channel,
                        rssi_dbm: Some(network.rssi_dbm),
                    });
                }
            }
        }
        let duration = Duration::from_secs(self.monitor_config.scan_seconds);
        wifi_monitor::capture(selection, duration, &active, &nearby).await
    }

    fn monitor_status(&self, iw_dev: Option<&str>) -> WifiMonitorStatus {
        let selection = wifi_monitor::resolve_monitor_interface(&self.monitor_config, iw_dev);
        let (available, interface, shared_radio, error) = match selection {
            Ok(selection) => (true, Some(selection.interface), selection.same_phy, None),
            Err(error) => (false, None, false, Some(error)),
        };
        let scan = self
            .monitor_scan
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .as_ref()
            .map(|(result, completed)| {
                let mut result = result.clone();
                result.age_ms = completed.elapsed().as_millis() as u64;
                result
            });
        let last_scan_error = self
            .monitor_error
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
            .clone();
        WifiMonitorStatus {
            available,
            interface,
            shared_radio,
            error,
            scanning: self.monitor_scanning.load(Ordering::SeqCst),
            last_scan_error,
            scan,
        }
    }

    pub async fn diagnostics(&self) -> WifiDiagnostics {
        let (
            wlan_info,
            uap_info,
            wlan_power_save,
            uap_power_save,
            wlan_link,
            wlan_stations,
            uap_stations,
            wlan_survey,
            uap_survey,
            wlan_scan,
            uap_scan,
            traffic,
            uptime_text,
            bluetooth_present,
            iw_dev,
        ) = tokio::join!(
            iw_output(&["dev", "wlan0", "info"]),
            iw_output(&["dev", "uap0", "info"]),
            iw_output(&["dev", "wlan0", "get", "power_save"]),
            iw_output(&["dev", "uap0", "get", "power_save"]),
            iw_output(&["dev", "wlan0", "link"]),
            iw_output(&["dev", "wlan0", "station", "dump"]),
            iw_output(&["dev", "uap0", "station", "dump"]),
            iw_output(&["dev", "wlan0", "survey", "dump"]),
            iw_output(&["dev", "uap0", "survey", "dump"]),
            iw_output(&["dev", "wlan0", "scan", "dump"]),
            iw_output(&["dev", "uap0", "scan", "dump"]),
            collect_traffic(),
            tokio::fs::read_to_string("/proc/uptime"),
            bluetooth_present(),
            iw_output(&["dev"]),
        );
        let uptime_seconds = uptime_text.ok().and_then(|text| parse_f64_first(&text));

        let wlan_iw = wlan_info.as_deref().map(parse_iw_info);
        let uap_iw = uap_info.as_deref().map(parse_iw_info);
        let mut radios = Vec::new();
        if let Some(info) = &wlan_iw {
            radios.push(radio_info(
                "wlan0",
                info,
                wlan_power_save.as_deref().and_then(parse_power_save),
            ));
        }
        if let Some(info) = &uap_iw {
            radios.push(radio_info(
                "uap0",
                info,
                uap_power_save.as_deref().and_then(parse_power_save),
            ));
        }
        let ap_interface = if uap_iw.is_some() {
            Some("uap0".to_owned())
        } else if wlan_iw
            .as_ref()
            .is_some_and(|info| normalize_mode(info.mode.as_deref()) == "access-point")
        {
            Some("wlan0".to_owned())
        } else {
            None
        };
        if let Some(interface) = ap_interface.as_deref() {
            let ssid = ap_ssid().await;
            if let Some(radio) = radios.iter_mut().find(|radio| radio.interface == interface) {
                if radio.ssid.is_none() {
                    radio.ssid = ssid;
                }
            }
        }

        let mut uplink = wlan_link.as_deref().and_then(parse_iw_link);
        if let Some(link) = uplink.as_mut() {
            if let Some(info) = &wlan_iw {
                apply_radio_to_link(link, info);
            }
        }

        let mut stations = Vec::new();
        if let Some(text) = wlan_stations.as_deref() {
            let role = if uplink.is_some() {
                "uplink"
            } else if ap_interface.as_deref() == Some("wlan0") {
                "client"
            } else {
                "station"
            };
            stations.extend(parse_station_stats(text, "wlan0", role));
        }
        if let Some(text) = uap_stations.as_deref() {
            stations.extend(parse_station_stats(text, "uap0", "client"));
        }
        enrich_station_identity(&mut stations).await;
        apply_station_rates(&self.previous_stations, &mut stations);
        if let Some(link) = uplink.as_mut() {
            merge_uplink_station(link, &stations);
        }

        let mut survey = Vec::new();
        if let Some(text) = wlan_survey.as_deref() {
            survey.extend(parse_survey_dump(text, "wlan0"));
        }
        if let Some(text) = uap_survey.as_deref() {
            survey.extend(parse_survey_dump(text, "uap0"));
        }

        // Both interfaces see the same radio cache, but merging keeps entries
        // that only one interface reported and preserves the associated flag.
        let mut nearby = Vec::new();
        if let Some(text) = wlan_scan.as_deref() {
            nearby.extend(parse_scan_dump(text, uptime_seconds));
        }
        if let Some(text) = uap_scan.as_deref() {
            nearby.extend(parse_scan_dump(text, uptime_seconds));
        }
        if nearby.is_empty() {
            if let Some(text) = cached_nmcli_networks().await {
                let parsed = parse_nmcli_wifi_list(&text);
                if !parsed.is_empty() {
                    nearby = parsed;
                }
            }
        }
        sort_and_dedup_networks(&mut nearby);
        let scan_available = !nearby.is_empty();

        let active = active_channel(uplink.as_ref(), &radios);
        let active_survey = active
            .as_ref()
            .and_then(|active| select_survey(&survey, active));
        if let (Some(link), Some(summary)) = (uplink.as_mut(), active.as_ref()) {
            if link.noise_dbm.is_none() {
                link.noise_dbm = active_survey.and_then(|entry| entry.noise_dbm);
            }
            if link.channel.is_none() {
                link.channel = Some(summary.channel);
            }
            if link.frequency_mhz.is_none() {
                link.frequency_mhz = Some(summary.frequency_mhz);
            }
            if link.band.is_none() {
                link.band = Some(summary.band.clone());
            }
            if link.width_mhz.is_none() {
                link.width_mhz = Some(summary.width_mhz);
            }
        }

        let own_bssids = own_bssids(uplink.as_ref(), &radios);
        let mut active_width = active
            .as_ref()
            .map(|active| active.width_mhz)
            .unwrap_or(20)
            .max(20);
        if active_width == 0 {
            active_width = 20;
        }
        annotate_nearby(&mut nearby, active.as_ref(), active_width, &own_bssids);

        let band = active
            .as_ref()
            .map(|active| active.band.clone())
            .or_else(|| dominant_band(&nearby));
        let recommended = recommend_channel(
            band.as_deref(),
            active.as_ref(),
            &nearby,
            &own_bssids,
            scan_available,
        );
        let interference = active.as_ref().map(|active| {
            let mut summary = summarize_interference(
                active,
                active_width,
                &nearby,
                active_survey,
                &own_bssids,
                scan_available,
            );
            summary.recommended_channel = recommended;
            let signal = relevant_signal(uplink.as_ref(), &stations);
            summary.quality = quality(
                signal,
                summary.busy_percent,
                summary.noise_dbm,
                summary.interference_percent,
            );
            summary
        });

        let traffic = apply_traffic_rates(&self.previous, traffic);
        let bluetooth = BluetoothStatus {
            available: bluetooth_present,
            detail: (!bluetooth_present).then(|| {
                "no HCI adapter (Bluetooth is disabled for the primary UART or absent)".to_owned()
            }),
        };
        let mut issues = build_issues(
            uplink.as_ref(),
            &stations,
            &radios,
            &traffic,
            &nearby,
            interference.as_ref(),
            scan_available,
            bluetooth.available,
        );
        let monitor = self.monitor_status(iw_dev.as_deref());
        if !self.monitor_config.interface.trim().is_empty() && !monitor.available {
            if let Some(error) = monitor.error.as_deref() {
                push_issue(
                    &mut issues,
                    "wifi_monitor",
                    "warn",
                    format!("monitor interface unavailable: {error}"),
                );
            }
        }
        if let Some(error) = monitor.last_scan_error.as_deref() {
            push_issue(
                &mut issues,
                "wifi_monitor_scan",
                "warn",
                format!("last monitor scan failed: {error}"),
            );
        }
        let available =
            !radios.is_empty() || !stations.is_empty() || !nearby.is_empty() || !traffic.is_empty();
        let error = if available {
            None
        } else {
            Some("no Wi-Fi interface data (iw unavailable or wlan0/uap0 absent)".to_owned())
        };
        WifiDiagnostics {
            available,
            error,
            radios,
            uplink,
            stations,
            survey,
            nearby,
            interference,
            traffic,
            bluetooth,
            monitor,
            issues,
        }
    }
}

#[derive(Clone, Debug, Default)]
struct IwInfo {
    channel: Option<u16>,
    frequency_mhz: Option<u32>,
    width_mhz: Option<u32>,
    center_frequency_mhz: Option<u32>,
    mac: Option<String>,
    ssid: Option<String>,
    mode: Option<String>,
    tx_power_dbm: Option<f64>,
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
    let mut info = IwInfo::default();
    for line in text.lines() {
        let line = line.trim();
        if let Some(value) = line.strip_prefix("addr ") {
            info.mac = Some(value.trim().to_ascii_lowercase());
        } else if let Some(value) = line.strip_prefix("ssid ") {
            info.ssid = Some(value.trim().to_owned());
        } else if let Some(value) = line.strip_prefix("type ") {
            info.mode = Some(value.trim().to_owned());
        } else if let Some(rest) = line.strip_prefix("channel ") {
            let mut parts = rest.split_whitespace();
            info.channel = parts.next().and_then(|value| value.parse().ok());
            info.frequency_mhz = parts
                .next()
                .and_then(|value| value.trim_start_matches('(').parse().ok());
            if let Some(value) = value_after_label(rest, "width:") {
                info.width_mhz = parse_u32_first(value);
            }
            if let Some(value) = value_after_label(rest, "center1:") {
                info.center_frequency_mhz = parse_u32_first(value);
            }
        } else if let Some(value) = line.strip_prefix("txpower ") {
            info.tx_power_dbm = parse_f64_first(value);
        }
    }
    if info.channel.is_none() {
        info.channel = info.frequency_mhz.and_then(freq_to_channel);
    }
    if info.center_frequency_mhz.is_none() {
        info.center_frequency_mhz = info.frequency_mhz;
    }
    info
}

fn normalize_mode(mode: Option<&str>) -> &'static str {
    match mode
        .unwrap_or_default()
        .trim()
        .to_ascii_lowercase()
        .as_str()
    {
        "station" | "managed" => "station",
        "ap" | "__ap" | "access-point" => "access-point",
        _ => "other",
    }
}

fn radio_info(interface: &str, info: &IwInfo, power_save: Option<bool>) -> RadioInfo {
    RadioInfo {
        interface: interface.to_owned(),
        mode: normalize_mode(info.mode.as_deref()).to_owned(),
        ssid: info.ssid.clone(),
        mac: info.mac.clone(),
        channel: info.channel,
        frequency_mhz: info.frequency_mhz,
        band: info.frequency_mhz.and_then(band_name).map(str::to_owned),
        width_mhz: info.width_mhz,
        center_frequency_mhz: info.center_frequency_mhz,
        tx_power_dbm: info.tx_power_dbm,
        power_save,
    }
}

fn apply_radio_to_link(link: &mut WifiLink, info: &IwInfo) {
    if link.channel.is_none() {
        link.channel = info.channel;
    }
    if link.frequency_mhz.is_none() {
        link.frequency_mhz = info.frequency_mhz;
    }
    if link.channel.is_none() {
        link.channel = link.frequency_mhz.and_then(freq_to_channel);
    }
    if link.frequency_mhz.is_none() {
        link.frequency_mhz = link
            .channel
            .and_then(|channel| channel_to_freq(channel, info.frequency_mhz.and_then(band_name)));
    }
    if link.band.is_none() {
        link.band = link.frequency_mhz.and_then(band_name).map(str::to_owned);
    }
    if link.width_mhz.is_none() {
        link.width_mhz = info.width_mhz.or(Some(20));
    }
    if link.center_frequency_mhz.is_none() {
        link.center_frequency_mhz = info.center_frequency_mhz;
    }
}

fn parse_power_save(text: &str) -> Option<bool> {
    text.lines().find_map(|line| {
        let value = line.trim().strip_prefix("Power save:")?.trim();
        match value {
            "on" => Some(true),
            "off" => Some(false),
            _ => None,
        }
    })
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

/// Attach DHCP and neighbour identity to stations that are clients of our own
/// access point. Neighbouring networks do not expose their client list to a
/// scan, so identity enrichment only ever applies to local AP stations.
async fn enrich_station_identity(stations: &mut [StationStats]) {
    let mut interfaces: Vec<String> = stations
        .iter()
        .filter(|station| station.role == "client")
        .map(|station| station.interface.clone())
        .collect();
    interfaces.sort();
    interfaces.dedup();
    for interface in interfaces {
        let neighbors = command_output_bounded("ip", &["-4", "neigh", "show", "dev", &interface])
            .await
            .map(|text| parse_neighbor_ips(&text))
            .unwrap_or_default();
        let leases = dhcp_leases(&interface).await;
        apply_station_identity(stations, &interface, &neighbors, &leases);
    }
}

fn apply_station_identity(
    stations: &mut [StationStats],
    interface: &str,
    neighbors: &HashMap<String, String>,
    leases: &HashMap<String, DhcpLease>,
) {
    for station in stations
        .iter_mut()
        .filter(|station| station.role == "client" && station.interface == interface)
    {
        let lease = leases.get(&station.mac);
        station.ip = neighbors.get(&station.mac).cloned().or_else(|| {
            lease
                .map(|lease| lease.ip.clone())
                .filter(|ip| !ip.is_empty())
        });
        station.hostname = lease.and_then(|lease| lease.hostname.clone());
    }
}

fn is_locally_administered_mac(mac: &str) -> bool {
    mac.split(':')
        .next()
        .and_then(|octet| u8::from_str_radix(octet, 16).ok())
        .is_some_and(|octet| octet & 0x02 != 0)
}

async fn bluetooth_present() -> bool {
    let Ok(mut entries) = tokio::fs::read_dir("/sys/class/bluetooth").await else {
        return false;
    };
    while let Ok(Some(entry)) = entries.next_entry().await {
        if entry.file_name().to_string_lossy().starts_with("hci") {
            return true;
        }
    }
    false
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
    parse_station_stats(text, "", "")
        .into_iter()
        .map(|station| ApClient {
            mac: station.mac,
            hostname: None,
            ip: None,
            rssi_dbm: station.signal_dbm.unwrap_or(0),
            signal_percent: station.signal_percent.unwrap_or(0),
            connected_seconds: station.connected_seconds,
            rx_bitrate_mbps: station.rx_bitrate_mbps,
            tx_bitrate_mbps: station.tx_bitrate_mbps,
        })
        .collect()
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

async fn iw_output(args: &[&str]) -> Option<String> {
    command_output_bounded("iw", args).await
}

async fn command_output_bounded(program: &str, args: &[&str]) -> Option<String> {
    let mut command = Command::new(program);
    command.args(args).stdin(Stdio::null()).kill_on_drop(true);
    let output = timeout(COMMAND_TIMEOUT, command.output())
        .await
        .ok()?
        .ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).into_owned())
}

fn parse_u32_first(text: &str) -> Option<u32> {
    text.split_whitespace().next()?.parse().ok()
}

fn parse_u64_first(text: &str) -> Option<u64> {
    text.split_whitespace().next()?.parse().ok()
}

fn parse_f64_first(text: &str) -> Option<f64> {
    text.split_whitespace().next()?.parse().ok()
}

fn parse_leading_number(text: &str) -> Option<f64> {
    let token = text.split_whitespace().next()?;
    let number: String = token
        .chars()
        .take_while(|character| character.is_ascii_digit() || matches!(character, '.' | '-'))
        .collect();
    number.parse().ok()
}

fn value_after_label<'a>(text: &'a str, label: &str) -> Option<&'a str> {
    let (_, rest) = text.split_once(label)?;
    Some(rest.trim())
}

fn starts_with_ascii_ignore_case(text: &str, prefix: &str) -> bool {
    text.get(..prefix.len())
        .is_some_and(|head| head.eq_ignore_ascii_case(prefix))
}

fn parse_bitrate(text: &str) -> (Option<f64>, Option<String>) {
    let trimmed = text.trim();
    let mut parts = trimmed.splitn(2, char::is_whitespace);
    let value = parts.next().and_then(|value| value.parse::<f64>().ok());
    let detail = parts
        .next()
        .map(str::trim)
        .map(|detail| {
            detail
                .strip_prefix("MBit/s")
                .or_else(|| detail.strip_prefix("Gbit/s"))
                .unwrap_or(detail)
                .trim()
        })
        .filter(|detail| !detail.is_empty())
        .map(str::to_owned);
    (value, detail)
}

fn parse_bytes_packets(text: &str) -> (Option<u64>, Option<u64>) {
    let mut tokens = text.split_whitespace();
    let bytes = tokens.next().and_then(|value| value.parse().ok());
    let packets = text
        .split_once('(')
        .and_then(|(_, rest)| rest.split_whitespace().next())
        .and_then(|value| value.parse().ok());
    (bytes, packets)
}

fn parse_iw_link(text: &str) -> Option<WifiLink> {
    let mut link = WifiLink {
        interface: "wlan0".to_owned(),
        ..WifiLink::default()
    };
    let mut connected = false;
    for line in text.lines() {
        let line = line.trim();
        if let Some(rest) = line.strip_prefix("Connected to ") {
            connected = true;
            link.bssid = rest.split_whitespace().next().map(str::to_ascii_lowercase);
        } else if let Some(value) = line.strip_prefix("SSID:") {
            link.ssid = Some(value.trim().to_owned());
        } else if let Some(value) = line.strip_prefix("freq:") {
            link.frequency_mhz = parse_u32_first(value);
            link.channel = link.frequency_mhz.and_then(freq_to_channel);
            link.band = link.frequency_mhz.and_then(band_name).map(str::to_owned);
        } else if let Some(value) = line.strip_prefix("signal:") {
            if let Some(rssi) = parse_dbm(value) {
                link.rssi_dbm = Some(rssi);
                link.signal_percent = Some(signal_percent(rssi));
            }
        } else if let Some(value) = line.strip_prefix("rx bitrate:") {
            let (rate, detail) = parse_bitrate(value);
            link.rx_bitrate_mbps = rate;
            link.rx_bitrate_detail = detail;
        } else if let Some(value) = line.strip_prefix("tx bitrate:") {
            let (rate, detail) = parse_bitrate(value);
            link.tx_bitrate_mbps = rate;
            link.tx_bitrate_detail = detail;
        } else if let Some(value) = line.strip_prefix("RX:") {
            let (bytes, packets) = parse_bytes_packets(value);
            link.rx_bytes = bytes;
            link.rx_packets = packets;
        } else if let Some(value) = line.strip_prefix("TX:") {
            let (bytes, packets) = parse_bytes_packets(value);
            link.tx_bytes = bytes;
            link.tx_packets = packets;
        }
    }
    connected.then_some(link)
}

fn parse_station_stats(text: &str, interface: &str, role: &str) -> Vec<StationStats> {
    let mut stations: Vec<StationStats> = Vec::new();
    for line in text.lines() {
        let line = line.trim();
        if let Some(rest) = line.strip_prefix("Station ") {
            if let Some(mac) = rest.split_whitespace().next() {
                let mac = mac.to_ascii_lowercase();
                stations.push(StationStats {
                    interface: interface.to_owned(),
                    role: role.to_owned(),
                    locally_administered: is_locally_administered_mac(&mac),
                    mac,
                    ..StationStats::default()
                });
            }
            continue;
        }
        let Some(station) = stations.last_mut() else {
            continue;
        };
        if let Some(value) = line.strip_prefix("signal:") {
            if let Some(rssi) = parse_dbm(value) {
                station.signal_dbm = Some(rssi);
                station.signal_percent = Some(signal_percent(rssi));
            }
        } else if let Some(value) = line.strip_prefix("signal avg:") {
            station.signal_avg_dbm = parse_dbm(value);
        } else if let Some(value) = line.strip_prefix("tx bitrate:") {
            let (rate, detail) = parse_bitrate(value);
            station.tx_bitrate_mbps = rate;
            station.tx_bitrate_detail = detail;
        } else if let Some(value) = line.strip_prefix("rx bitrate:") {
            let (rate, detail) = parse_bitrate(value);
            station.rx_bitrate_mbps = rate;
            station.rx_bitrate_detail = detail;
        } else if let Some(value) = line.strip_prefix("expected throughput:") {
            station.expected_throughput_mbps = parse_leading_number(value);
        } else if let Some(value) = line.strip_prefix("rx bytes:") {
            station.rx_bytes = parse_u64_first(value);
        } else if let Some(value) = line.strip_prefix("tx bytes:") {
            station.tx_bytes = parse_u64_first(value);
        } else if let Some(value) = line.strip_prefix("rx packets:") {
            station.rx_packets = parse_u64_first(value);
        } else if let Some(value) = line.strip_prefix("tx packets:") {
            station.tx_packets = parse_u64_first(value);
        } else if let Some(value) = line.strip_prefix("tx retries:") {
            station.tx_retries = parse_u64_first(value);
        } else if let Some(value) = line.strip_prefix("tx failed:") {
            station.tx_failed = parse_u64_first(value);
        } else if let Some(value) = line.strip_prefix("rx drop misc:") {
            station.rx_drop_misc = parse_u64_first(value);
        } else if let Some(value) = line.strip_prefix("connected time:") {
            station.connected_seconds = parse_u64_first(value);
        } else if let Some(value) = line.strip_prefix("inactive time:") {
            station.inactive_ms = parse_u64_first(value);
        }
    }
    stations
}

fn merge_uplink_station(link: &mut WifiLink, stations: &[StationStats]) {
    let Some(bssid) = link.bssid.as_deref() else {
        return;
    };
    let Some(station) = stations
        .iter()
        .find(|station| station.mac.eq_ignore_ascii_case(bssid))
    else {
        return;
    };
    if link.rssi_dbm.is_none() {
        link.rssi_dbm = station.signal_dbm;
        link.signal_percent = station.signal_percent;
    }
    if link.rx_bitrate_mbps.is_none() {
        link.rx_bitrate_mbps = station.rx_bitrate_mbps;
        link.rx_bitrate_detail = station.rx_bitrate_detail.clone();
    }
    if link.tx_bitrate_mbps.is_none() {
        link.tx_bitrate_mbps = station.tx_bitrate_mbps;
        link.tx_bitrate_detail = station.tx_bitrate_detail.clone();
    }
    link.expected_throughput_mbps = station.expected_throughput_mbps;
    link.connected_seconds = station.connected_seconds;
    link.inactive_ms = station.inactive_ms;
    link.tx_retries = station.tx_retries;
    link.tx_failed = station.tx_failed;
    link.rx_drop_misc = station.rx_drop_misc;
    if link.rx_bytes.is_none() {
        link.rx_bytes = station.rx_bytes;
    }
    if link.tx_bytes.is_none() {
        link.tx_bytes = station.tx_bytes;
    }
    if link.rx_packets.is_none() {
        link.rx_packets = station.rx_packets;
    }
    if link.tx_packets.is_none() {
        link.tx_packets = station.tx_packets;
    }
}

fn percent_of(value: Option<u64>, total: Option<u64>) -> Option<f32> {
    let value = value?;
    let total = total?;
    if total == 0 {
        return None;
    }
    Some(((value as f64 / total as f64) * 100.0).clamp(0.0, 100.0) as f32)
}

fn parse_survey_dump(text: &str, interface: &str) -> Vec<ChannelSurvey> {
    let mut surveys = Vec::new();
    let mut current: Option<ChannelSurvey> = None;
    for line in text.lines() {
        let line = line.trim();
        if line.starts_with("Survey data from ") {
            if let Some(entry) = current.take() {
                surveys.push(entry);
            }
            current = Some(ChannelSurvey {
                interface: interface.to_owned(),
                ..ChannelSurvey::default()
            });
            continue;
        }
        let Some(entry) = current.as_mut() else {
            continue;
        };
        let Some((key, value)) = line.split_once(':') else {
            continue;
        };
        match key.trim() {
            "frequency" => {
                entry.frequency_mhz = parse_u32_first(value);
                entry.channel = entry.frequency_mhz.and_then(freq_to_channel);
                entry.band = entry.frequency_mhz.and_then(band_name).map(str::to_owned);
                entry.in_use = value.contains("[in use]");
            }
            "noise" => entry.noise_dbm = parse_dbm(value),
            "channel active time" => entry.active_ms = parse_u64_first(value),
            "channel busy time" => entry.busy_ms = parse_u64_first(value),
            "channel receive time" => entry.rx_ms = parse_u64_first(value),
            "channel transmit time" => entry.tx_ms = parse_u64_first(value),
            _ => {}
        }
    }
    if let Some(entry) = current.take() {
        surveys.push(entry);
    }
    for entry in &mut surveys {
        entry.busy_percent = percent_of(entry.busy_ms, entry.active_ms);
        entry.rx_percent = percent_of(entry.rx_ms, entry.active_ms);
        entry.tx_percent = percent_of(entry.tx_ms, entry.active_ms);
    }
    surveys
}

#[derive(Default)]
struct ScanBlock {
    bssid: String,
    associated: bool,
    ssid: Option<String>,
    freq: Option<u32>,
    rssi: Option<i16>,
    last_seen_ms: Option<u64>,
    ds_channel: Option<u16>,
    width_mhz: u32,
    secondary_offset: i8,
    vht_center_channel: Option<u32>,
    privacy: bool,
    rsn: bool,
    wpa: bool,
    sae: bool,
    psk: bool,
    ht: bool,
    vht: bool,
    he: bool,
    eht: bool,
}

impl ScanBlock {
    fn finish(self) -> Option<NearbyNetwork> {
        let width = match self.width_mhz {
            40 | 80 | 160 => self.width_mhz,
            _ if self.secondary_offset != 0 => 40,
            _ => 20,
        };
        let frequency_mhz = self.freq.or_else(|| {
            self.ds_channel
                .and_then(|channel| channel_to_freq(channel, None))
        });
        let band = frequency_mhz.and_then(band_name).map(str::to_owned);
        let channel = self
            .ds_channel
            .or_else(|| frequency_mhz.and_then(freq_to_channel));
        let center_frequency_mhz = if width >= 80 {
            self.vht_center_channel
                .and_then(|center| channel_to_freq(center as u16, band.as_deref()).or(Some(center)))
        } else if width == 40 {
            frequency_mhz.map(|freq| {
                if self.secondary_offset < 0 {
                    freq.saturating_sub(10)
                } else {
                    freq.saturating_add(10)
                }
            })
        } else {
            frequency_mhz
        };
        let rssi_dbm = self.rssi.unwrap_or(-100);
        let security = if self.sae && self.psk {
            "WPA2/WPA3"
        } else if self.sae {
            "WPA3"
        } else if self.rsn {
            "WPA2"
        } else if self.wpa {
            "WPA"
        } else if self.privacy {
            "WEP"
        } else {
            "Open"
        };
        let standard = if self.eht {
            "Wi-Fi 7 (802.11be)"
        } else if self.he {
            "Wi-Fi 6 (802.11ax)"
        } else if self.vht {
            "Wi-Fi 5 (802.11ac)"
        } else if self.ht {
            "Wi-Fi 4 (802.11n)"
        } else {
            "legacy (802.11a/b/g)"
        };
        Some(NearbyNetwork {
            locally_administered: is_locally_administered_mac(&self.bssid),
            bssid: self.bssid,
            ssid: self.ssid.unwrap_or_default(),
            rssi_dbm,
            signal_percent: signal_percent(rssi_dbm),
            channel,
            frequency_mhz,
            band,
            width_mhz: width,
            center_frequency_mhz,
            security: security.to_owned(),
            standard: Some(standard.to_owned()),
            last_seen_ms: self.last_seen_ms,
            associated: self.associated,
            ..NearbyNetwork::default()
        })
    }
}

fn parse_last_seen_ms(value: &str, uptime_seconds: Option<f64>) -> Option<u64> {
    let value = value.trim();
    let number = parse_leading_number(value)?;
    if value.contains("[boottime]") {
        let uptime = uptime_seconds?;
        return Some(((uptime - number).max(0.0) * 1000.0).round() as u64);
    }
    if value.contains("ms") {
        Some(number.max(0.0).round() as u64)
    } else if value.contains('s') {
        Some((number.max(0.0) * 1000.0).round() as u64)
    } else {
        None
    }
}

fn is_mac_like(token: &str) -> bool {
    token.len() == 17
        && token
            .char_indices()
            .all(|(index, character)| match index % 3 {
                2 => character == ':',
                _ => character.is_ascii_hexdigit(),
            })
}

fn parse_scan_dump(text: &str, uptime_seconds: Option<f64>) -> Vec<NearbyNetwork> {
    let mut networks = Vec::new();
    let mut current: Option<ScanBlock> = None;
    for line in text.lines() {
        let line = line.trim();
        if let Some(rest) = line.strip_prefix("BSS ") {
            let token = rest.split(['(', ' ']).next().unwrap_or_default();
            if is_mac_like(token) {
                if let Some(block) = current.take() {
                    if let Some(network) = block.finish() {
                        networks.push(network);
                    }
                }
                current = Some(ScanBlock {
                    bssid: token.to_ascii_lowercase(),
                    associated: rest.contains("-- associated"),
                    ..ScanBlock::default()
                });
                continue;
            }
        }
        let Some(block) = current.as_mut() else {
            continue;
        };
        if line.starts_with("freq:") {
            block.freq = parse_u32_first(line.trim_start_matches("freq:"));
        } else if line.starts_with("signal:") {
            block.rssi = parse_f64_first(line.trim_start_matches("signal:"))
                .map(|value| value.round() as i16);
        } else if let Some(value) = line.strip_prefix("last seen:") {
            block.last_seen_ms = parse_last_seen_ms(value, uptime_seconds);
        } else if line.starts_with("capability:") && line.contains("Privacy") {
            block.privacy = true;
        } else if let Some(value) = line.strip_prefix("SSID:") {
            if block.ssid.is_none() {
                block.ssid = Some(value.trim().to_owned());
            }
        } else if line.starts_with("DS Parameter set:") {
            block.ds_channel = value_after_label(line, "channel")
                .and_then(parse_u32_first)
                .and_then(|value| u16::try_from(value).ok());
        } else if line.starts_with("RSN:") {
            block.rsn = true;
        } else if line.starts_with("WPA:") {
            block.wpa = true;
        } else if starts_with_ascii_ignore_case(line, "HT capabilities:")
            || starts_with_ascii_ignore_case(line, "HT operation:")
        {
            block.ht = true;
        } else if starts_with_ascii_ignore_case(line, "VHT capabilities:")
            || starts_with_ascii_ignore_case(line, "VHT operation:")
        {
            block.vht = true;
        } else if starts_with_ascii_ignore_case(line, "HE capabilities:")
            || starts_with_ascii_ignore_case(line, "HE operation:")
        {
            block.he = true;
        } else if starts_with_ascii_ignore_case(line, "EHT capabilities:")
            || starts_with_ascii_ignore_case(line, "EHT operation:")
        {
            block.eht = true;
        } else if let Some(value) = value_after_label(line, "Authentication suites:") {
            let lower = value.to_ascii_lowercase();
            if lower.contains("sae") {
                block.sae = true;
            }
            if lower.contains("psk") {
                block.psk = true;
            }
        } else if let Some(value) = value_after_label(line, "secondary channel offset:") {
            let lower = value.to_ascii_lowercase();
            if lower.contains("above") {
                block.secondary_offset = 1;
            } else if lower.contains("below") {
                block.secondary_offset = -1;
            }
        } else if let Some(value) = value_after_label(line, "channel width:") {
            let width = value.split('(').nth(1).and_then(parse_u32_first);
            if let Some(width) = width {
                if matches!(width, 40 | 80 | 160) {
                    block.width_mhz = width;
                }
            }
        } else if let Some(value) = value_after_label(line, "center freq segment 1:") {
            block.vht_center_channel = parse_u32_first(value);
        }
    }
    if let Some(block) = current.take() {
        if let Some(network) = block.finish() {
            networks.push(network);
        }
    }
    networks
}

fn split_terse_fields(line: &str) -> Vec<String> {
    let mut fields = Vec::new();
    let mut field = String::new();
    let mut characters = line.chars();
    while let Some(character) = characters.next() {
        if character == '\\' {
            if let Some(next) = characters.next() {
                field.push(next);
            }
        } else if character == ':' {
            fields.push(std::mem::take(&mut field));
        } else {
            field.push(character);
        }
    }
    fields.push(field);
    fields
}

fn parse_nmcli_wifi_list(text: &str) -> Vec<NearbyNetwork> {
    text.lines()
        .filter_map(|line| {
            let fields = split_terse_fields(line);
            if fields.len() < 8 {
                return None;
            }
            let bssid = fields[1].trim().to_ascii_lowercase();
            if bssid.is_empty() {
                return None;
            }
            let signal = fields[3].trim().parse::<u8>().unwrap_or(0).min(100);
            let channel = parse_channel(fields[4].trim());
            let freq = parse_u32_first(&fields[5]);
            let channel = channel.or_else(|| freq.and_then(freq_to_channel));
            let frequency_mhz =
                freq.or_else(|| channel.and_then(|value| channel_to_freq(value, None)));
            let channel = channel.or_else(|| frequency_mhz.and_then(freq_to_channel))?;
            let band = frequency_mhz.and_then(band_name).map(str::to_owned);
            let rssi_dbm = signal_percent_to_rssi(signal);
            let mut security = fields[7].trim().to_owned();
            if security == "--" {
                security.clear();
            }
            if security.is_empty() {
                security = "Open".to_owned();
            }
            Some(NearbyNetwork {
                locally_administered: is_locally_administered_mac(&bssid),
                bssid,
                ssid: fields[2].trim().to_owned(),
                rssi_dbm,
                signal_percent: signal,
                channel: Some(channel),
                frequency_mhz,
                band,
                width_mhz: 20,
                center_frequency_mhz: frequency_mhz,
                security,
                associated: matches!(fields[0].trim(), "*" | "yes"),
                ..NearbyNetwork::default()
            })
        })
        .collect()
}

fn signal_percent_to_rssi(signal: u8) -> i16 {
    // Inverse of `signal_percent` clamped to the mapped -50..=-100 dBm scale.
    -100 + (i16::from(signal.min(100)) / 2)
}

async fn cached_nmcli_networks() -> Option<String> {
    run(&[
        "-t",
        "-f",
        "IN-USE,BSSID,SSID,SIGNAL,CHAN,FREQ,RATE,SECURITY",
        "device",
        "wifi",
        "list",
        "--rescan",
        "no",
    ])
    .await
    .ok()
}

fn sort_and_dedup_networks(networks: &mut Vec<NearbyNetwork>) {
    networks.sort_by(|left, right| {
        right
            .rssi_dbm
            .cmp(&left.rssi_dbm)
            .then_with(|| left.bssid.cmp(&right.bssid))
    });
    let mut merged: Vec<NearbyNetwork> = Vec::with_capacity(networks.len());
    for network in networks.drain(..) {
        if let Some(existing) = merged
            .iter_mut()
            .find(|existing| existing.bssid == network.bssid)
        {
            // The sort keeps the strongest sample first; fold in flags and
            // metadata that only the duplicate sample carried.
            existing.associated |= network.associated;
            if existing.ssid.is_empty() && !network.ssid.is_empty() {
                existing.ssid = network.ssid;
            }
            if existing.standard.is_none() {
                existing.standard = network.standard;
            }
            if existing.last_seen_ms.is_none() {
                existing.last_seen_ms = network.last_seen_ms;
            }
            if existing.security == "Open" && network.security != "Open" {
                existing.security = network.security;
            }
        } else {
            merged.push(network);
        }
    }
    *networks = merged;
}

struct ActiveChannel {
    channel: u16,
    frequency_mhz: u32,
    center_frequency_mhz: u32,
    band: String,
    width_mhz: u32,
}

fn make_active_channel(
    channel: Option<u16>,
    frequency_mhz: Option<u32>,
    width_mhz: Option<u32>,
    center_frequency_mhz: Option<u32>,
) -> Option<ActiveChannel> {
    let frequency_mhz =
        frequency_mhz.or_else(|| channel.and_then(|value| channel_to_freq(value, None)))?;
    let band = band_name(frequency_mhz)?;
    let channel = channel.or_else(|| freq_to_channel(frequency_mhz))?;
    Some(ActiveChannel {
        channel,
        frequency_mhz,
        center_frequency_mhz: center_frequency_mhz.unwrap_or(frequency_mhz),
        band: band.to_owned(),
        width_mhz: width_mhz.unwrap_or(20).max(20),
    })
}

fn active_channel(uplink: Option<&WifiLink>, radios: &[RadioInfo]) -> Option<ActiveChannel> {
    if let Some(link) = uplink {
        if let Some(active) = make_active_channel(
            link.channel,
            link.frequency_mhz,
            link.width_mhz,
            link.center_frequency_mhz,
        ) {
            return Some(active);
        }
    }
    let ordered = radios
        .iter()
        .filter(|radio| radio.mode == "access-point")
        .chain(radios.iter().filter(|radio| radio.mode != "access-point"));
    for radio in ordered {
        if let Some(active) = make_active_channel(
            radio.channel,
            radio.frequency_mhz,
            radio.width_mhz,
            radio.center_frequency_mhz,
        ) {
            return Some(active);
        }
    }
    None
}

fn select_survey<'a>(
    surveys: &'a [ChannelSurvey],
    active: &ActiveChannel,
) -> Option<&'a ChannelSurvey> {
    surveys
        .iter()
        .find(|entry| entry.frequency_mhz == Some(active.frequency_mhz) && entry.in_use)
        .or_else(|| {
            surveys
                .iter()
                .find(|entry| entry.frequency_mhz == Some(active.frequency_mhz))
        })
        .or_else(|| surveys.iter().find(|entry| entry.in_use))
}

fn own_bssids(uplink: Option<&WifiLink>, radios: &[RadioInfo]) -> Vec<String> {
    let mut ids = Vec::new();
    if let Some(bssid) = uplink.and_then(|link| link.bssid.as_ref()) {
        ids.push(bssid.to_ascii_lowercase());
    }
    for radio in radios {
        if let Some(mac) = &radio.mac {
            let mac = mac.to_ascii_lowercase();
            if !mac.is_empty() && !ids.contains(&mac) {
                ids.push(mac);
            }
        }
    }
    ids
}

fn is_own_network(network: &NearbyNetwork, own_bssids: &[String]) -> bool {
    network.associated
        || own_bssids
            .iter()
            .any(|bssid| bssid.eq_ignore_ascii_case(&network.bssid))
}

fn network_frequency(network: &NearbyNetwork) -> Option<u32> {
    network.frequency_mhz.or_else(|| {
        network
            .channel
            .and_then(|channel| channel_to_freq(channel, network.band.as_deref()))
    })
}

fn network_center_frequency(network: &NearbyNetwork) -> Option<u32> {
    if network.width_mhz > 20 {
        network
            .center_frequency_mhz
            .or_else(|| network_frequency(network))
    } else {
        network.frequency_mhz.or(network.center_frequency_mhz)
    }
}

fn overlap_fraction(freq_a: u32, width_a: u32, freq_b: u32, width_b: u32) -> f32 {
    if width_a == 0 || width_b == 0 {
        return 0.0;
    }
    let half_a = width_a as f32 / 2.0;
    let half_b = width_b as f32 / 2.0;
    let left = (freq_a as f32 - half_a).max(freq_b as f32 - half_b);
    let right = (freq_a as f32 + half_a).min(freq_b as f32 + half_b);
    ((right - left).max(0.0) / width_a as f32).clamp(0.0, 1.0)
}

fn annotate_nearby(
    nearby: &mut [NearbyNetwork],
    active: Option<&ActiveChannel>,
    active_width: u32,
    own_bssids: &[String],
) {
    let Some(active) = active else {
        for network in nearby {
            if is_own_network(network, own_bssids) {
                network.associated = true;
            }
        }
        return;
    };
    for network in nearby {
        if is_own_network(network, own_bssids) {
            network.associated = true;
        }
        network.same_channel = network.channel == Some(active.channel);
        let Some(frequency) = network_center_frequency(network) else {
            continue;
        };
        let fraction = overlap_fraction(
            active.center_frequency_mhz,
            active_width,
            frequency,
            network.width_mhz.max(20),
        );
        network.overlap_percent = Some((fraction * 100.0).clamp(0.0, 100.0));
        network.adjacent_channel = fraction > 0.0 && !network.same_channel;
    }
}

fn dominant_band(nearby: &[NearbyNetwork]) -> Option<String> {
    let mut counts: HashMap<&'static str, usize> = HashMap::new();
    for network in nearby {
        if let Some(frequency) = network_frequency(network) {
            if let Some(band) = band_name(frequency) {
                *counts.entry(band).or_default() += 1;
            }
        }
    }
    counts
        .into_iter()
        .max_by_key(|(band, count)| (*count, *band))
        .map(|(band, _)| band.to_owned())
}

fn dbm_to_percent(dbm: f64) -> u8 {
    // -100 dBm is the weak end of the scale; -30 dBm saturates the bar.
    (((dbm + 100.0) / 70.0) * 100.0).clamp(0.0, 100.0).round() as u8
}

fn combined_dbm(terms: impl Iterator<Item = (i16, f32)>) -> Option<f64> {
    let power: f64 = terms
        .filter(|(_, weight)| *weight > 0.0)
        .map(|(rssi_dbm, weight)| 10f64.powf(f64::from(rssi_dbm) / 10.0) * f64::from(weight))
        .sum();
    (power > 0.0).then(|| 10.0 * power.log10())
}

fn recommend_channel(
    band: Option<&str>,
    active: Option<&ActiveChannel>,
    nearby: &[NearbyNetwork],
    own_bssids: &[String],
    scan_available: bool,
) -> Option<u16> {
    if !scan_available {
        return None;
    }
    let active = active?;
    let band_str = band.unwrap_or("2.4 GHz");
    let candidates: Vec<u16> = if band_str == "2.4 GHz" {
        vec![1, 6, 11]
    } else if band_str == "5 GHz" {
        // Non-DFS channels only; recommending a radar channel would not be
        // actionable on the stock radio without a DFS-capable hostapd.
        vec![36, 40, 44, 48, 149, 153, 157, 161, 165]
    } else {
        let mut present: Vec<u16> = nearby
            .iter()
            .filter_map(|network| network.channel)
            .collect();
        present.push(active.channel);
        present.sort_unstable();
        present.dedup();
        present
    };
    let mut best: Option<(u16, u8, bool)> = None;
    for channel in candidates {
        let Some(frequency) = channel_to_freq(channel, Some(band_str)) else {
            continue;
        };
        let mut other_terms = Vec::new();
        for network in nearby {
            if is_own_network(network, own_bssids) {
                continue;
            }
            let Some(network_freq) = network_center_frequency(network) else {
                continue;
            };
            let fraction = overlap_fraction(frequency, 20, network_freq, network.width_mhz.max(20));
            if fraction > 0.0 {
                other_terms.push((network.rssi_dbm, fraction));
            }
        }
        let score = combined_dbm(other_terms.into_iter())
            .map(dbm_to_percent)
            .unwrap_or(0);
        let current = active.channel == channel;
        let better = match best {
            None => true,
            Some((_, best_score, best_current)) => {
                score < best_score || (score == best_score && current && !best_current)
            }
        };
        if better {
            best = Some((channel, score, current));
        }
    }
    best.map(|(channel, _, _)| channel)
}

fn summarize_interference(
    active: &ActiveChannel,
    active_width: u32,
    nearby: &[NearbyNetwork],
    survey: Option<&ChannelSurvey>,
    own_bssids: &[String],
    scan_available: bool,
) -> InterferenceSummary {
    let mut same_channel_count = 0u32;
    let mut adjacent_channel_count = 0u32;
    let mut overlapping_count = 0u32;
    let mut strongest_interferer_dbm = None;
    let mut terms = Vec::new();
    for network in nearby {
        if is_own_network(network, own_bssids) {
            continue;
        }
        let Some(frequency) = network_frequency(network) else {
            continue;
        };
        let fraction = overlap_fraction(
            active.center_frequency_mhz,
            active_width,
            network_center_frequency(network).unwrap_or(frequency),
            network.width_mhz.max(20),
        );
        if network.channel == Some(active.channel) {
            same_channel_count += 1;
        }
        if fraction > 0.0 {
            overlapping_count += 1;
            if network.channel != Some(active.channel) {
                adjacent_channel_count += 1;
            }
            terms.push((network.rssi_dbm, fraction));
            strongest_interferer_dbm = Some(match strongest_interferer_dbm {
                Some(current) if current >= network.rssi_dbm => current,
                _ => network.rssi_dbm,
            });
        }
    }
    let interference_percent = if scan_available {
        Some(
            combined_dbm(terms.into_iter())
                .map(dbm_to_percent)
                .unwrap_or(0),
        )
    } else {
        None
    };
    InterferenceSummary {
        channel: active.channel,
        frequency_mhz: active.frequency_mhz,
        band: active.band.clone(),
        width_mhz: active_width,
        same_channel_count,
        adjacent_channel_count,
        overlapping_count,
        strongest_interferer_dbm,
        noise_dbm: survey.and_then(|entry| entry.noise_dbm),
        busy_percent: survey.and_then(|entry| entry.busy_percent),
        rx_percent: survey.and_then(|entry| entry.rx_percent),
        tx_percent: survey.and_then(|entry| entry.tx_percent),
        interference_percent,
        quality: "unknown".to_owned(),
        recommended_channel: None,
        scan_available,
    }
}

fn relevant_signal(uplink: Option<&WifiLink>, stations: &[StationStats]) -> Option<i16> {
    if let Some(rssi) = uplink.and_then(|link| link.rssi_dbm) {
        return Some(rssi);
    }
    stations
        .iter()
        .filter(|station| station.role == "client")
        .filter_map(|station| station.signal_dbm)
        .min()
}

fn quality(
    signal_dbm: Option<i16>,
    busy_percent: Option<f32>,
    noise_dbm: Option<i16>,
    interference_percent: Option<u8>,
) -> String {
    let mut rank = 0u8;
    if let Some(rssi) = signal_dbm {
        if rssi <= -80 {
            rank = rank.max(2);
        } else if rssi <= -70 {
            rank = rank.max(1);
        }
    }
    if let Some(busy) = busy_percent {
        if busy >= 70.0 {
            rank = rank.max(2);
        } else if busy >= 45.0 {
            rank = rank.max(1);
        }
    }
    if let Some(noise) = noise_dbm {
        if noise >= -75 {
            rank = rank.max(2);
        } else if noise >= -85 {
            rank = rank.max(1);
        }
    }
    if let Some(interference) = interference_percent {
        if interference >= 60 {
            rank = rank.max(2);
        } else if interference >= 30 {
            rank = rank.max(1);
        }
    }
    match rank {
        0 => "good",
        1 => "fair",
        _ => "poor",
    }
    .to_owned()
}

fn push_issue(issues: &mut Vec<WifiIssue>, code: &str, severity: &str, message: String) {
    issues.push(WifiIssue {
        code: code.to_owned(),
        severity: severity.to_owned(),
        message,
    });
}

#[allow(clippy::too_many_arguments)]
fn build_issues(
    uplink: Option<&WifiLink>,
    stations: &[StationStats],
    radios: &[RadioInfo],
    traffic: &[InterfaceTraffic],
    nearby: &[NearbyNetwork],
    interference: Option<&InterferenceSummary>,
    scan_available: bool,
    bluetooth_available: bool,
) -> Vec<WifiIssue> {
    let mut issues = Vec::new();
    if let Some(summary) = interference {
        if let Some(signal) = relevant_signal(uplink, stations) {
            if signal <= -80 {
                push_issue(
                    &mut issues,
                    "weak_signal",
                    "bad",
                    format!("link signal {signal} dBm is very weak"),
                );
            } else if signal <= -70 {
                push_issue(
                    &mut issues,
                    "weak_signal",
                    "warn",
                    format!("link signal {signal} dBm is weak"),
                );
            }
        }
        if let Some(busy) = summary.busy_percent {
            if busy >= 70.0 {
                push_issue(
                    &mut issues,
                    "channel_busy",
                    "bad",
                    format!("channel {} busy {busy:.0}% of the time", summary.channel),
                );
            } else if busy >= 45.0 {
                push_issue(
                    &mut issues,
                    "channel_busy",
                    "warn",
                    format!("channel {} busy {busy:.0}% of the time", summary.channel),
                );
            }
        }
        if let Some(noise) = summary.noise_dbm {
            if noise >= -75 {
                push_issue(
                    &mut issues,
                    "high_noise",
                    "bad",
                    format!("noise floor {noise} dBm is high"),
                );
            } else if noise >= -85 {
                push_issue(
                    &mut issues,
                    "high_noise",
                    "warn",
                    format!("noise floor {noise} dBm is elevated"),
                );
            }
        }
        if let Some(interference) = summary.interference_percent {
            let strongest = summary
                .strongest_interferer_dbm
                .map(|dbm| format!(", strongest {dbm} dBm"))
                .unwrap_or_default();
            if interference >= 60 {
                push_issue(
                    &mut issues,
                    "channel_interference",
                    "bad",
                    format!(
                        "estimated interference {interference}% from {} overlapping AP(s){strongest}",
                        summary.overlapping_count
                    ),
                );
            } else if interference >= 30 {
                push_issue(
                    &mut issues,
                    "channel_interference",
                    "warn",
                    format!(
                        "estimated interference {interference}% from {} overlapping AP(s){strongest}",
                        summary.overlapping_count
                    ),
                );
            }
            if summary.same_channel_count > 0 {
                push_issue(
                    &mut issues,
                    "co_channel",
                    "info",
                    format!(
                        "{} other AP(s) share channel {}{}",
                        summary.same_channel_count, summary.channel, strongest
                    ),
                );
            }
        }
        if let Some(recommended) = summary.recommended_channel {
            if recommended != summary.channel {
                push_issue(
                    &mut issues,
                    "channel_recommendation",
                    "info",
                    format!(
                        "less congested {} channel estimate: {recommended} (current {})",
                        summary.band, summary.channel
                    ),
                );
            }
        }
    }
    if let Some(link) = uplink {
        if let (Some(retries), Some(packets)) = (link.tx_retries, link.tx_packets) {
            if packets > 0 {
                let ratio = retries as f64 / packets as f64;
                if ratio >= 0.35 {
                    push_issue(
                        &mut issues,
                        "tx_retries",
                        "bad",
                        format!(
                            "uplink TX retries {retries} ({:.0}% of {packets} packets)",
                            ratio * 100.0
                        ),
                    );
                } else if ratio >= 0.15 {
                    push_issue(
                        &mut issues,
                        "tx_retries",
                        "warn",
                        format!(
                            "uplink TX retries {retries} ({:.0}% of {packets} packets)",
                            ratio * 100.0
                        ),
                    );
                }
            }
        }
        if let (Some(failed), Some(packets)) = (link.tx_failed, link.tx_packets) {
            if failed > 0 && packets > 0 {
                let ratio = failed as f64 / packets as f64;
                let severity = if ratio >= 0.1 { "bad" } else { "warn" };
                push_issue(
                    &mut issues,
                    "tx_failed",
                    severity,
                    format!(
                        "uplink TX failures {failed} ({:.1}% of {packets} packets)",
                        ratio * 100.0
                    ),
                );
            }
        }
    }
    let weak_clients: Vec<i16> = stations
        .iter()
        .filter(|station| {
            station.role == "client" && station.signal_dbm.is_some_and(|dbm| dbm <= -75)
        })
        .filter_map(|station| station.signal_dbm)
        .collect();
    if !weak_clients.is_empty() {
        let weakest = weak_clients.iter().min().copied().unwrap_or_default();
        let severity = if weakest <= -85 { "bad" } else { "warn" };
        push_issue(
            &mut issues,
            "weak_client",
            severity,
            format!(
                "{} AP client(s) at or below -75 dBm (weakest {weakest} dBm)",
                weak_clients.len()
            ),
        );
    }
    if let Some(radio) = radios.iter().find(|radio| radio.power_save == Some(true)) {
        push_issue(
            &mut issues,
            "power_save",
            "warn",
            format!(
                "Wi-Fi power save is on for {} (adds latency spikes)",
                radio.interface
            ),
        );
    }
    let rx_errors: u64 = traffic.iter().map(|entry| entry.counters.rx_errors).sum();
    let tx_errors: u64 = traffic.iter().map(|entry| entry.counters.tx_errors).sum();
    if rx_errors + tx_errors > 0 {
        push_issue(
            &mut issues,
            "interface_errors",
            "warn",
            format!(
                "interface counters show {} RX and {} TX errors",
                rx_errors, tx_errors
            ),
        );
    }
    let dropped: u64 = traffic
        .iter()
        .map(|entry| entry.counters.rx_dropped + entry.counters.tx_dropped)
        .sum();
    if dropped > 0 {
        push_issue(
            &mut issues,
            "interface_dropped",
            "info",
            format!("interface counters show {dropped} dropped packet(s)"),
        );
    }
    if !scan_available {
        push_issue(
            &mut issues,
            "scan_unavailable",
            "info",
            "nearby scan cache is empty; run Scan to list nearby networks".to_owned(),
        );
    } else if nearby.is_empty() {
        push_issue(
            &mut issues,
            "no_neighbors",
            "info",
            "no nearby access points reported in the cached scan".to_owned(),
        );
    }
    if !bluetooth_available {
        push_issue(
            &mut issues,
            "bluetooth_unavailable",
            "info",
            "Bluetooth radio is unavailable; 2.4 GHz Bluetooth devices cannot be listed".to_owned(),
        );
    }
    if issues.is_empty() {
        push_issue(
            &mut issues,
            "ok",
            "info",
            "no significant Wi-Fi problems detected".to_owned(),
        );
    }
    issues
}

async fn counter(directory: &str, name: &str) -> Option<u64> {
    tokio::fs::read_to_string(format!("{directory}/{name}"))
        .await
        .ok()?
        .trim()
        .parse()
        .ok()
}

async fn read_traffic(interface: &str) -> Option<(String, TrafficCounters)> {
    let directory = format!("/sys/class/net/{interface}/statistics");
    let (rx_bytes, tx_bytes, rx_packets, tx_packets, rx_errors, tx_errors, rx_dropped, tx_dropped) = tokio::join!(
        counter(&directory, "rx_bytes"),
        counter(&directory, "tx_bytes"),
        counter(&directory, "rx_packets"),
        counter(&directory, "tx_packets"),
        counter(&directory, "rx_errors"),
        counter(&directory, "tx_errors"),
        counter(&directory, "rx_dropped"),
        counter(&directory, "tx_dropped"),
    );
    let rx_bytes = rx_bytes?;
    let tx_bytes = tx_bytes?;
    Some((
        interface.to_owned(),
        TrafficCounters {
            rx_bytes,
            tx_bytes,
            rx_packets: rx_packets.unwrap_or(0),
            tx_packets: tx_packets.unwrap_or(0),
            rx_errors: rx_errors.unwrap_or(0),
            tx_errors: tx_errors.unwrap_or(0),
            rx_dropped: rx_dropped.unwrap_or(0),
            tx_dropped: tx_dropped.unwrap_or(0),
        },
    ))
}

async fn collect_traffic() -> Vec<(String, TrafficCounters)> {
    let entries = tokio::join!(
        read_traffic(DIAGNOSTIC_INTERFACES[0]),
        read_traffic(DIAGNOSTIC_INTERFACES[1]),
        read_traffic(DIAGNOSTIC_INTERFACES[2]),
    );
    [entries.0, entries.1, entries.2]
        .into_iter()
        .flatten()
        .collect()
}

fn apply_traffic_rates(
    previous: &Mutex<HashMap<String, (Instant, TrafficCounters)>>,
    samples: Vec<(String, TrafficCounters)>,
) -> Vec<InterfaceTraffic> {
    let now = Instant::now();
    let mut guard = previous
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    let mut traffic = Vec::with_capacity(samples.len());
    for (interface, counters) in samples {
        let mut entry = InterfaceTraffic {
            interface: interface.clone(),
            counters: counters.clone(),
            ..InterfaceTraffic::default()
        };
        if let Some((sampled_at, old)) = guard.get(&interface) {
            let seconds = now.saturating_duration_since(*sampled_at).as_secs_f64();
            if seconds >= MIN_RATE_INTERVAL_S
                && counters.rx_bytes >= old.rx_bytes
                && counters.tx_bytes >= old.tx_bytes
            {
                entry.rx_bytes_per_sec = Some((counters.rx_bytes - old.rx_bytes) as f64 / seconds);
                entry.tx_bytes_per_sec = Some((counters.tx_bytes - old.tx_bytes) as f64 / seconds);
                entry.rx_packets_per_sec =
                    Some(counters.rx_packets.saturating_sub(old.rx_packets) as f64 / seconds);
                entry.tx_packets_per_sec =
                    Some(counters.tx_packets.saturating_sub(old.tx_packets) as f64 / seconds);
                entry.sample_seconds = Some(seconds);
            }
        }
        guard.insert(interface, (now, counters));
        traffic.push(entry);
    }
    traffic
}

fn apply_station_rates(
    previous: &Mutex<HashMap<String, (Instant, StationCounters)>>,
    stations: &mut [StationStats],
) {
    let now = Instant::now();
    let mut guard = previous
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    let mut next = HashMap::with_capacity(stations.len());
    for station in stations.iter_mut() {
        let key = format!("{}|{}", station.interface, station.mac);
        let counters = StationCounters {
            rx_bytes: station.rx_bytes,
            tx_bytes: station.tx_bytes,
            rx_packets: station.rx_packets,
            tx_packets: station.tx_packets,
        };
        if let Some((sampled_at, old)) = guard.get(&key) {
            let seconds = now.saturating_duration_since(*sampled_at).as_secs_f64();
            if seconds >= MIN_RATE_INTERVAL_S {
                station.rx_bytes_per_sec = delta_rate(counters.rx_bytes, old.rx_bytes, seconds);
                station.tx_bytes_per_sec = delta_rate(counters.tx_bytes, old.tx_bytes, seconds);
                station.rx_packets_per_sec =
                    delta_rate(counters.rx_packets, old.rx_packets, seconds);
                station.tx_packets_per_sec =
                    delta_rate(counters.tx_packets, old.tx_packets, seconds);
                if station.rx_bytes_per_sec.is_some()
                    || station.tx_bytes_per_sec.is_some()
                    || station.rx_packets_per_sec.is_some()
                    || station.tx_packets_per_sec.is_some()
                {
                    station.sample_seconds = Some(seconds);
                }
            }
        }
        next.insert(key, (now, counters));
    }
    *guard = next;
}

fn delta_rate(current: Option<u64>, previous: Option<u64>, seconds: f64) -> Option<f64> {
    if seconds <= 0.0 {
        return None;
    }
    let delta = current?.checked_sub(previous?)?;
    Some(delta as f64 / seconds)
}

fn band_name(frequency_mhz: u32) -> Option<&'static str> {
    match frequency_mhz {
        2400..=2500 => Some("2.4 GHz"),
        4900..=5900 => Some("5 GHz"),
        5925..=7125 => Some("6 GHz"),
        _ => None,
    }
}

fn freq_to_channel(frequency_mhz: u32) -> Option<u16> {
    match frequency_mhz {
        2400..=2500 => {
            if frequency_mhz == 2484 {
                Some(14)
            } else if (2407..=2472).contains(&frequency_mhz) {
                u16::try_from((frequency_mhz - 2407) / 5).ok()
            } else {
                None
            }
        }
        4900..=5900 => u16::try_from((frequency_mhz - 5000) / 5).ok(),
        5925..=7125 => u16::try_from((frequency_mhz - 5950) / 5).ok(),
        _ => None,
    }
}

fn channel_to_freq(channel: u16, band: Option<&str>) -> Option<u32> {
    match band {
        Some("5 GHz") => Some(5000 + u32::from(channel) * 5),
        Some("6 GHz") => Some(5950 + u32::from(channel) * 5),
        Some("2.4 GHz") | None => match channel {
            1..=13 => Some(2407 + u32::from(channel) * 5),
            14 => Some(2484),
            36..=177 => Some(5000 + u32::from(channel) * 5),
            _ => None,
        },
        _ => None,
    }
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

    #[test]
    fn iw_info_parses_width_center_power_and_identity() {
        let info = parse_iw_info(
            "Interface wlan0\n\taddr AA:BB:CC:DD:EE:FF\n\tssid Home\n\ttype AP\n\
             \tchannel 36 (5180 MHz), width: 80 MHz, center1: 5210 MHz\n\
             \ttxpower 31.00 dBm\n",
        );
        assert_eq!(info.channel, Some(36));
        assert_eq!(info.frequency_mhz, Some(5180));
        assert_eq!(info.width_mhz, Some(80));
        assert_eq!(info.center_frequency_mhz, Some(5210));
        assert_eq!(info.mac.as_deref(), Some("aa:bb:cc:dd:ee:ff"));
        assert_eq!(info.ssid.as_deref(), Some("Home"));
        assert_eq!(info.mode.as_deref(), Some("AP"));
        assert_eq!(info.tx_power_dbm, Some(31.0));
        assert_eq!(normalize_mode(info.mode.as_deref()), "access-point");
        assert_eq!(parse_power_save("Power save: off\n"), Some(false));
        assert_eq!(parse_power_save("Power save: on\n"), Some(true));
        assert_eq!(parse_power_save("garbage\n"), None);
    }

    #[test]
    fn iw_link_reports_channel_signal_bitrates_and_counters() {
        let link = parse_iw_link(
            "Connected to AA:BB:CC:DD:EE:FF (on wlan0)\n\
             \tSSID: Home\n\tfreq: 2437\n\
             \tRX: 123456 bytes (789 packets)\n\tTX: 654321 bytes (321 packets)\n\
             \tsignal: -56 dBm\n\
             \trx bitrate: 72.2 MBit/s VHT-MCS 7 20MHz VHT-NSS 1\n\
             \ttx bitrate: 144.4 MBit/s VHT-MCS 7 20MHz short GI VHT-NSS 2\n",
        )
        .unwrap();
        assert_eq!(link.bssid.as_deref(), Some("aa:bb:cc:dd:ee:ff"));
        assert_eq!(link.ssid.as_deref(), Some("Home"));
        assert_eq!(link.channel, Some(6));
        assert_eq!(link.frequency_mhz, Some(2437));
        assert_eq!(link.band.as_deref(), Some("2.4 GHz"));
        assert_eq!(link.rssi_dbm, Some(-56));
        assert_eq!(link.signal_percent, Some(88));
        assert_eq!(link.rx_bitrate_mbps, Some(72.2));
        assert_eq!(
            link.rx_bitrate_detail.as_deref(),
            Some("VHT-MCS 7 20MHz VHT-NSS 1")
        );
        assert_eq!(link.tx_bitrate_mbps, Some(144.4));
        assert_eq!(link.rx_bytes, Some(123_456));
        assert_eq!(link.rx_packets, Some(789));
        assert_eq!(link.tx_bytes, Some(654_321));
        assert_eq!(link.tx_packets, Some(321));
        assert!(parse_iw_link("Not connected.\n").is_none());
    }

    #[test]
    fn station_stats_carry_bytes_retries_and_throughput() {
        let stations = parse_station_stats(
            "Station AA:BB:CC:DD:EE:01 (on uap0)\n\
             \tinactive time:\t120 ms\n\trx bytes:\t1000\n\trx packets:\t10\n\
             \ttx bytes:\t2000\n\ttx packets:\t20\n\ttx retries:\t3\n\ttx failed:\t1\n\
             \trx drop misc:\t2\n\tsignal:  \t-47 [-52, -48] dBm\n\
             \tsignal avg:\t-49 dBm\n\
             \ttx bitrate:\t65.0 MBit/s VHT-MCS 6 20MHz VHT-NSS 1\n\
             \trx bitrate:\t72.2 MBit/s VHT-MCS 7 20MHz VHT-NSS 1\n\
             \texpected throughput:\t45.2Mbps\n\tconnected time:\t100 seconds\n",
            "uap0",
            "client",
        );
        assert_eq!(stations.len(), 1);
        let station = &stations[0];
        assert_eq!(station.mac, "aa:bb:cc:dd:ee:01");
        assert_eq!(station.role, "client");
        assert_eq!(station.signal_dbm, Some(-47));
        assert_eq!(station.signal_avg_dbm, Some(-49));
        assert_eq!(station.rx_bytes, Some(1000));
        assert_eq!(station.tx_packets, Some(20));
        assert_eq!(station.tx_retries, Some(3));
        assert_eq!(station.tx_failed, Some(1));
        assert_eq!(station.rx_drop_misc, Some(2));
        assert_eq!(station.expected_throughput_mbps, Some(45.2));
        assert_eq!(station.connected_seconds, Some(100));
        assert_eq!(station.inactive_ms, Some(120));
        assert_eq!(station.tx_bitrate_mbps, Some(65.0));
        assert_eq!(station.rx_bitrate_mbps, Some(72.2));
    }

    #[test]
    fn survey_dump_yields_busy_and_noise_per_channel() {
        let surveys = parse_survey_dump(
            "Survey data from wlan0\n\
             \tfrequency:\t\t\t5180 MHz [in use]\n\
             \tnoise:\t\t\t\t-95 dBm\n\
             \tchannel active time:\t\t1000 ms\n\
             \tchannel busy time:\t\t250 ms\n\
             \tchannel receive time:\t\t150 ms\n\
             \tchannel transmit time:\t\t100 ms\n\
             Survey data from wlan0\n\
             \tfrequency:\t\t\t2412 MHz\n",
            "wlan0",
        );
        assert_eq!(surveys.len(), 2);
        assert!(surveys[0].in_use);
        assert_eq!(surveys[0].channel, Some(36));
        assert_eq!(surveys[0].band.as_deref(), Some("5 GHz"));
        assert_eq!(surveys[0].noise_dbm, Some(-95));
        assert_eq!(surveys[0].busy_percent, Some(25.0));
        assert_eq!(surveys[0].rx_percent, Some(15.0));
        assert_eq!(surveys[0].tx_percent, Some(10.0));
        assert!(!surveys[1].in_use);
        assert_eq!(surveys[1].channel, Some(1));
    }

    #[test]
    fn scan_dump_parses_widths_security_hidden_ssid_and_associated_flag() {
        let networks = parse_scan_dump(
            "BSS aa:bb:cc:dd:ee:ff(on wlan0) -- associated\n\
             \tlast seen: 0.000s [boottime]\n\tfreq: 2437\n\tsignal: -45.00 dBm\n\
             \tcapability: ESS Privacy ShortSlotTime (0x0411)\n\
             \tInformation elements from Probe Response frame:\n\
             \t\t SSID: Home\n\t\t DS Parameter set: channel 6\n\
             \t\t RSN:\n\t\t\t * Version: 1\n\
             \t\t\t * Authentication suites: PSK SAE\n\
             \t\t HT Operation:\n\t\t\t * primary channel: 6\n\
             \t\t\t * secondary channel offset: above\n\
             BSS 11:22:33:44:55:66 (on wlan0)\n\tfreq: 5180\n\
             \tsignal: -70.00 dBm\n\tcapability: ESS (0x0401)\n\
             \tInformation elements from Probe Response frame:\n\
             \t\t SSID: \n\t\t DS Parameter set: channel 36\n\
             \t\t VHT Operation:\n\t\t\t * channel width: 1 (80 MHz)\n\
             \t\t\t * center freq segment 1: 42\n",
            Some(12.5),
        );
        assert_eq!(networks.len(), 2);
        let first = &networks[0];
        assert!(first.associated);
        assert_eq!(first.bssid, "aa:bb:cc:dd:ee:ff");
        assert_eq!(first.ssid, "Home");
        assert_eq!(first.rssi_dbm, -45);
        assert_eq!(first.channel, Some(6));
        assert_eq!(first.width_mhz, 40);
        assert_eq!(first.center_frequency_mhz, Some(2447));
        assert_eq!(first.security, "WPA2/WPA3");
        assert_eq!(first.standard.as_deref(), Some("Wi-Fi 4 (802.11n)"));
        assert_eq!(first.last_seen_ms, Some(12500));
        // 0xaa has bit 1 set, so this synthetic BSSID is locally administered.
        assert!(first.locally_administered);
        let second = &networks[1];
        assert!(!second.associated);
        assert_eq!(second.ssid, "");
        assert_eq!(second.channel, Some(36));
        assert_eq!(second.band.as_deref(), Some("5 GHz"));
        assert_eq!(second.width_mhz, 80);
        assert_eq!(second.center_frequency_mhz, Some(5210));
        assert_eq!(second.security, "Open");
        assert_eq!(second.standard.as_deref(), Some("Wi-Fi 5 (802.11ac)"));
        assert_eq!(second.last_seen_ms, None);
        assert!(!second.locally_administered);
    }

    #[test]
    fn local_mac_detection_and_last_seen_formats() {
        assert!(is_locally_administered_mac("02:11:22:33:44:55"));
        assert!(is_locally_administered_mac("DA:11:22:33:44:55"));
        assert!(is_locally_administered_mac("aa:bb:cc:dd:ee:ff"));
        assert!(!is_locally_administered_mac("a4:bb:cc:dd:ee:ff"));
        assert!(!is_locally_administered_mac(""));
        assert_eq!(parse_last_seen_ms("123 ms ago", None), Some(123));
        assert_eq!(parse_last_seen_ms("2.5 s ago", None), Some(2500));
        assert_eq!(
            parse_last_seen_ms("10.000s [boottime]", Some(12.5)),
            Some(2500)
        );
        assert_eq!(parse_last_seen_ms("10.000s [boottime]", None), None);
    }

    #[test]
    fn station_identity_uses_neighbor_ip_and_dhcp_lease() {
        let neighbors =
            parse_neighbor_ips("192.168.11.20 dev uap0 lladdr AA:BB:CC:DD:EE:FF REACHABLE\n");
        let leases = parse_dnsmasq_leases("1700000000 aa:bb:cc:dd:ee:ff 192.168.11.21 laptop *\n");
        let mut stations = vec![
            StationStats {
                interface: "uap0".to_owned(),
                role: "client".to_owned(),
                mac: "aa:bb:cc:dd:ee:ff".to_owned(),
                ..StationStats::default()
            },
            StationStats {
                interface: "uap0".to_owned(),
                role: "uplink".to_owned(),
                mac: "11:22:33:44:55:66".to_owned(),
                ..StationStats::default()
            },
        ];
        apply_station_identity(&mut stations, "uap0", &neighbors, &leases);
        assert_eq!(stations[0].ip.as_deref(), Some("192.168.11.20"));
        assert_eq!(stations[0].hostname.as_deref(), Some("laptop"));
        assert_eq!(stations[1].ip, None);
        assert_eq!(stations[1].hostname, None);
    }

    #[test]
    fn station_identity_falls_back_to_lease_ip_without_hostname() {
        let leases = parse_dnsmasq_leases("1700000000 aa:bb:cc:dd:ee:ff 192.168.11.21 * *\n");
        let mut stations = vec![StationStats {
            interface: "uap0".to_owned(),
            role: "client".to_owned(),
            mac: "aa:bb:cc:dd:ee:ff".to_owned(),
            ..StationStats::default()
        }];
        apply_station_identity(&mut stations, "uap0", &HashMap::new(), &leases);
        assert_eq!(stations[0].ip.as_deref(), Some("192.168.11.21"));
        assert_eq!(stations[0].hostname, None);
    }

    #[test]
    fn nmcli_cached_scan_fallback_unescapes_colons() {
        let networks = parse_nmcli_wifi_list(
            "*:AA\\:BB\\:CC\\:DD\\:EE\\:FF:Lab\\:bench:74:6:2437 MHz:130 Mbit/s:WPA2\n\
             :11\\:22\\:33\\:44\\:55\\:66::40:11:2462 MHz:54 Mbit/s:\n",
        );
        assert_eq!(networks.len(), 2);
        assert_eq!(networks[0].bssid, "aa:bb:cc:dd:ee:ff");
        assert_eq!(networks[0].ssid, "Lab:bench");
        assert_eq!(networks[0].channel, Some(6));
        assert_eq!(networks[0].rssi_dbm, -63);
        assert!(networks[0].associated);
        assert_eq!(networks[1].ssid, "");
        assert_eq!(networks[1].security, "Open");
    }

    #[test]
    fn channel_recommendation_weights_overlapping_channels() {
        let active = ActiveChannel {
            channel: 6,
            frequency_mhz: 2437,
            center_frequency_mhz: 2437,
            band: "2.4 GHz".to_owned(),
            width_mhz: 20,
        };
        let mut nearby = vec![
            NearbyNetwork {
                bssid: "aa:bb:cc:dd:ee:ff".to_owned(),
                ssid: "Home".to_owned(),
                rssi_dbm: -40,
                signal_percent: 100,
                channel: Some(6),
                frequency_mhz: Some(2437),
                band: Some("2.4 GHz".to_owned()),
                width_mhz: 20,
                center_frequency_mhz: Some(2437),
                security: "WPA2".to_owned(),
                associated: true,
                ..NearbyNetwork::default()
            },
            NearbyNetwork {
                bssid: "11:22:33:44:55:66".to_owned(),
                ssid: "Neighbor".to_owned(),
                rssi_dbm: -70,
                signal_percent: 60,
                channel: Some(6),
                frequency_mhz: Some(2437),
                band: Some("2.4 GHz".to_owned()),
                width_mhz: 20,
                center_frequency_mhz: Some(2437),
                security: "WPA2".to_owned(),
                ..NearbyNetwork::default()
            },
            NearbyNetwork {
                bssid: "22:33:44:55:66:77".to_owned(),
                ssid: "Adjacent".to_owned(),
                rssi_dbm: -75,
                signal_percent: 50,
                channel: Some(8),
                frequency_mhz: Some(2447),
                band: Some("2.4 GHz".to_owned()),
                width_mhz: 20,
                center_frequency_mhz: Some(2447),
                security: "WPA2".to_owned(),
                ..NearbyNetwork::default()
            },
        ];
        let own = vec!["aa:bb:cc:dd:ee:ff".to_owned()];
        annotate_nearby(&mut nearby, Some(&active), 20, &own);
        assert!(nearby[0].associated);
        assert!(nearby[1].same_channel);
        assert!(nearby[2].adjacent_channel);
        assert_eq!(nearby[2].overlap_percent, Some(50.0));

        let recommended = recommend_channel(Some("2.4 GHz"), Some(&active), &nearby, &own, true);
        assert_eq!(recommended, Some(1));
        let recommended_without_scan = recommend_channel(None, Some(&active), &nearby, &own, false);
        assert_eq!(recommended_without_scan, None);

        let summary = summarize_interference(&active, 20, &nearby, None, &own, true);
        assert_eq!(summary.same_channel_count, 1);
        assert_eq!(summary.adjacent_channel_count, 1);
        assert_eq!(summary.overlapping_count, 2);
        assert_eq!(summary.strongest_interferer_dbm, Some(-70));
        assert!(summary.interference_percent.unwrap() > 0);
        assert!(summary.quality == "unknown");
    }

    #[test]
    fn quality_and_issue_rules_cover_signal_busy_noise_and_power_save() {
        assert_eq!(quality(Some(-55), Some(10.0), Some(-95), Some(0)), "good");
        assert_eq!(quality(Some(-75), Some(10.0), Some(-95), Some(0)), "fair");
        assert_eq!(quality(Some(-85), Some(10.0), Some(-95), Some(0)), "poor");
        assert_eq!(quality(Some(-55), Some(75.0), None, None), "poor");
        assert_eq!(quality(Some(-55), None, Some(-80), None), "fair");
        let summary = InterferenceSummary {
            channel: 6,
            frequency_mhz: 2437,
            band: "2.4 GHz".to_owned(),
            width_mhz: 20,
            same_channel_count: 2,
            adjacent_channel_count: 1,
            overlapping_count: 3,
            strongest_interferer_dbm: Some(-60),
            noise_dbm: Some(-90),
            busy_percent: Some(50.0),
            rx_percent: Some(20.0),
            tx_percent: Some(30.0),
            interference_percent: Some(45),
            quality: "fair".to_owned(),
            recommended_channel: Some(1),
            scan_available: true,
        };
        let uplink = WifiLink {
            tx_retries: Some(30),
            tx_packets: Some(100),
            tx_failed: Some(2),
            ..WifiLink::default()
        };
        let radio = RadioInfo {
            interface: "wlan0".to_owned(),
            power_save: Some(true),
            ..RadioInfo::default()
        };
        let issues = build_issues(
            Some(&uplink),
            &[],
            &[radio],
            &[],
            &[],
            Some(&summary),
            true,
            true,
        );
        let codes: Vec<&str> = issues.iter().map(|issue| issue.code.as_str()).collect();
        assert!(codes.contains(&"channel_busy"));
        assert!(codes.contains(&"channel_interference"));
        assert!(codes.contains(&"co_channel"));
        assert!(codes.contains(&"channel_recommendation"));
        assert!(codes.contains(&"tx_retries"));
        assert!(codes.contains(&"tx_failed"));
        assert!(codes.contains(&"power_save"));
        assert!(!codes.contains(&"bluetooth_unavailable"));
    }

    #[test]
    fn missing_bluetooth_is_reported_as_an_info_finding() {
        let issues = build_issues(None, &[], &[], &[], &[], None, true, false);
        let codes: Vec<&str> = issues.iter().map(|issue| issue.code.as_str()).collect();
        assert!(codes.contains(&"bluetooth_unavailable"));
    }

    #[test]
    fn traffic_rates_are_deltas_between_polls() {
        let previous = Mutex::new(HashMap::new());
        let counters = TrafficCounters {
            rx_bytes: 1000,
            tx_bytes: 500,
            rx_packets: 10,
            tx_packets: 5,
            ..TrafficCounters::default()
        };
        let first = apply_traffic_rates(&previous, vec![("wlan0".to_owned(), counters.clone())]);
        assert_eq!(first[0].rx_bytes_per_sec, None);
        {
            let mut guard = previous.lock().unwrap();
            let (_, state) = guard.get_mut("wlan0").unwrap();
            *state = counters;
            let (sampled_at, _) = guard.get_mut("wlan0").unwrap();
            *sampled_at = Instant::now() - Duration::from_secs(2);
        }
        let next = TrafficCounters {
            rx_bytes: 3000,
            tx_bytes: 1500,
            rx_packets: 30,
            tx_packets: 15,
            ..TrafficCounters::default()
        };
        let second = apply_traffic_rates(&previous, vec![("wlan0".to_owned(), next)]);
        assert!(second[0].rx_bytes_per_sec.unwrap() > 900.0);
        assert!(second[0].tx_bytes_per_sec.unwrap() > 400.0);
        assert!(second[0].sample_seconds.is_some());
    }

    #[test]
    fn station_rates_are_deltas_between_polls() {
        let previous = Mutex::new(HashMap::new());
        let station = |rx_bytes, tx_bytes, rx_packets, tx_packets| StationStats {
            interface: "uap0".to_owned(),
            role: "client".to_owned(),
            mac: "aa:bb:cc:dd:ee:ff".to_owned(),
            rx_bytes: Some(rx_bytes),
            tx_bytes: Some(tx_bytes),
            rx_packets: Some(rx_packets),
            tx_packets: Some(tx_packets),
            ..StationStats::default()
        };
        let mut first = vec![station(1000, 500, 10, 5)];
        apply_station_rates(&previous, &mut first);
        assert_eq!(first[0].rx_bytes_per_sec, None);
        assert_eq!(first[0].sample_seconds, None);
        {
            let mut guard = previous.lock().unwrap();
            let (sampled_at, _) = guard.get_mut("uap0|aa:bb:cc:dd:ee:ff").unwrap();
            *sampled_at = Instant::now() - Duration::from_secs(2);
        }
        let mut second = vec![station(3000, 1500, 30, 15)];
        apply_station_rates(&previous, &mut second);
        assert!(second[0].rx_bytes_per_sec.unwrap() > 900.0);
        assert!(second[0].tx_bytes_per_sec.unwrap() > 400.0);
        assert!(second[0].rx_packets_per_sec.unwrap() > 9.0);
        assert!(second[0].tx_packets_per_sec.unwrap() > 4.0);
        assert!(second[0].sample_seconds.is_some());

        let mut reset = vec![station(100, 50, 1, 1)];
        apply_station_rates(&previous, &mut reset);
        assert_eq!(reset[0].rx_bytes_per_sec, None);
        assert_eq!(reset[0].tx_bytes_per_sec, None);
        assert_eq!(reset[0].sample_seconds, None);
        assert_eq!(previous.lock().unwrap().len(), 1);
    }

    #[test]
    fn station_rates_require_previous_sample_after_station_removal() {
        let previous = Mutex::new(HashMap::new());
        let mut first = vec![StationStats {
            interface: "uap0".to_owned(),
            mac: "aa:bb:cc:dd:ee:ff".to_owned(),
            rx_bytes: Some(1000),
            ..StationStats::default()
        }];
        apply_station_rates(&previous, &mut first);
        apply_station_rates(&previous, &mut []);
        assert!(previous.lock().unwrap().is_empty());
        let mut returning = vec![StationStats {
            interface: "uap0".to_owned(),
            mac: "aa:bb:cc:dd:ee:ff".to_owned(),
            rx_bytes: Some(5000),
            ..StationStats::default()
        }];
        apply_station_rates(&previous, &mut returning);
        assert_eq!(returning[0].rx_bytes_per_sec, None);
    }
}
