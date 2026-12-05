#!/usr/bin/env bash
# Keeps the mission computer reachable on Wi-Fi.
#
# Preferred: join a saved uplink profile. When the radio supports concurrent
# AP+STA, the robot also keeps a local access point on a virtual interface.
# When it does not (common on the Zero 2 W), the manager falls back to the
# uplink alone or to AP-only, never to an unreachable state.

set -uo pipefail

CONFIG=${XBOT_NETWORK_CONF:-/etc/xbot/network.conf}
IFACE=${WIFI_IFACE:-wlan0}
AP_PROFILE=xbot-ap
AP_IF=uap0
RETRY_SECONDS=15

log() { printf 'xbot-wifi: %s\n' "$*"; }

if [[ ! -r ${CONFIG} ]]; then
  log "missing ${CONFIG}"
  exit 1
fi
# shellcheck source=/dev/null
. "${CONFIG}"

: "${AP_SSID:?AP_SSID is required}"
: "${AP_PASSWORD:?AP_PASSWORD is required}"
WIFI_COUNTRY=${WIFI_COUNTRY:-00}
STA_CONNECTION=${STA_CONNECTION:-}
WIFI_MODE=${WIFI_MODE:-auto}
case ${WIFI_MODE} in
  auto | ap | sta | ap+sta) ;;
  *)
    log "unknown WIFI_MODE=${WIFI_MODE}; using auto"
    WIFI_MODE=auto
    ;;
esac

if ! command -v nmcli >/dev/null 2>&1; then
  log "NetworkManager is not installed; network control is unavailable"
  exit 1
fi

if [[ ${WIFI_COUNTRY} != 00 ]] && command -v iw >/dev/null 2>&1; then
  iw reg set "${WIFI_COUNTRY}" 2>/dev/null || true
fi

wait_for_interface() {
  for _ in $(seq 1 60); do
    if nmcli -t -f DEVICE,TYPE device status 2>/dev/null | grep -qx "${IFACE}:wifi"; then
      return 0
    fi
    sleep 1
  done
  return 1
}

nmcli radio wifi on >/dev/null 2>&1 || true
if ! wait_for_interface; then
  log "interface ${IFACE} did not appear; retrying in ${RETRY_SECONDS}s"
  sleep "${RETRY_SECONDS}"
  exec "$0" "$@"
fi

# Prints "multi" when a combination allows the AP and the uplink on different
# channels, "single" when only one channel is possible, and nothing when the
# radio cannot host both interfaces at all.
concurrency_mode() {
  command -v iw >/dev/null 2>&1 || return 1
  iw list 2>/dev/null | awk '
    function flush() {
      if (rec == "") return
      if (rec ~ /#\{[^}]*managed[^}]*\}/ && rec ~ /#\{[^}]*AP[^}]*\}/) {
        if (match(rec, /#channels <= [0-9]+/)) {
          split(substr(rec, RSTART, RLENGTH), parts, " ")
          if (parts[3] + 0 >= 2) multi = 1
          else single = 1
        } else {
          multi = 1
        }
      }
      rec = ""
    }
    /^[[:space:]]*\*/ { flush(); rec = $0; next }
    /^[[:space:]]*$/ { flush(); next }
    { if (rec != "") rec = rec " " $0 }
    END {
      flush()
      if (multi) print "multi"
      else if (single) print "single"
    }
  '
}

sta_channel() {
  iw dev "${IFACE}" info 2>/dev/null | sed -n 's/.*channel \([0-9][0-9]*\).*/\1/p'
}

ap_channel() {
  iw dev "$1" info 2>/dev/null | sed -n 's/.*channel \([0-9][0-9]*\).*/\1/p'
}

# The Zero 2 W radio (SDIO 02D0:A9A6) shares one PHY between the AP and the
# uplink. Its AP+STA combination is single-channel, and the firmware drops AP
# clients within seconds, so concurrent operation is refused even when `iw list`
# advertises the combination.
is_single_vif_radio() {
  local uevent
  for uevent in "/sys/class/net/${IFACE}/phy80211/device/uevent" \
    "/sys/class/net/${IFACE}/device/uevent"; do
    [[ -r ${uevent} ]] && grep -q 'SDIO_ID=02D0:A9A6' "${uevent}" && return 0
  done
  return 1
}

ensure_ap_interface() {
  local name=$1
  if [[ ${name} == "${IFACE}" ]]; then
    return 0
  fi
  if ! ip link show "${name}" >/dev/null 2>&1; then
    iw dev "${IFACE}" interface add "${name}" type __ap 2>/dev/null || return 1
    sleep 1
  fi
  nmcli device set "${name}" managed yes >/dev/null 2>&1 || true
  return 0
}

ensure_ap_profile() {
  local name=$1
  if ! nmcli -t -f NAME connection show 2>/dev/null | grep -qx "${AP_PROFILE}"; then
    nmcli connection add type wifi ifname "${name}" con-name "${AP_PROFILE}" \
      ssid "${AP_SSID}" >/dev/null || return 1
    nmcli connection modify "${AP_PROFILE}" \
      802-11-wireless.band bg \
      802-11-wireless.channel 6 >/dev/null 2>&1 || true
  fi
  nmcli connection modify "${AP_PROFILE}" \
    connection.interface-name "${name}" \
    802-11-wireless.ssid "${AP_SSID}" \
    802-11-wireless.mode ap \
    802-11-wireless.band bg \
    wifi-sec.key-mgmt wpa-psk \
    wifi-sec.psk "${AP_PASSWORD}" \
    ipv4.method shared \
    ipv6.method ignore \
    connection.autoconnect no >/dev/null || return 1
  return 0
}

ap_uuid() {
  nmcli -t -f UUID,NAME connection show 2>/dev/null \
    | awk -F: -v name="${AP_PROFILE}" '$2 == name { print $1; exit }'
}

is_active_uuid() {
  local uuid=$1
  nmcli -t -f UUID connection show --active 2>/dev/null | grep -qx "${uuid}"
}

stop_ap() {
  local uuid
  uuid=$(ap_uuid)
  if [[ -n ${uuid} ]] && is_active_uuid "${uuid}"; then
    nmcli connection down uuid "${uuid}" >/dev/null 2>&1 || true
  fi
}

start_ap() {
  local name=$1
  local uuid
  uuid=$(ap_uuid)
  if [[ -n ${uuid} ]] && is_active_uuid "${uuid}"; then
    return 0
  fi
  ensure_ap_profile "${name}" || { log "cannot configure the AP profile"; return 1; }
  nmcli --wait 20 connection up "${AP_PROFILE}" >/dev/null 2>&1 \
    || { log "AP did not start on ${name}"; return 1; }
  return 0
}

first_sta_uuid() {
  nmcli -t -f UUID,TYPE,NAME connection show 2>/dev/null | awk -F: \
    -v ap="${AP_PROFILE}" -v preferred="${STA_CONNECTION}" '
      $2 != "802-11-wireless" { next }
      $3 == ap { next }
      preferred != "" && $3 == preferred { print $1; found = 1; exit }
      preferred == "" && !seen { print $1; seen = 1; exit }
    '
}

sta_active() {
  local uuid=$1
  [[ -n ${uuid} ]] && is_active_uuid "${uuid}"
}

# The AP and the uplink share one radio here, so probing the uplink tears the AP
# down. Defer the probe while a browser is attached to keep the UI reachable.
ap_has_clients() {
  command -v iw >/dev/null 2>&1 || return 1
  iw dev "${IFACE}" station dump 2>/dev/null | grep -q '^Station '
}

start_sta() {
  local uuid=$1
  [[ -n ${uuid} ]] || return 1
  nmcli --wait 20 connection up uuid "${uuid}" >/dev/null 2>&1
}

# A leftover AP interface would advertise a second BSSID; remove it when the AP
# has to run on the primary interface.
drop_ap_interface() {
  [[ ${AP_IF} == "${IFACE}" ]] && return 0
  if ip link show "${AP_IF}" >/dev/null 2>&1; then
    ip link set "${AP_IF}" down 2>/dev/null || true
    iw dev "${AP_IF}" del 2>/dev/null || true
  fi
  return 0
}

# A single-channel radio keeps the AP on the uplink channel; a mismatch makes the
# firmware drop AP clients as soon as the uplink tunes away.
align_ap_channel() {
  local channel=$1 current
  current=$(ap_channel "${AP_IF}")
  [[ ${current} == "${channel}" ]] && return 0
  log "aligning the AP to uplink channel ${channel}"
  stop_ap
  nmcli connection modify "${AP_PROFILE}" 802-11-wireless.channel "${channel}" \
    >/dev/null 2>&1 || return 1
  return 0
}

log "starting on ${IFACE}; AP ${AP_SSID}; mode ${WIFI_MODE}"
sta_retry_at=0

while true; do
  radio=$(concurrency_mode)
  is_single_vif_radio && radio=single
  concurrent=0
  case ${WIFI_MODE} in
    ap | sta) ;;
    ap+sta) [[ -n ${radio} ]] && concurrent=1 ;;
    *) [[ ${radio} == multi ]] && concurrent=1 ;;
  esac

  if [[ ${WIFI_MODE} == ap ]]; then
    drop_ap_interface
    sta_uuid=$(first_sta_uuid)
    if sta_active "${sta_uuid}"; then
      # One radio: the AP replaces the uplink instead of sharing it.
      nmcli connection down uuid "${sta_uuid}" >/dev/null 2>&1 || true
    fi
    start_ap "${IFACE}" || true
  elif [[ ${WIFI_MODE} == sta ]]; then
    stop_ap
    uuid=$(first_sta_uuid)
    if ! sta_active "${uuid}" && ! start_sta "${uuid}"; then
      log "uplink profile ${uuid:-none} is unavailable"
    fi
  elif [[ ${concurrent} -eq 1 ]]; then
    if ! ensure_ap_interface "${AP_IF}"; then
      log "cannot create ${AP_IF}; using AP-only mode"
      drop_ap_interface
      start_ap "${IFACE}" || true
      sleep "${RETRY_SECONDS}"
      continue
    fi
    uuid=$(first_sta_uuid)
    if [[ -n ${uuid} ]] && ! sta_active "${uuid}"; then
      if start_sta "${uuid}"; then
        log "uplink connected on ${IFACE}"
      else
        log "uplink profile ${uuid} is unavailable; AP stays up"
      fi
    fi
    if [[ ${radio} == single ]]; then
      channel=$(sta_channel)
      if [[ -n ${channel} && ${channel} -le 13 ]]; then
        align_ap_channel "${channel}" || log "cannot align the AP to channel ${channel}"
      fi
    fi
    start_ap "${AP_IF}" || true
  else
    drop_ap_interface
    uuid=$(first_sta_uuid)
    now=$(date +%s)
    if sta_active "${uuid}"; then
      stop_ap
    elif [[ -n ${uuid} && ${now} -ge ${sta_retry_at} ]] && ! ap_has_clients; then
      # One radio cannot hold the AP while it tries the uplink, so the AP is
      # stopped for the attempt and restored if the profile fails.
      stop_ap
      if start_sta "${uuid}"; then
        log "uplink connected; concurrent AP is not supported"
        sta_retry_at=0
        stop_ap
      else
        # Retry every five minutes instead of dropping AP clients on every
        # loop; the AP remains the reliable management path.
        sta_retry_at=$((now + 300))
        log "uplink unavailable; AP-only until the next retry"
        start_ap "${IFACE}" || true
      fi
    else
      start_ap "${IFACE}" || true
    fi
  fi
  sleep "${RETRY_SECONDS}"
done
