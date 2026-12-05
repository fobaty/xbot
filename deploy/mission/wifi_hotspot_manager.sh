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

supports_concurrency() {
  command -v iw >/dev/null 2>&1 || return 1
  iw list 2>/dev/null | awk '
    /valid interface combinations/ { inside = 1; next }
    inside && /^[[:space:]]*$/ { exit }
    inside { print }
  ' | grep -E '#\{[^}]*managed[^}]*\}' | grep -q 'AP'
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
  fi
  nmcli connection modify "${AP_PROFILE}" \
    connection.interface-name "${name}" \
    802-11-wireless.ssid "${AP_SSID}" \
    802-11-wireless.mode ap \
    802-11-wireless.band bg \
    802-11-wireless.channel 6 \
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

start_sta() {
  local uuid=$1
  [[ -n ${uuid} ]] || return 1
  nmcli --wait 20 connection up uuid "${uuid}" >/dev/null 2>&1
}

log "starting on ${IFACE}; AP ${AP_SSID}"
sta_retry_at=0

while true; do
  if supports_concurrency; then
    if ! ensure_ap_interface "${AP_IF}"; then
      log "cannot create ${AP_IF}; using AP-only mode"
      start_ap "${IFACE}" || true
      sleep "${RETRY_SECONDS}"
      continue
    fi
    start_ap "${AP_IF}" || true
    uuid=$(first_sta_uuid)
    if [[ -n ${uuid} ]] && ! sta_active "${uuid}"; then
      if start_sta "${uuid}"; then
        log "uplink connected on ${IFACE}"
      else
        log "uplink profile ${uuid} is unavailable; AP stays up"
      fi
    fi
  else
    uuid=$(first_sta_uuid)
    now=$(date +%s)
    if sta_active "${uuid}"; then
      stop_ap
    elif [[ -n ${uuid} && ${now} -ge ${sta_retry_at} ]]; then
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
