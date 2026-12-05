#!/usr/bin/env bash
# Keeps the mission computer reachable on Wi-Fi.
#
# The robot joins a saved uplink profile and, on the same radio, serves a local
# access point on a virtual interface (`uap0`) so a phone can reach the UI even
# while the uplink is up. NetworkManager's shared IPv4 mode provides DHCP, DNS
# and NAT for the AP subnet, so no extra daemon is required.
#
# The AP channel always follows the uplink channel: the BCM43430 supports the
# AP+STA combination only on a single channel, and a mismatch tears the AP down
# as soon as the station tunes away.
#
# `WIFI_MODE` selects the policy when the radio cannot hold both interfaces
# (uplink missing, or the virtual interface fails to appear): the robot then
# falls back to AP-only on the primary interface instead of becoming unreachable.

set -uo pipefail

CONFIG=${XBOT_NETWORK_CONF:-/etc/xbot/network.conf}
IFACE=${WIFI_IFACE:-wlan0}
AP_IF=uap0
AP_PROFILE=xbot-ap
RETRY_SECONDS=15
UPLINK_RETRY_SECONDS=60
FALLBACK_AFTER_FAILURES=3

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
AP_GATEWAY=${AP_GATEWAY:-10.42.0.1}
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
  local tries=0
  while [[ ${tries} -lt 60 ]]; do
    if nmcli -t -f DEVICE,TYPE device status 2>/dev/null | grep -qx "${IFACE}:wifi"; then
      return 0
    fi
    sleep 1
    tries=$((tries + 1))
  done
  return 1
}

nmcli radio wifi on >/dev/null 2>&1 || true
if ! wait_for_interface; then
  log "interface ${IFACE} did not appear; retrying in ${RETRY_SECONDS}s"
  sleep "${RETRY_SECONDS}"
  exec "$0" "$@"
fi

ap_uuid() {
  nmcli -t -f UUID,NAME connection show 2>/dev/null \
    | awk -F: -v name="${AP_PROFILE}" '$2 == name { print $1; exit }'
}

ap_bound_interface() {
  nmcli -g connection.interface-name connection show "${AP_PROFILE}" 2>/dev/null | head -n 1
}

ap_channel() {
  nmcli -g 802-11-wireless.channel connection show "${AP_PROFILE}" 2>/dev/null | head -n 1
}

ap_active() {
  local uuid
  uuid=$(ap_uuid)
  [[ -n ${uuid} ]] && nmcli -t -f UUID connection show --active 2>/dev/null | grep -qx "${uuid}"
}

ap_has_clients() {
  command -v iw >/dev/null 2>&1 || return 1
  iw dev "${AP_IF}" station dump 2>/dev/null | grep -q '^Station '
}

# The uplink is any active Wi-Fi profile on the primary interface that is not the
# robot's own access point.
uplink_uuid() {
  nmcli -t -f UUID,TYPE,NAME,DEVICE connection show --active 2>/dev/null \
    | awk -F: -v dev="${IFACE}" -v ap="${AP_PROFILE}" \
      '$2 == "802-11-wireless" && $4 == dev && $3 != ap { print $1; exit }'
}

uplink_channel() {
  local channel
  if command -v iw >/dev/null 2>&1; then
    channel=$(iw dev "${IFACE}" info 2>/dev/null \
      | sed -n 's/.*channel \([0-9][0-9]*\).*/\1/p')
  fi
  if [[ -z ${channel} ]]; then
    channel=$(nmcli -f IN-USE,CHAN device wifi list ifname "${IFACE}" 2>/dev/null \
      | awk '$1 == "*" { print $2; exit }')
  fi
  [[ ${channel} =~ ^[0-9]+$ ]] || return 1
  printf '%s\n' "${channel}"
}

ensure_ap_interface() {
  if ip link show "${AP_IF}" >/dev/null 2>&1; then
    return 0
  fi
  iw dev "${IFACE}" interface add "${AP_IF}" type __ap 2>/dev/null || return 1
  nmcli device set "${AP_IF}" managed yes >/dev/null 2>&1 || true
  # NetworkManager picks the new device up asynchronously; the AP profile needs
  # it to be present before activation.
  local tries=0
  while [[ ${tries} -lt 20 ]]; do
    nmcli -t -f DEVICE,TYPE device status 2>/dev/null | grep -qx "${AP_IF}:wifi" && return 0
    sleep 1
    tries=$((tries + 1))
  done
  return 1
}

drop_ap_interface() {
  nmcli device set "${AP_IF}" managed yes >/dev/null 2>&1 || true
  if ip link show "${AP_IF}" >/dev/null 2>&1; then
    ip link set "${AP_IF}" down 2>/dev/null || true
    iw dev "${AP_IF}" del 2>/dev/null || true
  fi
  return 0
}

stop_ap() {
  local uuid
  uuid=$(ap_uuid)
  [[ -n ${uuid} ]] || return 0
  if nmcli -t -f UUID connection show --active 2>/dev/null | grep -qx "${uuid}"; then
    nmcli connection down uuid "${uuid}" >/dev/null 2>&1 || true
  fi
  return 0
}

# Writes the whole AP profile every time: SSID, password, channel and interface
# are all driven by the config file and the current uplink, so a stale value from
# an earlier run never survives.
write_ap_profile() {
  local iface=$1 channel=$2
  if ! nmcli -t -f NAME connection show 2>/dev/null | grep -qx "${AP_PROFILE}"; then
    nmcli connection add type wifi ifname "${iface}" con-name "${AP_PROFILE}" \
      ssid "${AP_SSID}" >/dev/null 2>&1 || return 1
  fi
  nmcli connection modify "${AP_PROFILE}" \
    connection.interface-name "${iface}" \
    connection.autoconnect no \
    802-11-wireless.ssid "${AP_SSID}" \
    802-11-wireless.mode ap \
    802-11-wireless.band bg \
    802-11-wireless.channel "${channel}" \
    802-11-wireless-security.key-mgmt wpa-psk \
    802-11-wireless-security.psk "${AP_PASSWORD}" \
    ipv4.method shared \
    ipv4.addresses "${AP_GATEWAY}/24" \
    ipv6.method ignore >/dev/null 2>&1 || return 1
  return 0
}

start_ap() {
  local iface=$1 channel=$2
  if ap_active && [[ $(ap_bound_interface) == "${iface}" ]] \
    && [[ $(ap_channel) == "${channel}" ]]; then
    return 0
  fi
  stop_ap
  write_ap_profile "${iface}" "${channel}" \
    || { log "cannot write the AP profile"; return 1; }
  nmcli --wait 20 connection up "${AP_PROFILE}" >/dev/null 2>&1 \
    || { log "AP did not start on ${iface} channel ${channel}"; return 1; }
  log "AP ${AP_SSID} up on ${iface} channel ${channel}"
  return 0
}

# Saved uplink profiles as "uuid<TAB>ssid", so a reconnect attempt can skip
# networks that are not in range instead of waiting out a full association
# timeout for each one.
saved_sta_profiles() {
  local name uuid type ssid
  while IFS=: read -r name uuid type; do
    [[ ${type} == 802-11-wireless ]] || continue
    [[ ${name} == "${AP_PROFILE}" ]] && continue
    [[ -n ${STA_CONNECTION} && ${name} != "${STA_CONNECTION}" ]] && continue
    ssid=$(nmcli -g 802-11-wireless.ssid connection show uuid "${uuid}" 2>/dev/null | head -n 1)
    printf '%s\t%s\n' "${uuid}" "${ssid}"
  done < <(nmcli -t -f NAME,UUID,TYPE connection show 2>/dev/null)
}

available_sta_uuid() {
  local visible uuid ssid
  visible=$(nmcli -g SSID device wifi list ifname "${IFACE}" 2>/dev/null | sed '/^$/d')
  while IFS=$'\t' read -r uuid ssid; do
    [[ -z ${uuid} ]] && continue
    # Without scan results (hidden SSID or a busy radio) try the first profile.
    if [[ -z ${visible} || -z ${ssid} ]] || grep -qxF "${ssid}" <<<"${visible}"; then
      printf '%s\n' "${uuid}"
      return 0
    fi
  done < <(saved_sta_profiles)
  return 1
}

start_uplink() {
  local uuid=$1
  [[ -n ${uuid} ]] || return 1
  nmcli --wait 20 connection up uuid "${uuid}" >/dev/null 2>&1 \
    || { log "uplink profile ${uuid} did not connect"; return 1; }
  log "uplink connected on ${IFACE}"
  return 0
}

# AP-only on the primary interface, used when there is no uplink. An AP already
# running there is left untouched; only a virtual-interface AP is moved.
serve_ap_alone() {
  local channel=${1:-6}
  if ap_active && [[ $(ap_bound_interface) == "${AP_IF}" ]]; then
    stop_ap
  fi
  drop_ap_interface
  start_ap "${IFACE}" "${channel}" || true
}

log "starting on ${IFACE}; AP ${AP_SSID}; mode ${WIFI_MODE}"
uplink_retry_at=0
ap_if_failures=0

while true; do
  uplink=$(uplink_uuid)
  now=$(date +%s)

  if [[ ${WIFI_MODE} == ap ]]; then
    if [[ -n ${uplink} ]]; then
      # One radio: the AP replaces the uplink instead of sharing it.
      stop_ap
      nmcli connection down uuid "${uplink}" >/dev/null 2>&1 || true
    fi
    serve_ap_alone 6

  elif [[ ${WIFI_MODE} == sta ]]; then
    stop_ap
    drop_ap_interface
    if [[ -z ${uplink} && ${now} -ge ${uplink_retry_at} ]]; then
      candidate=$(available_sta_uuid) || candidate=
      if [[ -n ${candidate} ]] && ! start_uplink "${candidate}"; then
        uplink_retry_at=$((now + UPLINK_RETRY_SECONDS))
      fi
    fi

  else
    # auto and ap+sta: the uplink is preferred and the AP runs beside it.
    if [[ -z ${uplink} && ${now} -ge ${uplink_retry_at} ]]; then
      if [[ ${WIFI_MODE} == auto ]] && ap_active && ap_has_clients; then
        # Keep the UI reachable; the probe would take the AP down.
        :
      else
        if [[ ${WIFI_MODE} == auto ]]; then
          stop_ap
          drop_ap_interface
        fi
        candidate=$(available_sta_uuid) || candidate=
        if [[ -n ${candidate} ]]; then
          start_uplink "${candidate}" && uplink=$(uplink_uuid)
        fi
        if [[ -z ${uplink} ]]; then
          uplink_retry_at=$((now + UPLINK_RETRY_SECONDS))
        fi
      fi
    fi

    if [[ -n ${uplink} ]]; then
      channel=$(uplink_channel) || channel=6
      if ensure_ap_interface; then
        ap_if_failures=0
        start_ap "${AP_IF}" "${channel}" \
          || log "retrying the AP on ${AP_IF} channel ${channel}"
      else
        ap_if_failures=$((ap_if_failures + 1))
        if [[ ${ap_if_failures} -ge ${FALLBACK_AFTER_FAILURES} ]]; then
          # The virtual interface never appeared: give up the uplink rather than
          # leave the robot without a local way in.
          log "cannot create ${AP_IF}; falling back to AP-only on ${IFACE}"
          nmcli connection down uuid "${uplink}" >/dev/null 2>&1 || true
          serve_ap_alone "${channel}"
        else
          log "cannot create ${AP_IF} (attempt ${ap_if_failures})"
        fi
      fi
    else
      channel=$(ap_channel)
      [[ ${channel} =~ ^[0-9]+$ ]] || channel=6
      serve_ap_alone "${channel}"
    fi
  fi

  sleep "${RETRY_SECONDS}"
done
