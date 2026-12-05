#!/usr/bin/env bash
# Wi-Fi and network manager for the XBOT mission computer.
#
# Ported from the LogicGate manager and kept behaviour-compatible: the same
# router / station-ether / hotspot policy, the same NetworkManager profile
# layout and the same NAT rules. Only the identity (SSID, password, paths) is
# XBOT's.
#
# The radio revision used on the Zero 2 W (SDIO 02D0:A9A6) cannot serve an
# access point beside a station interface, so on that module the access point
# runs on the primary interface and no virtual interface is created.
#
# Usage:
#   wifi_hotspot_manager.sh [--force] [--force-ap] [SSID]
#
#   --force     reconnect the uplink even if it looks healthy
#   --force-ap  serve the access point only (no uplink)
#   SSID        override the access point name for this run

set -uo pipefail

CONFIG=${XBOT_NETWORK_CONF:-/etc/xbot/network.conf}
IFACE=${XBOT_WIFI_IFACE:-wlan0}
AP_IF=uap0
ETH_IF=eth0
STORED_FILE=/opt/xbot/.system_wifi_conn

log() { printf 'xbot-wifi: %s\n' "$*"; }

FORCE_RECONNECT=false
FORCE_AP=false
DEVICE_ID=$(tr -d ':\n' <"/sys/class/net/${IFACE}/address" 2>/dev/null | tail -c 4 \
  | tr '[:lower:]' '[:upper:]')
[[ -n ${DEVICE_ID} ]] || DEVICE_ID=UNIT

SSID="XBOT_${DEVICE_ID}"
PASS=xBot54321
GATEWAY=192.168.10.1
NETWORK_MODE=router

for arg in "$@"; do
  case ${arg} in
    --force) FORCE_RECONNECT=true ;;
    --force-ap) FORCE_AP=true ;;
    -*)
      log "unknown option ${arg}"
      exit 2
      ;;
    *) SSID=${arg} ;;
  esac
done

if [[ -r ${CONFIG} ]]; then
  # shellcheck source=/dev/null
  . "${CONFIG}"
else
  log "missing ${CONFIG}; using defaults"
fi

case ${NETWORK_MODE} in
  router | station_ether) ;;
  *)
    log "unknown NETWORK_MODE=${NETWORK_MODE}; using router"
    NETWORK_MODE=router
    ;;
esac

if ! command -v nmcli >/dev/null 2>&1; then
  log "NetworkManager is not installed"
  exit 1
fi

active_profile_on_primary() {
  nmcli -t -f NAME,DEVICE connection show --active 2>/dev/null \
    | grep ":${IFACE}$" | cut -d: -f1 | head -n 1
}

wlan0_connected() {
  local state ip
  state=$(nmcli -t -g GENERAL.STATE device show "${IFACE}" 2>/dev/null)
  ip=$(nmcli -t -g IP4.ADDRESS device show "${IFACE}" 2>/dev/null)
  [[ -n ${state} && -n ${ip} ]] && grep -qi connected <<<"${state}"
}

# Saved uplink profiles, most recently used first.
saved_profiles() {
  nmcli -t -f NAME,TYPE,TIMESTAMP connection show 2>/dev/null \
    | sort -t: -k3 -nr \
    | grep '802-11-wireless' \
    | grep -v "^${SSID}:" \
    | cut -d: -f1
}

# Radios that cannot hold an access point and a station interface at once.
is_single_vif_radio() {
  local uevent
  for uevent in "/sys/class/net/${IFACE}/phy80211/device/uevent" \
    "/sys/class/net/${IFACE}/device/uevent"; do
    if [[ -f ${uevent} ]] && grep -q 'SDIO_ID=02D0:A9A6' "${uevent}" 2>/dev/null; then
      return 0
    fi
  done
  return 1
}

# The profile is rebuilt from scratch so a stale SSID, password or channel from
# an earlier run never survives.
bring_up_ap() {
  local iface=$1
  local -a pmf_arg=()
  nmcli connection delete "${SSID}" >/dev/null 2>&1 || true
  nmcli connection add type wifi con-name "${SSID}" ifname "${iface}" \
    ssid "${SSID}" >/dev/null 2>&1 || return 1
  if [[ ${iface} == "${IFACE}" ]]; then
    pmf_arg=(wifi-sec.pmf 1)
  fi
  nmcli connection modify "${SSID}" \
    wifi.mode ap wifi.band bg wifi.channel "${CHAN}" \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "${PASS}" "${pmf_arg[@]}" \
    ipv4.addresses "${GATEWAY}/24" ipv4.method shared ipv6.method ignore \
    connection.autoconnect no >/dev/null 2>&1 || return 1
  sleep 1
  nmcli -w 15 connection up "${SSID}" >/dev/null 2>&1
}

try_uap0_ap() {
  if ip link show "${AP_IF}" >/dev/null 2>&1; then
    ip link set "${AP_IF}" down 2>/dev/null || true
    iw dev "${AP_IF}" del 2>/dev/null || true
    sleep 1
  fi
  sleep 1
  iw dev "${IFACE}" interface add "${AP_IF}" type __ap 2>/dev/null || return 1
  ip link set "${AP_IF}" up 2>/dev/null || true
  sleep 2
  bring_up_ap "${AP_IF}"
}

drop_uap0() {
  nmcli connection delete "${SSID}" >/dev/null 2>&1 || true
  if ip link show "${AP_IF}" >/dev/null 2>&1; then
    ip link set "${AP_IF}" down 2>/dev/null || true
    iw dev "${AP_IF}" del 2>/dev/null || true
  fi
}

# Masquerade and forwarding for access-point clients. Rules are inserted once;
# a re-run of the oneshot unit does not stack duplicates.
apply_nat() {
  local wan=$1 lan=$2
  [[ -n ${wan} && -n ${lan} && ${wan} != "${lan}" ]] || return 0
  sysctl -w net.ipv4.ip_forward=1 >/dev/null 2>&1 || true
  if command -v iptables >/dev/null 2>&1; then
    iptables -t nat -C POSTROUTING -s "${GATEWAY}/24" -o "${wan}" -j MASQUERADE 2>/dev/null \
      || iptables -t nat -A POSTROUTING -s "${GATEWAY}/24" -o "${wan}" -j MASQUERADE
    iptables -C FORWARD -i "${lan}" -o "${wan}" -j ACCEPT 2>/dev/null \
      || iptables -I FORWARD 1 -i "${lan}" -o "${wan}" -j ACCEPT
    iptables -C FORWARD -i "${wan}" -o "${lan}" -m state --state RELATED,ESTABLISHED -j ACCEPT 2>/dev/null \
      || iptables -I FORWARD 1 -i "${wan}" -o "${lan}" -m state --state RELATED,ESTABLISHED -j ACCEPT
  else
    nft add table ip xbot_nat 2>/dev/null || true
    nft flush chain ip xbot_nat postrouting 2>/dev/null || true
    nft add chain ip xbot_nat postrouting '{ type nat hook postrouting priority 100; }' 2>/dev/null || true
    nft add rule ip xbot_nat postrouting ip saddr "${GATEWAY}/24" oifname "${wan}" masquerade 2>/dev/null || true
    nft add chain ip xbot_nat forward '{ type filter hook forward priority 0; policy accept; }' 2>/dev/null || true
    nft flush chain ip xbot_nat forward 2>/dev/null || true
    nft add rule ip xbot_nat forward iifname "${lan}" oifname "${wan}" accept 2>/dev/null || true
    nft add rule ip xbot_nat forward iifname "${wan}" oifname "${lan}" \
      ct state established,related accept 2>/dev/null || true
  fi
}

# Profiles bound to uap0 in infrastructure mode never come back after the
# virtual interface disappears; move them onto the primary interface.
while IFS= read -r profile; do
  [[ -n ${profile} ]] || continue
  mode=$(nmcli -g 802-11-wireless.mode connection show "${profile}" 2>/dev/null)
  iface=$(nmcli -g connection.interface-name connection show "${profile}" 2>/dev/null)
  if [[ ${mode} == infrastructure && ${iface} == "${AP_IF}" ]]; then
    nmcli connection modify "${profile}" connection.interface-name "${IFACE}" || true
  fi
done < <(nmcli -t -f NAME,TYPE connection show 2>/dev/null \
  | grep -i wireless | cut -d: -f1)

SINGLE_VIF=false
is_single_vif_radio && SINGLE_VIF=true

# Give Ethernet a chance to get an address before the uplink decision.
for _try in 1 2 3 4 5 6; do
  if ip -4 addr show "${ETH_IF}" 2>/dev/null | grep -q 'inet ' \
    && ! ip -4 addr show "${ETH_IF}" 2>/dev/null | grep -q 'inet 169\.254\.'; then
    break
  fi
  sleep 1
done

ETHERNET_ACTIVE=false
if ip -4 addr show "${ETH_IF}" 2>/dev/null | grep -q 'inet ' \
  && ! ip -4 addr show "${ETH_IF}" 2>/dev/null | grep -q 'inet 169\.254\.'; then
  ETHERNET_ACTIVE=true
fi

if [[ ${FORCE_RECONNECT} == true ]]; then
  nmcli connection down id "$(active_profile_on_primary)" >/dev/null 2>&1 || true
fi

CONNECTED=false

if [[ ${SINGLE_VIF} == true && ${ETHERNET_ACTIVE} == true ]]; then
  log "single-vif radio with Ethernet: the radio serves the access point"
  nmcli connection down id "$(active_profile_on_primary)" >/dev/null 2>&1 || true
elif [[ ${ETHERNET_ACTIVE} == false ]]; then
  target=$(saved_profiles | head -n 1)
  if [[ -n ${target} ]] \
    && nmcli -w 15 connection up "${target}" ifname "${IFACE}" >/dev/null 2>&1; then
    printf '%s\n' "${target}" >"${STORED_FILE}"
    CONNECTED=true
  fi

  if [[ ${CONNECTED} != true && ${SINGLE_VIF} == true ]]; then
    available=$(nmcli -g SSID device wifi list ifname "${IFACE}" 2>/dev/null | sed '/^$/d' | sort -u)
    while IFS= read -r name; do
      [[ -n ${name} && ${name} != "${target}" ]] || continue
      ssid=$(nmcli -g 802-11-wireless.ssid connection show "${name}" 2>/dev/null)
      if [[ -n ${available} && -n ${ssid} ]] && grep -qxF "${ssid}" <<<"${available}"; then
        if nmcli -w 15 connection up "${name}" ifname "${IFACE}" >/dev/null 2>&1; then
          printf '%s\n' "${name}" >"${STORED_FILE}"
          CONNECTED=true
          break
        fi
      fi
    done < <(saved_profiles)
  fi

  wlan0_connected && CONNECTED=true
fi

# The access point always follows the channel the station is tuned to.
CHAN=7
ACTIVE_CHAN=$(nmcli -f IN-USE,CHAN device wifi ifname "${IFACE}" 2>/dev/null \
  | awk '$1 == "*" { print $2; exit }')
[[ -n ${ACTIVE_CHAN} ]] && CHAN=${ACTIVE_CHAN}

AP_IFACE=""

if [[ ${FORCE_AP} == true ]]; then
  log "forced access point mode"
  # The access point needs the radio: release the station connection first,
  # otherwise NetworkManager cannot activate the AP profile on wlan0.
  nmcli connection down id "$(active_profile_on_primary)" >/dev/null 2>&1 || true
  if [[ ${SINGLE_VIF} == true ]]; then
    drop_uap0
    bring_up_ap "${IFACE}" || exit 1
    AP_IFACE=${IFACE}
  elif try_uap0_ap; then
    AP_IFACE=${AP_IF}
  else
    drop_uap0
    bring_up_ap "${IFACE}" || exit 1
    AP_IFACE=${IFACE}
  fi
elif [[ ${ETHERNET_ACTIVE} == true ]]; then
  log "router mode: Ethernet uplink, Wi-Fi serves the access point"
  if [[ ${SINGLE_VIF} == true ]]; then
    drop_uap0
    bring_up_ap "${IFACE}" || { drop_uap0; exit 1; }
    AP_IFACE=${IFACE}
  elif try_uap0_ap; then
    AP_IFACE=${AP_IF}
  else
    drop_uap0
    bring_up_ap "${IFACE}" || exit 1
    AP_IFACE=${IFACE}
  fi
elif [[ ${CONNECTED} == true ]]; then
  log "station-ether mode: Wi-Fi uplink, Ethernet serves the clients"
  drop_uap0
  ip addr add 192.168.20.1/24 dev "${ETH_IF}" 2>/dev/null || true
  ip link set "${ETH_IF}" up 2>/dev/null || true
  sysctl -w net.ipv4.ip_forward=1 >/dev/null 2>&1 || true
  apply_nat "${IFACE}" "${ETH_IF}"
  if [[ ${SINGLE_VIF} != true ]]; then
    try_uap0_ap || true
  fi
  exit 0
else
  log "no uplink: standalone hotspot"
  if [[ ${SINGLE_VIF} == true ]]; then
    drop_uap0
    bring_up_ap "${IFACE}" || { drop_uap0; exit 1; }
    AP_IFACE=${IFACE}
  elif try_uap0_ap; then
    AP_IFACE=${AP_IF}
  else
    drop_uap0
    bring_up_ap "${IFACE}" || exit 1
    AP_IFACE=${IFACE}
  fi
fi

# NAT for access-point clients in router mode.
WAN_IFACE=""
if [[ ${ETHERNET_ACTIVE} == true ]]; then
  WAN_IFACE=${ETH_IF}
else
  WAN_IFACE=$(ip route show default | awk '{ print $5; exit }')
fi

if [[ -n ${WAN_IFACE} && -n ${AP_IFACE} ]]; then
  apply_nat "${WAN_IFACE}" "${AP_IFACE}"
fi

log "AP ${SSID} on ${AP_IFACE} channel ${CHAN}; uplink ${WAN_IFACE:-none}"
