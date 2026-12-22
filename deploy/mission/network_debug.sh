#!/bin/bash
# XBOT network diagnostic sampler.
#
# Appends one key=value sample per interval to /var/log/xbot/net-debug.log and
# stdout (the service journal). Each sample combines NetworkManager state,
# uplink reachability, radio power save, access-point clients, interface
# counters, board health and the boot id so a client link loss can be separated
# from an uplink drop, radio reset or reboot. New kernel Wi-Fi/power messages
# are copied into the same persistent file before a reboot can clear dmesg.

set -u
PATH="/usr/sbin:/usr/bin:/sbin:/bin:${PATH:-}"

INTERVAL=2
case "${1:-}" in
  --interval)
    INTERVAL=${2:-2}
    ;;
  --interval=*)
    INTERVAL=${1#*=}
    ;;
esac
if ! [[ "$INTERVAL" =~ ^[0-9]+$ ]] || [ "$INTERVAL" -lt 1 ]; then
  INTERVAL=2
fi

LOG_DIR="${XBOT_NET_LOG_DIR:-/var/log/xbot}"
LOG_FILE="${LOG_DIR}/net-debug.log"
MAX_BYTES=$((2 * 1024 * 1024))
KEEP=3
SLOW_EVERY=5
EMIT_COUNT=0

mkdir -p "$LOG_DIR" 2>/dev/null || true

boot_id=""
wlan_nm="-"
uap_nm="-"
wlan_ps="-"
uap_ps="-"
station_count=0
board_volts="?"
board_rsts="?"
throttled="?"
gateway="none"
wlan_ip="-"
wlan_radio="none"
uap_arp="-"
mission_pid_value="none"
temp_c="?"
kernel_now=""
previous_kernel=""
uptime_value=""
wlan_net=""
uap_net=""
load1="?"
load2="?"
load3="?"

read_trimmed() {
  local _value=""
  IFS= read -r _value < "$2" 2>/dev/null || _value=""
  _value=${_value//[$'\r\n']/}
  printf -v "$1" '%s' "$_value"
}

rotate_if_needed() {
  local size i
  [ -f "$LOG_FILE" ] || return 0
  size=$(wc -c < "$LOG_FILE" 2>/dev/null || echo 0)
  [ "${size:-0}" -ge "$MAX_BYTES" ] || return 0
  for ((i = KEEP; i > 1; i--)); do
    if [ -f "${LOG_FILE}.$((i - 1))" ]; then
      mv -f "${LOG_FILE}.$((i - 1))" "${LOG_FILE}.${i}"
    fi
  done
  mv -f "$LOG_FILE" "${LOG_FILE}.1"
}

emit() {
  EMIT_COUNT=$((EMIT_COUNT + 1))
  if (( EMIT_COUNT % 60 == 0 )); then
    rotate_if_needed
  fi
  printf '%s\n' "$1" >> "$LOG_FILE" 2>/dev/null || true
  printf '%s\n' "$1"
}

nm_state() {
  local out
  out=$(nmcli -t -g GENERAL.STATE,GENERAL.CONNECTION device show "$1" 2>/dev/null) || out=""
  out=${out//$'\n'//}
  printf -v nm_result '%s' "${out:--}"
}

iw_power_save() {
  local out
  out=$(iw dev "$1" get power_save 2>/dev/null) || out=""
  out=${out#Power save: }
  out=${out//[$'\r\n']/}
  printf -v iw_ps_result '%s' "${out:--}"
}

ping_result() {
  local target=$1 output rtt
  if [ -z "$target" ] || [ "$target" = "none" ]; then
    printf 'none'
    return 0
  fi
  if output=$(ping -c 1 -W 1 "$target" 2>/dev/null); then
    rtt=$(sed -n 's/.*time=\([^ ]*\).*/\1/p' <<<"$output" | head -n 1)
    printf 'ok/%s' "${rtt:-?}"
  else
    printf 'FAIL'
  fi
}

read_net_stats() {
  local iface=$1 var=$2 rx tx rxe txe rxd txd
  read_trimmed rx "/sys/class/net/$iface/statistics/rx_bytes"
  read_trimmed tx "/sys/class/net/$iface/statistics/tx_bytes"
  read_trimmed rxe "/sys/class/net/$iface/statistics/rx_errors"
  read_trimmed txe "/sys/class/net/$iface/statistics/tx_errors"
  read_trimmed rxd "/sys/class/net/$iface/statistics/rx_dropped"
  read_trimmed txd "/sys/class/net/$iface/statistics/tx_dropped"
  printf -v "$var" '%s/%s/%s/%s/%s/%s' "$rx" "$tx" "$rxe" "$txe" "$rxd" "$txd"
}

read_wireless_quality() {
  local -a fields
  wlan_radio=none
  while read -r -a fields; do
    [ "${fields[0]:-}" = "wlan0:" ] || continue
    wlan_radio="qual=${fields[2]//./}/sig=${fields[3]//./}"
    break
  done < /proc/net/wireless 2>/dev/null
}

read_uap_neighbors() {
  local ip _hwtype flags hwaddr _mask device
  uap_arp=""
  while read -r ip _hwtype flags hwaddr _mask device; do
    [ "${device:-}" = "uap0" ] && [ "$flags" != "0x0" ] || continue
    uap_arp+="${uap_arp:+|}${ip}/${hwaddr}/${flags}"
  done < /proc/net/arp 2>/dev/null
  uap_arp=${uap_arp:--}
}

read_mission_pid() {
  local dir comm
  mission_pid_value=none
  for dir in /proc/[0-9]*; do
    IFS= read -r comm < "$dir/comm" 2>/dev/null || continue
    if [ "$comm" = "xbot-mission" ]; then
      mission_pid_value=${dir#/proc/}
      return 0
    fi
  done
}

read_board_temp() {
  local raw
  read_trimmed raw /sys/class/thermal/thermal_zone0/temp
  if [[ $raw =~ ^[0-9]+$ ]]; then
    printf -v temp_c '%d.%d' $((raw / 1000)) $(((raw % 1000) / 100))
  else
    temp_c="?"
  fi
}

read_vcgencmd() {
  local name=$1 prefix=$2 out
  out=$(vcgencmd "$name" 2>/dev/null) || out=""
  out=${out//[$'\r\n']/}
  out=${out#"$prefix"}
  printf -v "$3" '%s' "${out:-?}"
}

read_uap_stations() {
  local dump line
  station_count=0
  dump=$(iw dev uap0 station dump 2>/dev/null) || dump=""
  while IFS= read -r line; do
    case "$line" in
      'Station '*) station_count=$((station_count + 1)) ;;
    esac
  done <<< "$dump"
}

kernel_snapshot() {
  local out
  out=$(dmesg --time-format=raw 2>/dev/null \
    | awk 'tolower($0) ~ /brcmf|ieee80211|wlan|uap|watchdog|under-voltage|voltage|throttl|panic|oops|oom|reset/ {
        buf[++n] = $0
      } END {
        start = (n > 40 ? n - 39 : 1)
        for (i = start; i <= n; i++) print buf[i]
      }' || true)
  printf -v kernel_now '%s' "$out"
}

refresh_slow() {
  nm_state wlan0; wlan_nm=$nm_result
  nm_state uap0; uap_nm=$nm_result
  iw_power_save wlan0; wlan_ps=$iw_ps_result
  iw_power_save uap0; uap_ps=$iw_ps_result
  read_uap_stations
  read_vcgencmd measure_volts "volt=" board_volts
  read_vcgencmd get_rsts "get_rsts=" board_rsts

  gateway=none
  while read -r r1 r2 r3 _; do
    if [ "$r1" = "default" ] && [ "$r2" = "via" ]; then
      gateway=$r3
      break
    fi
  done <<< "$(ip route show default dev wlan0 2>/dev/null)"

  wlan_ip="-"
  local -a ip_fields
  while read -r -a ip_fields; do
    [ "${#ip_fields[@]}" -ge 4 ] || continue
    if [ "${ip_fields[1]:-}" = "wlan0" ] && [ "${ip_fields[2]:-}" = "inet" ]; then
      wlan_ip=${ip_fields[3]}
      break
    fi
  done <<< "$(ip -4 -o addr show dev wlan0 2>/dev/null)"
}

boot_banner() {
  printf -v ts '%(%Y-%m-%dT%H:%M:%SZ)T' -1
  read_trimmed boot_id /proc/sys/kernel/random/boot_id
  read_vcgencmd get_throttled "throttled=" throttled
  emit "event=boot ts=${ts} boot=${boot_id:0:8} uptime=$(< /proc/uptime) kernel=$(uname -r) rsts=${board_rsts} throttled=${throttled} wlan_ps=${wlan_ps} uap_ps=${uap_ps}"
  kernel_snapshot
  local line
  while IFS= read -r line; do
    [ -n "$line" ] || continue
    emit "event=kmsg ts=${ts} boot=${boot_id:0:8} line=\"${line//\"/\\\"}\""
  done <<< "$kernel_now"
  previous_kernel=$kernel_now
}

refresh_slow
boot_banner
previous_boot=$boot_id
previous_kernel=$kernel_now
sample_count=1

while true; do
  if (( sample_count % SLOW_EVERY == 0 )); then
    refresh_slow
  fi
  sample_count=$((sample_count + 1))

  read_trimmed boot_id /proc/sys/kernel/random/boot_id
  if [ "$boot_id" != "$previous_boot" ]; then
    previous_boot=$boot_id
    refresh_slow
    boot_banner
  fi

  printf -v ts '%(%Y-%m-%dT%H:%M:%SZ)T' -1
  read_trimmed uptime_value /proc/uptime
  read -r load1 load2 load3 _ < /proc/loadavg 2>/dev/null || {
    load1="?"; load2="?"; load3="?"
  }
  read_mission_pid
  read_wireless_quality
  read_uap_neighbors
  read_board_temp
  read_vcgencmd get_throttled "throttled=" throttled
  read_net_stats wlan0 wlan_net
  read_net_stats uap0 uap_net
  gateway_ping=$(ping_result "$gateway")

  line="ts=${ts}"
  line+=" boot=${boot_id:0:8}"
  line+=" uptime=${uptime_value}"
  line+=" load=${load1}/${load2}/${load3}"
  line+=" mission=${mission_pid_value}"
  line+=" wlan=${wlan_nm}"
  line+=" uap=${uap_nm}"
  line+=" wlan_ip=${wlan_ip}"
  line+=" radio=${wlan_radio}"
  line+=" wlan_ps=${wlan_ps}"
  line+=" uap_ps=${uap_ps}"
  line+=" stations=${station_count}"
  line+=" gw=${gateway}"
  line+=" gw_ping=${gateway_ping}"
  line+=" wlan_net=${wlan_net}"
  line+=" uap_net=${uap_net}"
  line+=" uap_arp=${uap_arp}"
  line+=" temp_c=${temp_c}"
  line+=" throttled=${throttled}"
  line+=" volt=${board_volts}"
  line+=" rsts=${board_rsts}"
  emit "$line"

  kernel_snapshot
  if [ "$kernel_now" != "$previous_kernel" ]; then
    while IFS= read -r kline; do
      [ -n "$kline" ] || continue
      case $'\n'"$previous_kernel"$'\n' in
        *$'\n'"$kline"$'\n'*) ;;
        *) emit "event=kmsg ts=${ts} boot=${boot_id:0:8} line=\"${kline//\"/\\\"}\"" ;;
      esac
    done <<< "$kernel_now"
    previous_kernel=$kernel_now
  fi

  sleep "$INTERVAL"
done
