#!/usr/bin/env bash
# Installs the XBOT mission service and Wi-Fi manager on a Raspberry Pi.
# Safe to re-run: existing configuration and secrets are preserved.

set -euo pipefail

if [[ ${EUID} -ne 0 ]]; then
  echo "install.sh must run as root (use sudo)" >&2
  exit 1
fi

SOURCE_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
BINARY="${SOURCE_DIR}/xbot-mission"
CONFIG_DIR=/etc/xbot
DATA_DIR=/opt/xbot
LIB_DIR=/usr/local/lib/xbot
SYSTEMD_DIR=/etc/systemd/system

if [[ ! -x ${BINARY} ]]; then
  echo "missing ${BINARY}; run build.sh and copy the bundle" >&2
  exit 1
fi

log() { printf 'xbot-install: %s\n' "$*"; }

random_secret() {
  local length=${1:-24}
  if command -v openssl >/dev/null 2>&1; then
    openssl rand -hex "$((length / 2 + 1))" | cut -c "1-${length}"
  else
    tr -dc 'A-Za-z0-9' </dev/urandom | head -c "${length}" || true
  fi
}

boot_dir() {
  if [[ -d /boot/firmware ]]; then
    printf '/boot/firmware'
  else
    printf '/boot'
  fi
}

configure_uart() {
  local boot
  boot=$(boot_dir)
  local config="${boot}/config.txt"
  local cmdline="${boot}/cmdline.txt"

  if [[ -f ${config} ]]; then
    local changed=0
    if ! grep -q '^enable_uart=1' "${config}"; then
      printf '\n# XBOT mission link on GPIO14/15\nenable_uart=1\n' >>"${config}"
      changed=1
    fi
    if ! grep -q '^dtoverlay=disable-bt' "${config}"; then
      printf 'dtoverlay=disable-bt\n' >>"${config}"
      changed=1
    fi
    if [[ ${changed} -eq 1 ]]; then
      log "enabled the primary UART and disabled Bluetooth; reboot required"
    fi
  else
    log "warning: ${config} not found; enable the UART manually"
  fi

  if [[ -f ${cmdline} ]] && grep -q 'console=serial0' "${cmdline}"; then
    sed -i -E 's/ ?console=serial0,[0-9]+//g' "${cmdline}"
    log "removed the serial console from the kernel command line"
  fi
}

install -d -m 0755 "${DATA_DIR}" "${CONFIG_DIR}" "${LIB_DIR}" "${SYSTEMD_DIR}"
install -m 0755 "${BINARY}" /usr/local/bin/xbot-mission
install -m 0755 "${SOURCE_DIR}/wifi_hotspot_manager.sh" "${LIB_DIR}/wifi_hotspot_manager.sh"
if [[ -f ${SOURCE_DIR}/README.md ]]; then
  install -m 0644 "${SOURCE_DIR}/README.md" "${DATA_DIR}/README.md"
fi
install -m 0644 "${SOURCE_DIR}/xbot-mission.service" "${SYSTEMD_DIR}/xbot-mission.service"
install -m 0644 "${SOURCE_DIR}/xbot-wifi.service" "${SYSTEMD_DIR}/xbot-wifi.service"
install -m 0644 "${SOURCE_DIR}/xbot-wifi-watchdog.service" "${SYSTEMD_DIR}/xbot-wifi-watchdog.service"

write_network_config() {
  local mac suffix
  mac=$(cat /sys/class/net/wlan0/address 2>/dev/null || printf '000000000000')
  suffix=${mac//:/}
  suffix=${suffix: -4}
  suffix=${suffix^^}
  cat >"${CONFIG_DIR}/network.conf" <<EOF
# XBOT network settings. The Wi-Fi manager joins a saved uplink when one is in
# range and serves the access point below only when none answers.
SSID=XBOT_${suffix}
PASS=xBot54321
GATEWAY=192.168.11.1
EOF
  chmod 0600 "${CONFIG_DIR}/network.conf"
  log "created ${CONFIG_DIR}/network.conf"
}

# The pre-clone configuration used AP_SSID/AP_PASSWORD/AP_GATEWAY and a
# WIFI_MODE that the manager no longer reads; keep it as a backup.
if [[ -f ${CONFIG_DIR}/network.conf ]] && ! grep -q '^SSID=' "${CONFIG_DIR}/network.conf"; then
  mv "${CONFIG_DIR}/network.conf" "${CONFIG_DIR}/network.conf.pre-clone"
  write_network_config
fi

if [[ ! -f ${CONFIG_DIR}/network.conf ]]; then
  write_network_config
fi

if [[ ! -f ${CONFIG_DIR}/mission.toml ]]; then
  password=$(random_secret 24)
  cat >"${CONFIG_DIR}/mission.toml" <<EOF
[server]
bind = "0.0.0.0:8080"
password = "${password}"

[link]
device = "/dev/serial0"

[ui]
name = "XBOT"
EOF
  chmod 0600 "${CONFIG_DIR}/mission.toml"
  log "created ${CONFIG_DIR}/mission.toml with a generated web password"
fi

configure_uart

if command -v systemctl >/dev/null 2>&1; then
  systemctl daemon-reload
  systemctl enable xbot-wifi.service >/dev/null
  systemctl enable xbot-wifi-watchdog.service >/dev/null
  systemctl enable xbot-mission.service >/dev/null
  if [[ ${XBOT_FIRSTRUN:-0} != 1 ]]; then
    systemctl restart xbot-wifi.service
    systemctl restart xbot-wifi-watchdog.service
    systemctl restart xbot-mission.service
  fi
fi

password=$(sed -n 's/^password = "\(.*\)"$/\1/p' "${CONFIG_DIR}/mission.toml" | head -n 1)
ap_ssid=$(sed -n 's/^SSID=\(.*\)$/\1/p' "${CONFIG_DIR}/network.conf" | head -n 1)
ap_password=$(sed -n 's/^PASS=\(.*\)$/\1/p' "${CONFIG_DIR}/network.conf" | head -n 1)

log "installed. Web UI: http://<robot-ip>:8080"
log "web password:   ${password}"
log "AP:             ${ap_ssid} / ${ap_password}"
log "config:         ${CONFIG_DIR}/mission.toml (mode 0600)"
if [[ ${XBOT_FIRSTRUN:-0} != 1 ]]; then
  log "if the UART was just enabled, reboot before starting a powered run"
fi
