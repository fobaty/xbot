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
MAP_BINARY="${SOURCE_DIR}/xbot-map"
CONFIG_DIR=/etc/xbot
DATA_DIR=/opt/xbot
LIB_DIR=/usr/local/lib/xbot
MAPS_DIR=/var/lib/xbot/maps
SYSTEMD_DIR=/etc/systemd/system

if [[ ! -x ${BINARY} ]]; then
  echo "missing ${BINARY}; run build.sh and copy the bundle" >&2
  exit 1
fi
if [[ ! -x ${MAP_BINARY} ]]; then
  echo "missing ${MAP_BINARY}; run build.sh and copy the bundle" >&2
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

# NetworkManager is the only backend the Wi-Fi manager drives. A fresh image can
# still have the radio soft-blocked or wlan0 unmanaged, which looks like a
# broken hotspot, so put both into a known state before the units start.
prepare_network() {
  local tries=0
  # The first-boot hook runs before multi-user.target, so NetworkManager is not
  # available yet. The reboot that follows starts it and the network units.
  if [[ ${XBOT_FIRSTRUN:-0} == 1 ]]; then
    return 0
  fi
  if ! command -v systemctl >/dev/null 2>&1; then
    return 0
  fi
  if ! command -v nmcli >/dev/null 2>&1; then
    log "warning: nmcli not found; install NetworkManager to use the Wi-Fi manager"
    return 0
  fi
  until systemctl is-active --quiet NetworkManager 2>/dev/null; do
    tries=$((tries + 1))
    if [[ ${tries} -ge 10 ]]; then
      log "warning: NetworkManager is not running; the Wi-Fi manager will not start"
      return 0
    fi
    sleep 1
  done
  if command -v rfkill >/dev/null 2>&1; then
    rfkill unblock wifi >/dev/null 2>&1 || true
  fi
  nmcli radio wifi on >/dev/null 2>&1 || log "warning: could not enable the Wi-Fi radio"
  if nmcli -t -f DEVICE,STATE device status 2>/dev/null | grep -qx 'wlan0:unmanaged'; then
    if nmcli device set wlan0 managed yes >/dev/null 2>&1; then
      log "handed wlan0 to NetworkManager"
    else
      log "warning: wlan0 is unmanaged; remove it from NetworkManager's unmanaged list"
    fi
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

# The INMP441 microphone and MAX98357A amplifier are I2S slaves on one shared
# clock pair: the Pi drives BCLK on GPIO18 and LRCLK on GPIO19, the mic drives
# DIN on GPIO20 and the amp takes DOUT on GPIO21; SD_MODE is on GPIO16. The
# stock adau7002-simple overlay is capture-only and the stock max98357a overlay
# is playback-only, so neither can occupy the single I2S port for both ends.
# xbot-audio.dts pairs the in-tree googlevoicehat codec, which has both streams
# and SD_MODE control without a control bus, under simple-audio-card, keeping
# the card name xbotmic and the ALSA device independent of card order. Onboard
# audio is switched off so this card is the only I2S device.
configure_audio() {
  local boot
  boot=$(boot_dir)
  local config="${boot}/config.txt"
  if [[ ! -f ${config} ]]; then
    log "warning: ${config} not found; enable the I2S audio card manually"
    return 0
  fi
  local changed=0
  # A stock image enables snd_bcm2835 with `dtparam=audio=on`. Flip that line in
  # place so config.txt keeps one audio setting instead of two contradictory
  # ones; only append when the image has no audio dtparam at all.
  if grep -q '^dtparam=audio=on' "${config}"; then
    sed -i 's/^dtparam=audio=on$/dtparam=audio=off/' "${config}"
    changed=1
  elif ! grep -q '^dtparam=audio=off' "${config}"; then
    printf '\n# XBOT: onboard audio off; the I2S card carries microphone and amplifier\ndtparam=audio=off\n' >>"${config}"
    changed=1
  fi
  local overlay="${boot}/overlays/xbot-audio.dtbo"
  local source="${SOURCE_DIR}/xbot-audio.dts"
  local overlay_ready=0
  if [[ -f ${overlay} ]]; then
    overlay_ready=1
  fi
  if command -v dtc >/dev/null 2>&1 && [[ -f ${source} ]]; then
    local compiled="${overlay}.tmp"
    if dtc -@ -q -I dts -O dtb -o "${compiled}" "${source}"; then
      if [[ ! -f ${overlay} ]] || ! cmp -s "${compiled}" "${overlay}"; then
        mv "${compiled}" "${overlay}"
        changed=1
      else
        rm -f "${compiled}"
      fi
      overlay_ready=1
    else
      rm -f "${compiled}"
      log "warning: failed to compile xbot-audio.dts; keeping the existing audio configuration"
    fi
  elif [[ ${overlay_ready} -eq 0 ]]; then
    log "warning: dtc or xbot-audio.dts missing; keeping the existing audio configuration"
  fi
  # Never point config.txt at a missing overlay: a compile failure must leave
  # the microphone card working instead of breaking audio until the next fix.
  if [[ ${overlay_ready} -eq 1 ]]; then
    if grep -q '^dtoverlay=adau7002-simple' "${config}"; then
      sed -i -E \
        -e 's/^# XBOT: I2S microphone.*/# XBOT: I2S audio, GPIO18 BCLK \/ GPIO19 LRCLK \/ GPIO20 DIN \/ GPIO21 DOUT \/ GPIO16 SD_MODE/' \
        -e 's/^dtoverlay=adau7002-simple.*/dtoverlay=xbot-audio/' "${config}"
      changed=1
    elif ! grep -q '^dtoverlay=xbot-audio' "${config}"; then
      printf '# XBOT: I2S audio, GPIO18 BCLK / GPIO19 LRCLK / GPIO20 DIN / GPIO21 DOUT / GPIO16 SD_MODE\ndtoverlay=xbot-audio\n' >>"${config}"
      changed=1
    fi
  fi
  if [[ ${changed} -eq 1 ]]; then
    log "configured the I2S audio card on GPIO16/18/19/20/21; reboot required"
  fi
  if ! command -v arecord >/dev/null 2>&1 || ! command -v aplay >/dev/null 2>&1; then
    log "warning: arecord or aplay not found; install alsa-utils"
  fi
  if ! command -v mpg123 >/dev/null 2>&1; then
    log "warning: mpg123 not found; radio playback will report an error"
  fi
  if ! command -v espeak-ng >/dev/null 2>&1; then
    log "warning: espeak-ng not found; speech playback will report an error"
  fi
}

# The BQ34Z100-G1 pack gauge hangs on I2C1 (GPIO2 SDA, GPIO3 SCL) at 0x55 and
# the mission service reads it for the Settings card. Stock images leave the
# arm I2C dtparam commented out, so flip that line in place and append the
# dtparam only when the image has none at all.
configure_i2c() {
  local boot
  boot=$(boot_dir)
  local config="${boot}/config.txt"
  if [[ ! -f ${config} ]]; then
    log "warning: ${config} not found; enable I2C1 for the battery gauge manually"
    return 0
  fi
  local changed=0
  if grep -q '^#dtparam=i2c_arm=on' "${config}"; then
    sed -i 's/^#dtparam=i2c_arm=on$/dtparam=i2c_arm=on/' "${config}"
    changed=1
  elif ! grep -q '^dtparam=i2c_arm=on' "${config}"; then
    printf '\n# XBOT: BQ34Z100-G1 battery gauge on I2C1, GPIO2/GPIO3 at 0x55\ndtparam=i2c_arm=on\n' >>"${config}"
    changed=1
  fi
  # The bus device node only appears once i2c-dev is loaded; images do not load
  # it by default, and the service opens /dev/i2c-1 directly.
  local modules_load=/etc/modules-load.d/xbot-i2c.conf
  if [[ ! -f ${modules_load} ]] || ! grep -qx 'i2c-dev' "${modules_load}"; then
    install -d -m 0755 /etc/modules-load.d
    printf '# XBOT: /dev/i2c-1 for the BQ34Z100-G1 battery gauge\n%s\n' i2c-dev >"${modules_load}"
    chmod 0644 "${modules_load}"
    changed=1
  fi
  modprobe -q i2c-dev 2>/dev/null || true
  if [[ ${changed} -eq 1 ]]; then
    log "enabled I2C1 for the battery gauge; reboot required"
  fi
}

# The LiDAR adapter is a CP2102 and the only such device on the robot, so the
# VID/PID pair is the whole match. A serial-number match replaces it if a second
# adapter ever appears; docs/wiring.md owns the connection facts.
configure_lidar() {
  local rule=/etc/udev/rules.d/99-xbot-lidar.rules
  local wanted='SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="xbot-lidar", MODE="0660", GROUP="dialout"'
  install -d -m 0755 /etc/udev/rules.d
  if [[ ! -f ${rule} ]] || ! grep -qF "${wanted}" "${rule}"; then
    printf '# XBOT 360-degree LiDAR adapter; docs/lidar.md\n%s\n' "${wanted}" >"${rule}"
    chmod 0644 "${rule}"
    if command -v udevadm >/dev/null 2>&1; then
      udevadm control --reload-rules || true
      udevadm trigger --subsystem-match=tty || true
    fi
    log "installed the /dev/xbot-lidar udev rule"
  fi
}

install -d -m 0755 "${DATA_DIR}" "${CONFIG_DIR}" "${LIB_DIR}" "${SYSTEMD_DIR}"
install -d -m 0755 "${MAPS_DIR}"
install -m 0755 "${BINARY}" /usr/local/bin/xbot-mission
install -m 0755 "${MAP_BINARY}" /usr/local/bin/xbot-map
install -m 0755 "${SOURCE_DIR}/wifi_hotspot_manager.sh" "${LIB_DIR}/wifi_hotspot_manager.sh"
install -m 0755 "${SOURCE_DIR}/network_debug.sh" "${LIB_DIR}/network_debug.sh"
if [[ -f ${SOURCE_DIR}/README.md ]]; then
  install -m 0644 "${SOURCE_DIR}/README.md" "${DATA_DIR}/README.md"
fi
install -m 0644 "${SOURCE_DIR}/xbot-mission.service" "${SYSTEMD_DIR}/xbot-mission.service"
install -m 0644 "${SOURCE_DIR}/xbot-wifi.service" "${SYSTEMD_DIR}/xbot-wifi.service"
install -m 0644 "${SOURCE_DIR}/xbot-wifi-watchdog.service" "${SYSTEMD_DIR}/xbot-wifi-watchdog.service"
install -m 0644 "${SOURCE_DIR}/xbot-net-debug.service" "${SYSTEMD_DIR}/xbot-net-debug.service"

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
bind = "0.0.0.0:443"
password = "${password}"
tls_names = ["xbot.local", "localhost", "192.168.11.1", "127.0.0.1"]

[link]
device = "/dev/serial0"

[lidar]
device = "/dev/xbot-lidar"

[audio]
enabled = true
device = "plughw:CARD=xbotmic,DEV=0"

[camera]
enabled = false
device = "0"
still_command = "rpicam-still"
video_command = "rpicam-vid"
directory = "/var/lib/xbot/recordings/camera"

[ui]
name = "XBOT"

[gauge]
enabled = true
device = "/dev/i2c-1"
address = 0x55

[wifi_monitor]
interface = ""
scan_seconds = 8
EOF
  chmod 0600 "${CONFIG_DIR}/mission.toml"
  log "created ${CONFIG_DIR}/mission.toml with a generated web password"
fi

# Older installs bound plain HTTP on 8080. Move only that exact default to the
# HTTPS port so custom bind addresses are left alone.
if grep -qx 'bind = "0.0.0.0:8080"' "${CONFIG_DIR}/mission.toml"; then
  sed -i 's/^bind = "0\.0\.0\.0:8080"$/bind = "0.0.0.0:443"/' "${CONFIG_DIR}/mission.toml"
  chmod 0600 "${CONFIG_DIR}/mission.toml"
  log "moved the web UI from port 8080 to HTTPS port 443 in ${CONFIG_DIR}/mission.toml"
fi

configure_uart
configure_lidar
configure_audio
configure_i2c
prepare_network

password=$(sed -n 's/^password = "\(.*\)"$/\1/p' "${CONFIG_DIR}/mission.toml" | head -n 1)
ap_ssid=$(sed -n 's/^SSID=\(.*\)$/\1/p' "${CONFIG_DIR}/network.conf" | head -n 1)
ap_password=$(sed -n 's/^PASS=\(.*\)$/\1/p' "${CONFIG_DIR}/network.conf" | head -n 1)
ap_gateway=$(sed -n 's/^GATEWAY=\(.*\)$/\1/p' "${CONFIG_DIR}/network.conf" | head -n 1)
ap_gateway=${ap_gateway:-192.168.11.1}

# Report the mode the manager selected, so the serial console and the SSH
# session show whether the robot joined an uplink or serves its own AP.
report_network() {
  local ssid=$1 gateway=$2 active uplink
  command -v nmcli >/dev/null 2>&1 || return 0
  active=$(nmcli -t -f NAME,DEVICE connection show --active 2>/dev/null || true)
  if [[ -n ${active} ]] && grep -qF "${ssid}:" <<<"${active}"; then
    log "access point:   ${ssid} on $(grep -F "${ssid}:" <<<"${active}" | head -n 1 | cut -d: -f2) (${gateway})"
  fi
  uplink=$(awk -F: -v ssid="${ssid}" '$1 != ssid && $2 == "wlan0" { print $1; exit }' <<<"${active}")
  if [[ -n ${uplink} ]]; then
    log "uplink:         ${uplink} on wlan0"
  fi
}

if command -v systemctl >/dev/null 2>&1; then
  systemctl daemon-reload
  systemctl enable xbot-wifi.service >/dev/null
  systemctl enable xbot-wifi-watchdog.service >/dev/null
  systemctl enable xbot-mission.service >/dev/null
  # The first-boot hook runs before multi-user.target and reboots at the end,
  # so the enabled units start with the new UART on the next boot.
  if [[ ${XBOT_FIRSTRUN:-0} != 1 ]]; then
    systemctl restart xbot-wifi.service || log "warning: xbot-wifi failed; see journalctl -u xbot-wifi"
    systemctl restart xbot-wifi-watchdog.service || log "warning: the Wi-Fi watchdog failed to start"
    systemctl restart xbot-mission.service
  fi
  report_network "${ap_ssid}" "${ap_gateway}"
fi

log "installed. Web UI: https://<robot-ip>"
log "web password:   ${password}"
log "local CA:       /var/lib/xbot/tls/ca.pem (trust it on clients)"
log "AP:             ${ap_ssid} / ${ap_password}"
log "config:         ${CONFIG_DIR}/mission.toml (mode 0600)"
if [[ ${XBOT_FIRSTRUN:-0} != 1 ]]; then
  log "if the UART was just enabled, reboot before starting a powered run"
fi
