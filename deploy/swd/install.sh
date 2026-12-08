#!/usr/bin/env bash
# Installs the SWD flashing path for the Pico 2 W and the STM32F103 on a Raspberry Pi.
# Safe to re-run: packages, SPI and the spidev link are idempotent.

set -euo pipefail

if [[ ${EUID} -ne 0 ]]; then
  echo "install.sh must run as root (use sudo)" >&2
  exit 1
fi

WITH_PROBE_RS=0
for arg in "$@"; do
  case ${arg} in
    --with-probe-rs) WITH_PROBE_RS=1 ;;
    -h | --help)
      echo "usage: sudo ./install.sh [--with-probe-rs]" >&2
      echo "  --with-probe-rs  also install the probe-rs CLI for connection and memory inspection" >&2
      exit 0
      ;;
    *)
      echo "unknown argument: ${arg}" >&2
      exit 2
      ;;
  esac
done

PROBE_RS_VERSION=${PROBE_RS_VERSION:-0.32.0}
OPENOCD_SCRIPTS=/usr/share/openocd/scripts
SPIDEV=/dev/spidev0.0
TMPFILES_RULE=/etc/tmpfiles.d/xbot-spidev-swd.conf

log() { printf 'xbot-swd-install: %s\n' "$*"; }

# OpenOCD carries the linuxspidev adapter and the RP2350 target. Distributions
# ship it in different versions, so the capability is checked instead of a
# version number: an old build fails later with a confusing adapter error.
log "installing openocd"
apt-get update -qq
apt-get install -y -qq openocd >/dev/null

adapter_list=$(openocd -c "adapter list" 2>&1 || true)
if ! grep -qw linuxspidev <<<"${adapter_list}"; then
  echo "openocd has no linuxspidev adapter; install a newer build" >&2
  exit 1
fi

if [[ ! -f ${OPENOCD_SCRIPTS}/target/rp2350.cfg ]]; then
  echo "openocd has no RP2350 target script in ${OPENOCD_SCRIPTS}; install a newer build" >&2
  exit 1
fi

if [[ ! -f ${OPENOCD_SCRIPTS}/target/stm32f1x.cfg ]]; then
  echo "openocd has no STM32F1 target script in ${OPENOCD_SCRIPTS}; install a newer build" >&2
  exit 1
fi

# SPI0 must be enabled before /dev/spidev0.0 exists; raspi-config handles the
# firmware overlays and is present only on Raspberry Pi OS.
if [[ ! -c ${SPIDEV} ]]; then
  if command -v raspi-config >/dev/null 2>&1; then
    log "enabling SPI0"
    raspi-config nonint do_spi 0
    log "SPI enabled: reboot required before ${SPIDEV} appears"
  else
    echo "${SPIDEV} is missing and raspi-config is not available; enable SPI0 manually" >&2
    exit 1
  fi
fi

# probe-rs only lists spidev_swd* links, so the bit-bang device needs a stable
# alias. udev does not create it on this platform; tmpfiles runs after devtmpfs
# and is idempotent across reboots.
log "linking ${SPIDEV} to /dev/spidev_swd0"
printf 'L+ /dev/spidev_swd0 - - - - %s\n' "${SPIDEV}" >"${TMPFILES_RULE}"
systemd-tmpfiles --create "${TMPFILES_RULE}"

if [[ ${WITH_PROBE_RS} -eq 1 ]]; then
  case $(uname -m) in
    aarch64) TRIPLE=aarch64-unknown-linux-gnu ;;
    x86_64) TRIPLE=x86_64-unknown-linux-gnu ;;
    *)
      echo "no probe-rs release for $(uname -m)" >&2
      exit 1
      ;;
  esac
  TARBALL=/var/tmp/probe-rs-tools-${PROBE_RS_VERSION}.tar.xz
  log "installing probe-rs ${PROBE_RS_VERSION} (${TRIPLE})"
  curl -fsSL -o "${TARBALL}" \
    "https://github.com/probe-rs/probe-rs/releases/download/v${PROBE_RS_VERSION}/probe-rs-tools-${TRIPLE}.tar.xz"
  tar -xJf "${TARBALL}" -C /var/tmp
  install -m 0755 "/var/tmp/probe-rs-tools-${TRIPLE}/probe-rs" /usr/local/bin/probe-rs
  rm -rf "${TARBALL}" "/var/tmp/probe-rs-tools-${TRIPLE}"
fi

log "done"
log "wire the link as described in docs/flashing.md section 5"
if [[ ! -c ${SPIDEV} ]]; then
  log "reboot now, then rerun: sudo ./install.sh --with-probe-rs"
fi
log "flash the Pico with: deploy/swd/flash-pico.sh <image.elf>"
log "flash the STM32 with: deploy/swd/flash-stm32.sh <image.bin> (hold the power button)"
