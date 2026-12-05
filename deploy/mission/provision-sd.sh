#!/usr/bin/env bash
# Prepares an already-flashed Raspberry Pi OS Lite boot partition for the XBOT
# first-boot install. Run this on the workstation after `build.sh`.
#
# Usage:
#   sudo ./provision-sd.sh /Volumes/bootfs
#   sudo ./provision-sd.sh /media/user/bootfs --boot-path /boot   # Bullseye
#
# The default on-device boot path is /boot/firmware (Bookworm and later).

set -euo pipefail

SOURCE_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
MOUNT=${1:-}
BOOT_PATH=/boot/firmware
ENABLE_SSH=0

shift || true
while [[ $# -gt 0 ]]; do
  case "$1" in
    --boot-path)
      BOOT_PATH=${2:?--boot-path needs a value}
      shift 2
      ;;
    --ssh)
      ENABLE_SSH=1
      shift
      ;;
    *)
      echo "unknown argument: $1" >&2
      exit 2
      ;;
  esac
done

if [[ -z ${MOUNT} ]]; then
  echo "usage: $0 /path/to/boot-partition [--boot-path /boot/firmware] [--ssh]" >&2
  exit 2
fi
if [[ ! -f ${MOUNT}/config.txt || ! -f ${MOUNT}/cmdline.txt ]]; then
  echo "${MOUNT} does not look like a Raspberry Pi boot partition" >&2
  exit 1
fi

BUNDLE="${SOURCE_DIR}/bundle"
if [[ ! -x ${BUNDLE}/xbot-mission ]]; then
  echo "missing ${BUNDLE}/xbot-mission; run ./build.sh first" >&2
  exit 1
fi

echo "copying bundle to ${MOUNT}/xbot-mission"
rm -rf "${MOUNT}/xbot-mission"
cp -R "${BUNDLE}" "${MOUNT}/xbot-mission"
install -m 0755 "${SOURCE_DIR}/firstrun.sh" "${MOUNT}/firstrun.sh"

CMDLINE="${MOUNT}/cmdline.txt"
if grep -q 'systemd.run=' "${CMDLINE}"; then
  echo "cmdline.txt already contains a systemd.run hook; leaving it alone"
else
  current=$(tr -d '\n' <"${CMDLINE}")
  printf '%s systemd.run=%s/firstrun.sh systemd.run_success_action=reboot systemd.unit=kernel-command-line.target\n' \
    "${current}" "${BOOT_PATH%/}" >"${CMDLINE}"
fi

if [[ ${ENABLE_SSH} -eq 1 ]]; then
  touch "${MOUNT}/ssh"
fi

sync
echo "provisioned. Eject the card, boot the Pi, and wait for the reboot."
echo "The web password and AP credentials are printed to the serial console"
echo "and stored in /etc/xbot/ after first boot."
