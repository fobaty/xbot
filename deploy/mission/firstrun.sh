#!/usr/bin/env bash
# First-boot provisioning for the XBOT mission computer.
#
# `provision-sd.sh` copies this file and the deployment bundle onto the boot
# partition and appends a `systemd.run` hook to cmdline.txt. The hook runs once,
# installs the service, removes itself from the kernel command line and reboots
# into the normal system.

set -euo pipefail

BOOT_DIR=$(if [[ -d /boot/firmware ]]; then printf '/boot/firmware'; else printf '/boot'; fi)
PAYLOAD="${BOOT_DIR}/xbot-mission"
LOG_TAG=xbot-firstrun

log() { printf '%s: %s\n' "${LOG_TAG}" "$*"; }

if [[ ${EUID} -ne 0 ]]; then
  log "must run as root"
  exit 1
fi

if [[ ! -f ${PAYLOAD}/install.sh ]]; then
  log "missing payload at ${PAYLOAD}"
  exit 1
fi

log "installing from ${PAYLOAD}"
XBOT_FIRSTRUN=1 bash "${PAYLOAD}/install.sh"

log "removing the one-shot kernel command line hook"
CMDLINE="${BOOT_DIR}/cmdline.txt"
if [[ -f ${CMDLINE} ]]; then
  sed -i -E 's/ ?systemd\.run=[^ ]+//g; s/ ?systemd\.run_success_action=[^ ]+//g; s/ ?systemd\.unit=kernel-command-line\.target//g' "${CMDLINE}"
fi

rm -f "${BOOT_DIR}/firstrun.sh"
rm -rf "${PAYLOAD}"
sync

log "provisioning complete; rebooting"
systemctl reboot
