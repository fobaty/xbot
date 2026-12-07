#!/usr/bin/env bash
# Installs the XBOT mission service on a clean 64-bit Raspberry Pi OS.
#
#   curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh | sudo bash
#
# The bundle is downloaded from the repository's frozen release directory,
# verified against SHA256SUMS and handed to install.sh. There is no licence
# step, no account and no interactive prompt.
#
# Options:
#   --version VERSION   release to install (default 0.1.2)
#   --url BASE_URL      directory that holds the tarball and SHA256SUMS
#   --archive FILE      install a copied tarball; SHA256SUMS must sit next to it
#   --token TOKEN       GitHub token for a private repository (or set
#                       XBOT_MISSION_TOKEN)

set -euo pipefail

DEFAULT_VERSION=0.1.2
VERSION=${XBOT_MISSION_VERSION:-${DEFAULT_VERSION}}
BASE_URL=${XBOT_MISSION_BASE_URL:-}
TOKEN=${XBOT_MISSION_TOKEN:-}
ARCHIVE_PATH=
WORK=

usage() {
  cat <<'EOF'
usage: bootstrap.sh [--version VERSION] [--url BASE_URL] [--archive FILE] [--token TOKEN]

  --version  release version to install (default 0.1.2)
  --url      base URL that holds the tarball and SHA256SUMS
             (default: the repository release directory for VERSION)
  --archive  install a tarball already copied to this machine; its SHA256SUMS
             must sit in the same directory
  --token    GitHub token used to read a private repository
             (default: XBOT_MISSION_TOKEN)
EOF
}

die() {
  printf 'xbot-bootstrap: %s\n' "$*" >&2
  exit 1
}

while [[ $# -gt 0 ]]; do
  case $1 in
    --version)
      VERSION=${2:?--version needs a value}
      shift 2
      ;;
    --url)
      BASE_URL=${2:?--url needs a value}
      shift 2
      ;;
    --archive)
      ARCHIVE_PATH=${2:?--archive needs a value}
      shift 2
      ;;
    --token)
      TOKEN=${2:?--token needs a value}
      shift 2
      ;;
    --help | -h)
      usage
      exit 0
      ;;
    *)
      usage >&2
      die "unknown argument: $1"
      ;;
  esac
done

ARCHIVE=xbot-mission-${VERSION}-aarch64.tar.gz
BASE_URL=${BASE_URL:-https://raw.githubusercontent.com/fobaty/xbot/main/releases/mission/v${VERSION}}

[[ ${EUID} -eq 0 ]] || die "run this installer as root (use sudo)"
[[ $(uname -s) == Linux ]] || die "this installer runs on Raspberry Pi OS, not on $(uname -s)"
case $(uname -m) in
  aarch64 | arm64) ;;
  *) die "a 64-bit Raspberry Pi OS is required (found $(uname -m))" ;;
esac

for tool in curl tar sha256sum systemctl nmcli; do
  command -v "${tool}" >/dev/null 2>&1 || die "missing ${tool}"
done
if ! systemctl is-enabled --quiet NetworkManager 2>/dev/null \
  && ! systemctl is-active --quiet NetworkManager 2>/dev/null; then
  die "NetworkManager is not enabled; use Raspberry Pi OS Bookworm or later"
fi

WORK=$(mktemp -d)
trap 'rm -rf "${WORK}"' EXIT

fetch() {
  local url=$1 dest=$2
  if [[ -n ${TOKEN} ]]; then
    curl -fsSL --retry 3 --retry-delay 2 \
      -H "Authorization: Bearer ${TOKEN}" -o "${dest}" "${url}"
  else
    curl -fsSL --retry 3 --retry-delay 2 -o "${dest}" "${url}"
  fi
}

if [[ -n ${ARCHIVE_PATH} ]]; then
  [[ -f ${ARCHIVE_PATH} ]] || die "no such archive: ${ARCHIVE_PATH}"
  ARCHIVE=$(basename -- "${ARCHIVE_PATH}")
  sums="$(dirname -- "${ARCHIVE_PATH}")/SHA256SUMS"
  [[ -f ${sums} ]] || die "missing SHA256SUMS next to ${ARCHIVE_PATH}"
  cp -- "${ARCHIVE_PATH}" "${WORK}/${ARCHIVE}"
  cp -- "${sums}" "${WORK}/SHA256SUMS"
else
  printf 'xbot-bootstrap: downloading %s/%s\n' "${BASE_URL}" "${ARCHIVE}"
  fetch "${BASE_URL}/${ARCHIVE}" "${WORK}/${ARCHIVE}"
  fetch "${BASE_URL}/SHA256SUMS" "${WORK}/SHA256SUMS"
fi

expected=$(awk -v name="${ARCHIVE}" '$2 == name || $2 == "*" name { print tolower($1); exit }' \
  "${WORK}/SHA256SUMS")
[[ -n ${expected} ]] || die "SHA256SUMS does not list ${ARCHIVE}"
actual=$(sha256sum "${WORK}/${ARCHIVE}" | awk '{ print $1 }')
[[ ${actual} == "${expected}" ]] || die "checksum mismatch for ${ARCHIVE}"

tar -xzf "${WORK}/${ARCHIVE}" -C "${WORK}"
[[ -x ${WORK}/bundle/xbot-mission ]] || die "the archive has no bundle/xbot-mission"
[[ -f ${WORK}/bundle/install.sh ]] || die "the archive has no bundle/install.sh"

bash "${WORK}/bundle/install.sh"

printf '\n'
printf 'xbot-bootstrap: installed. Reboot once so the UART overlay takes effect.\n'
printf 'xbot-bootstrap: the web UI then listens on http://<robot-ip>:8080\n'
