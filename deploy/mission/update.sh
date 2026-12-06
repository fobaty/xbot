#!/usr/bin/env bash
# Fast update loop for the mission computer: cross-builds the embedded-UI
# binary and replaces it on a running Pi over SSH.

set -euo pipefail

SOURCE_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)

usage() {
  cat <<'EOF'
Usage: ./deploy/mission/update.sh <user@host> [options]

Fast mode replaces /usr/local/bin/xbot-mission and restarts the service.
Configuration in /etc/xbot is not touched.

  --no-build   reuse deploy/mission/bundle/xbot-mission
  --full       sync the whole bundle and run install.sh (unit or
               wifi_hotspot_manager.sh changes)
  -h, --help   show this help

The host can also come from XBOT_PI. Use an ~/.ssh/config alias to avoid
repeating user and address.
EOF
}

host=${XBOT_PI:-}
ssh_cmd=${XBOT_SSH:-ssh}
mode=fast
build=1
for arg in "$@"; do
  case ${arg} in
    --no-build) build=0 ;;
    --full) mode=full ;;
    -h | --help)
      usage
      exit 0
      ;;
    -*)
      echo "unknown option: ${arg}" >&2
      usage >&2
      exit 1
      ;;
    *)
      if [[ -n ${host} ]]; then
        echo "unexpected argument: ${arg}" >&2
        exit 1
      fi
      host=${arg}
      ;;
  esac
done

if [[ -z ${host} ]]; then
  usage >&2
  exit 1
fi

binary="${SOURCE_DIR}/bundle/xbot-mission"

if [[ ${build} -eq 1 ]]; then
  "${SOURCE_DIR}/build.sh"
elif [[ ! -f ${binary} ]]; then
  echo "missing ${binary}; run without --no-build" >&2
  exit 1
fi

if command -v sha256sum >/dev/null 2>&1; then
  sha=$(sha256sum "${binary}" | cut -d ' ' -f 1)
else
  sha=$(shasum -a 256 "${binary}" | cut -d ' ' -f 1)
fi
echo "deploying ${binary} (${sha:0:12}) to ${host}"

if [[ ${mode} == full ]]; then
  rsync -az --delete "${SOURCE_DIR}/bundle/" "${host}:/tmp/xbot-bundle/"
  "${ssh_cmd}" "${host}" 'cd /tmp/xbot-bundle && sudo ./install.sh'
else
  # The binary goes in over stdin, is verified against the local hash and only
  # then swapped in, so a dropped connection cannot leave a half-written tool.
  # shellcheck disable=SC2029 # the hash must expand locally, once.
  "${ssh_cmd}" "${host}" "set -euo pipefail
    tmp=\$(mktemp)
    trap 'rm -f \"\$tmp\"' EXIT
    cat >\"\$tmp\"
    printf '%s  %s\n' '${sha}' \"\$tmp\" | sha256sum -c --quiet
    sudo install -m 0755 \"\$tmp\" /usr/local/bin/xbot-mission
    sudo systemctl restart xbot-mission" <"${binary}"

  # shellcheck disable=SC2016 # $(seq) must run on the Pi, not here.
  "${ssh_cmd}" "${host}" 'for _ in $(seq 1 20); do
      if curl -fsS -o /dev/null http://127.0.0.1:8080/healthz; then
        echo "xbot-mission is up"
        exit 0
      fi
      sleep 0.5
    done
    echo "xbot-mission did not answer on 127.0.0.1:8080" >&2
    exit 1'
fi
