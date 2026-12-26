#!/usr/bin/env bash
# Pulls recorded 50 Hz motion runs from the mission computer for offline
# xbot-metrics analysis.

set -euo pipefail

usage() {
  cat <<'EOF'
Usage: ./deploy/mission/pull-runs.sh <user@host> [dest-dir]

Copies motion-*.jsonl from /var/lib/xbot/motion-runs on the Pi into dest-dir
(default: ./runs). The host can also come from XBOT_PI.

Example:
  ./deploy/mission/pull-runs.sh pi@xbot.local runs/latest
  XBOT_PI=pi@xbot.local ./deploy/mission/pull-runs.sh
EOF
}

host=${XBOT_PI:-}
dest=./runs
for arg in "$@"; do
  case ${arg} in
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
      if [[ -z ${host} ]]; then
        host=${arg}
      elif [[ ${dest} == ./runs ]]; then
        dest=${arg}
      else
        echo "unexpected argument: ${arg}" >&2
        usage >&2
        exit 1
      fi
      ;;
  esac
done

if [[ -z ${host} ]]; then
  usage >&2
  exit 1
fi

mkdir -p "${dest}"
rsync -az \
  --include='motion-*.jsonl' \
  --exclude='*' \
  "${host}:/var/lib/xbot/motion-runs/" "${dest}/"

count=$(find "${dest}" -maxdepth 1 -type f -name 'motion-*.jsonl' | wc -l | tr -d ' ')
echo "pulled ${count} motion run(s) into ${dest}"
