#!/usr/bin/env bash
# Cross-builds the mission service for the Raspberry Pi and assembles the
# deployment bundle consumed by provision-sd.sh or install.sh.

set -euo pipefail

SOURCE_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd -- "${SOURCE_DIR}/../.." && pwd)
TARGET=${XBOT_TARGET:-aarch64-unknown-linux-musl}
BUNDLE="${SOURCE_DIR}/bundle"
DIST="${SOURCE_DIR}/dist"

cd "${ROOT}"

version=$(sed -n 's/^version = "\(.*\)"$/\1/p' app/xbot-mission/Cargo.toml | head -n 1)
if [[ -z ${version} ]]; then
  echo "cannot read the xbot-mission version" >&2
  exit 1
fi

host_os=$(uname -s)
host_arch=$(uname -m)
if [[ ${host_os} == Linux && ${host_arch} == aarch64* ]]; then
  echo "native aarch64 build"
  cargo build -p xbot-mission -p xbot-map --release
  built="${ROOT}/target/release/xbot-mission"
  map="${ROOT}/target/release/xbot-map"
else
  if ! rustup target list --installed 2>/dev/null | grep -qx "${TARGET}"; then
    echo "missing Rust target ${TARGET}; run: rustup target add ${TARGET}" >&2
    exit 1
  fi

  if [[ -n ${XBOT_LINKER:-} ]]; then
    linker=${XBOT_LINKER}
  elif command -v aarch64-linux-gnu-gcc >/dev/null 2>&1; then
    linker=$(command -v aarch64-linux-gnu-gcc)
  elif command -v zig >/dev/null 2>&1; then
    linker="${SOURCE_DIR}/zig-linker.sh"
  else
    echo "no aarch64 linker found; install zig, aarch64-linux-gnu-gcc," >&2
    echo "or set XBOT_LINKER" >&2
    exit 1
  fi

  linker_var="CARGO_TARGET_$(printf '%s' "${TARGET}" | tr '[:lower:]-' '[:upper:]_')_LINKER"
  target_env=$(printf '%s' "${TARGET}" | tr '-' '_')
  # Zig supplies the musl startup objects, so rustc's self-contained set would
  # duplicate crt1.o at link time.
  if [[ ${linker} == *zig* ]]; then
    export RUSTFLAGS="${RUSTFLAGS:+${RUSTFLAGS} }-C link-self-contained=no"
    # Crates with C sources (ring) compile through the cc crate, which needs a
    # target C compiler and archiver rather than just the Rust linker.
    export "CC_${target_env}=${SOURCE_DIR}/zig-cc.sh"
    export "AR_${target_env}=${SOURCE_DIR}/zig-ar.sh"
  fi
  echo "cross build for ${TARGET} with ${linker}"
  export "${linker_var}=${linker}"
  cargo build -p xbot-mission -p xbot-map --release --target "${TARGET}"
  built="${ROOT}/target/${TARGET}/release/xbot-mission"
  map="${ROOT}/target/${TARGET}/release/xbot-map"
fi

if [[ ! -x ${built} ]]; then
  echo "build did not produce ${built}" >&2
  exit 1
fi
if [[ ! -x ${map} ]]; then
  echo "build did not produce ${map}" >&2
  exit 1
fi

rm -rf "${BUNDLE}"
mkdir -p "${BUNDLE}"
install -m 0755 "${built}" "${BUNDLE}/xbot-mission"
install -m 0755 "${map}" "${BUNDLE}/xbot-map"
for file in install.sh firstrun.sh wifi_hotspot_manager.sh network_debug.sh xbot-mission.service xbot-wifi.service xbot-wifi-watchdog.service xbot-net-debug.service; do
  install -m "$([[ ${file} == *.sh ]] && echo 0755 || echo 0644)" \
    "${SOURCE_DIR}/${file}" "${BUNDLE}/${file}"
done
install -m 0644 "${SOURCE_DIR}/README.md" "${BUNDLE}/README.md"
install -m 0644 "${SOURCE_DIR}/mission.toml.example" "${BUNDLE}/mission.toml.example"
install -m 0644 "${SOURCE_DIR}/network.conf.example" "${BUNDLE}/network.conf.example"
install -m 0644 "${SOURCE_DIR}/xbot-audio.dts" "${BUNDLE}/xbot-audio.dts"

mkdir -p "${DIST}"
archive="${DIST}/xbot-mission-${version}-aarch64.tar.gz"
tar -C "${SOURCE_DIR}" -czf "${archive}" bundle
echo "bundle:  ${BUNDLE}"
echo "archive: ${archive}"
echo "next:    sudo ./provision-sd.sh /path/to/boot-partition --boot-path /boot/firmware"
