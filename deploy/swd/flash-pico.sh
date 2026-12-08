#!/usr/bin/env bash
# Writes a Pico 2 W image over SWD using OpenOCD's linuxspidev bit-bang driver.
# The image is written, verified against flash, and the target is reset into it.

set -euo pipefail

DEVICE=/dev/spidev0.0
SPEED=1000
RESET=1
IMAGE=

usage() {
  cat >&2 <<'EOF'
usage: flash-pico.sh [options] <image.elf|image.bin|image.uf2>

  --device PATH   spidev node to bit-bang on (default /dev/spidev0.0)
  --speed KHZ     SWD clock after the probe attaches (default 1000)
  --no-reset      leave the core halted instead of resetting into the image

OpenOCD decodes ELF loadable sections, BIN at 0x10000000, and UF2 in one step.
EOF
}

while [[ $# -gt 0 ]]; do
  case $1 in
    --device)
      DEVICE=${2:?--device needs a path}
      shift 2
      ;;
    --speed)
      SPEED=${2:?--speed needs a value}
      shift 2
      ;;
    --no-reset)
      RESET=0
      shift
      ;;
    -h | --help)
      usage
      exit 0
      ;;
    -*)
      echo "unknown option: $1" >&2
      usage
      exit 2
      ;;
    *)
      [[ -z ${IMAGE} ]] || {
        echo "only one image per run" >&2
        exit 2
      }
      IMAGE=$1
      shift
      ;;
  esac
done

[[ -n ${IMAGE} ]] || {
  usage
  exit 2
}
[[ -f ${IMAGE} ]] || {
  echo "missing image: ${IMAGE}" >&2
  exit 1
}
[[ -c ${DEVICE} ]] || {
  echo "${DEVICE} is missing; enable SPI0 and reboot (deploy/swd/install.sh)" >&2
  exit 1
}
command -v openocd >/dev/null || {
  echo "openocd is missing; run deploy/swd/install.sh" >&2
  exit 1
}

args=(
  -c "adapter driver linuxspidev"
  -c "spidev path ${DEVICE}"
  -c "adapter speed ${SPEED}"
  -c "transport select swd"
  -f target/rp2350.cfg
  -c "gdb port disabled"
  -c "init"
  -c "halt"
  -c "flash write_image erase ${IMAGE}"
  -c "verify_image ${IMAGE}"
)
if [[ ${RESET} -eq 1 ]]; then
  args+=(-c "reset run")
fi
args+=(-c "shutdown")

exec openocd "${args[@]}"
