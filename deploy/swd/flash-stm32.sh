#!/usr/bin/env bash
# Writes an STM32F103 image over SWD using OpenOCD's linuxspidev bit-bang driver.
# Fallback for a bench without an ST-Link: the same Raspberry Pi link that flashes
# the Pico 2 W writes the mainboard BIN at 0x08000000, verifies it, and resets.

set -euo pipefail

DEVICE=/dev/spidev0.0
SPEED=1000
RESET=1
ADDRESS=0x08000000
IMAGE=

usage() {
  cat >&2 <<'EOF'
usage: flash-stm32.sh [options] <image.bin>

  --device PATH   spidev node to bit-bang on (default /dev/spidev0.0)
  --speed KHZ     SWD clock after the probe attaches (default 1000)
  --no-reset      leave the core halted instead of resetting into the image

Fallback for a missing ST-Link. The image is a raw BIN written and verified at
0x08000000. Hold the mainboard power button through the whole write: the
application is erased, so its power latch cannot keep the board alive.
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
  -f target/stm32f1x.cfg
  # The stock STM32F1 script asks for SRST, but this link carries only SWDIO and
  # SWCLK. Left as is, the reset path halts the core and never restarts it, so the
  # reset is forced through SYSRESETREQ instead.
  -c "reset_config none"
  -c "gdb port disabled"
  -c "init"
  -c "halt"
  -c "flash write_image erase ${IMAGE} ${ADDRESS}"
  -c "verify_image ${IMAGE} ${ADDRESS}"
)
if [[ ${RESET} -eq 1 ]]; then
  args+=(-c "reset run")
fi
args+=(-c "shutdown")

exec openocd "${args[@]}"
