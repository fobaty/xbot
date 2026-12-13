# Pico 2 W firmware

Target: `thumbv8m.main-none-eabihf`. Framework: Embassy with `embassy-time`.
Shared dependencies: `defmt`, `heapless`, `micromath`, COBS, CRC-16 and the
pinned `vl53-8x8` driver for the forward ToF.

## Split

- `core/`: `no_std`, `forbid(unsafe_code)`, I/O-free, host-tested. Owns units,
  filters, PID/cascade control, protocol codecs, the state machine, the config
  schema and the forward ToF gate. It is a member of the host workspace.
- `fw/`: Embassy hardware tasks in a separate target workspace. It implements
  the IMU, mainboard link, balance tick, USB console, watchdog, CRSF radio,
  mission-computer link, forward ToF assist and the WS2812 motion indicator.
- `fw/codec/`: host-tested wire codecs shared by the hardware tasks.

Numeric constants are generated from [`robot.toml`](../../robot.toml) by
`fw/app/build.rs`; no firmware source owns a tunable value. Pin and cable facts
are in [`docs/wiring.md`](../../docs/wiring.md), wire bytes in
[`docs/protocol.md`](../../docs/protocol.md).

## Current state

The current frozen pair, `v0.03`, balances and drives from the USB console and
adds runtime home calibration, CRSF link statistics, the baseline mission frame
and the 47-byte `DETAIL` frame. The radio is bound, and its channel map and arm
interlock are calibrated; failsafe and drive-direction checks are still pending.
The release manifest is
[`releases/pico2w/v0.03/MANIFEST.md`](../../releases/pico2w/v0.03/MANIFEST.md).

On top of that pair, `main` adds the forward ToF assist: a pinned pure-Rust
`vl53-8x8` driver on I2C0 (GP20/GP21, `LPn` on GP18), a host-tested gate in `core/`
and the `TOF 0x09` mission frame that mission 0.1.12 shows on the dashboard. The
sensor is optional and its hardware bring-up is not done: with nothing attached
the image boots, balances and drives as `v0.03`, and the gate stays open. This
work is not part of a frozen release yet, so build the Pico from the committed
tree until the next pair is frozen. The physical checklist is
[`docs/hardware.md` §10.3](../../docs/hardware.md#103-forward-tof-bring-up).

## Build and verification

From the repository root:

```sh
cargo test --manifest-path firmware/pico2w/fw/Cargo.toml
cargo clippy --manifest-path firmware/pico2w/fw/Cargo.toml --all-targets -- -D warnings
cargo build --release --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw
cargo clippy --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw --bin xbot-fw -- -D warnings
```

The release build produces
`firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw`. Convert
it to UF2 with the RP2350 family ID:

```sh
picotool uf2 convert -t elf \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw \
  firmware/pico2w/fw/target/xbot-fw.uf2 \
  --platform rp2350 --family 0xe48bff59
```

## Flashing

The primary path is SWD from the Raspberry Pi: `deploy/swd/install.sh` once per
host, then `deploy/swd/flash-pico.sh` with the ELF. It writes the image, verifies
flash against the file, and resets into it; no USB data cable or BOOTSEL button is
needed. Flashing requires explicit approval. See
[`docs/flashing.md` §5](../../docs/flashing.md#5-flash-the-pico-2-w-over-swd-primary).

USB BOOTSEL is the fallback when the SWD link is unavailable. For the frozen
release, copy
[`releases/pico2w/v0.03/xbot-fw-v0.03.uf2`](../../releases/pico2w/v0.03/xbot-fw-v0.03.uf2)
to the mounted BOOTSEL volume. For a local build, copy
`firmware/pico2w/fw/target/xbot-fw.uf2`. Hold BOOTSEL while connecting USB; the
volume is normally `/Volumes/RP2350` on macOS and under `/media/$USER/` or
`/run/media/$USER/` on Linux.

Verify a USB-flashed board by re-entering BOOTSEL and comparing flash with the
ELF:

```sh
picotool verify -t elf releases/pico2w/v0.03/xbot-fw-v0.03.elf
```

The complete procedure, including power/ground rules, build-from-source,
recovery and rollback, is in [`docs/flashing.md`](../../docs/flashing.md#5-flash-the-pico-2-w-over-swd-primary).

## After flashing

Open the USB CDC-ACM console with `xbot-console`: `PING` replies `PONG`,
`STATUS` reports a state, and `TELEM ALL` shows populated sections. `ARM` stays
refused until `OPERATOR ON`, the gains block, a home pitch (compiled or captured
until reboot) and a live heartbeat are present. Commands and replies are owned by
[`docs/protocol.md`](../../docs/protocol.md#usb-console-text-protocol).

No flashing, powered run or arming without explicit approval. Bench runs start
with wheels lifted and the pack disconnect within reach.
