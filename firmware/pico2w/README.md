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
and the 47-byte `DETAIL` frame. The release manifest is
[`releases/pico2w/v0.03/MANIFEST.md`](../../releases/pico2w/v0.03/MANIFEST.md).

On top of that pair, `main` adds the working point, bench controls, persistent
calibration and the forward ToF assist. The ToF runs a pinned pure-Rust
`vl53-8x8` driver on I2C0 (GP20/GP21, `LPn` on GP18), a host-tested gate in
`core/` and chunked 8×8 `TOF_GRID 0x0E` frames; the mission service still
decodes the legacy `TOF 0x09` frame for older images. Pico sleep stops ranging
and drives `LPn` low; wake drives it high and re-runs the full microcode upload
before frames resume. The BNO055 22-byte calibration profile lives in the
reserved last 4 KiB flash sector and survives resets and SWD reflashes.
Explicit home capture averages a 2 s still window with spread and mean-speed
guards. The balance task owns an explicit zero-command `HOLD` condition with a
bounded ephemeral offset (`HoldController`, robot.toml thresholds: centered
command settle, speed window, deadband, gain, step and limit). The offset is
never folded into the RAM home trim; it freezes on command/capture/stale
feedback, resets on `BALANCE` exit, trim change, tilt fault or disarm, freezes
at its bound and reports flags, offset, limit and cumulative rollback count in
the 50 Hz `HOLD_STATUS` (`0x12`) frame; the active offset is also mirrored in
MOTION offset 42. A post-arbitration `SetpointRamp` limits normal setpoint
transitions for every authority, with safety stops bypassing it. Bench `MOTOR` and `TUNE` commands are available over USB and
through the authenticated mission link. The radio is bound, and its channel
map, arm interlock, failsafe, reverse drive and CRSF handset telemetry are
verified on the assembled link; range/EMC and radio fault clearing remain open.
The optional ToF is wired and reporting frames, while the physical checklist in
[`docs/hardware.md` §10.3](../../docs/hardware.md#103-forward-tof-bring-up)
remains open; with nothing attached the image boots, balances and drives as
`v0.03`, and the gate stays open. None of this work is part of a frozen release
yet, so build the Pico from the committed tree until the next pair is frozen.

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
in RAM; the HOLD offset is ephemeral and never changes it) and a live heartbeat
are present.
Commands and replies are owned by
[`docs/protocol.md`](../../docs/protocol.md#usb-console-text-protocol).

No flashing, powered run or arming without explicit approval. Bench runs start
with wheels lifted and the pack disconnect within reach.
