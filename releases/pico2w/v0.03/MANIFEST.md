# Pico 2 W firmware release v0.03

| Field | Value |
|---|---|
| Release | `v0.03` |
| Target | Pico 2 W (RP2350) |
| Frozen on | 2026-12-08 |
| Code commit | `8733f52f444aab3ed339234082abb8ff0456ecc3` |
| Code commit subject | `feat(mission): log fault counters only when they change behaviour` |
| `robot.toml` SHA-256 | `a0343ee98f21d21332b59e216b372b7fc361f7ac32b78ec7d1f0d98285be0433` |
| Release tag | `fw-v0.03` |
| Paired target | [STM32F103 v0.03](../../stm32f103/v0.03/MANIFEST.md) |

This is the Pico half of the third release pair. It keeps the balance, console
drive and runtime home calibration of `v0.02` and fixes the watchdog re-arm path
and the mission `DETAIL` frame. The two targets share the command and feedback
contract and must be flashed from the same release tag. This image is frozen; do
not edit it in place.

## Changes since v0.02

- `DETAIL` grows from 31 to 47 bytes and now carries four cumulative counters
  (`imu_timeout`, `mainboard_link_lost`, `crc_failure`, `radio_failsafe`). A
  mission host on 0.1.7 rejects the old 31-byte frame with
  `DETAIL frame rejected: reflash the Pico with this build`; this image is the
  matching half.
- The watchdog treats entering `BALANCE` as a fresh session. `last_healthy_ms`
  survives a disarm, so the first poll after a re-arm used to look stale and bit
  the watchdog within milliseconds. The arm gate already validated the sensors,
  so that one poll feeds before the stale check applies.

## Artifacts

| File | Size (bytes) | SHA-256 |
|---|---:|---|
| `xbot-fw-v0.03.uf2` | 349184 | `2e27c365d85262d5427726b87a433f51a4413ab2d5eac048cc781cb212a1ab36` |
| `xbot-fw-v0.03.elf` | 3035080 | `2243fe01706a59662613e903df01b5d970364e8fd6c00f8659b7f65a7499704b` |

`SHA256SUMS` repeats both hashes in `sha256sum -c`-compatible form. The UF2 has
family ID `0xe48bff59` (RP2350) and loads at `0x10000000`. The ELF is kept for
`picotool verify` and debug inspection.

Linked image size:

| text | data | bss |
|---:|---:|---:|
| 174056 | 532 | 20116 |

Flashable size is 174592 bytes; the release flash tool writes and verifies
exactly that many bytes.

## Build environment

| Tool | Version |
|---|---|
| `rustc` | 1.99.1 (58cf8f9c3 2026-10-13) |
| `cargo` | 1.99.1 (5f94df478 2026-08-27) |
| Target | `thumbv8m.main-none-eabihf` |
| `picotool` | v2.3.1 |

## Build commands

The Pico is a separate target workspace. From the repository root:

```sh
cargo build --release --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw
picotool uf2 convert -t elf \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw \
  firmware/pico2w/fw/target/xbot-fw.uf2 \
  --platform rp2350 --family 0xe48bff59
```

`robot.toml` is embedded at build time by `firmware/pico2w/fw/app/build.rs`.
Rebuilding from the tag with a different `robot.toml` produces a different image
and is not a rollback of this release.

## Validation

Run on 2026-12-08 against the code commit above:

| Check | Result |
|---|---|
| `cargo fmt --all -- --check` | pass |
| `cargo clippy --workspace --all-targets -- -D warnings` | pass |
| `cargo test --workspace` | 218 passed, 0 failed |
| `cargo test --manifest-path firmware/pico2w/fw/Cargo.toml` | 49 passed, 0 failed |
| `cargo test --manifest-path firmware/pico2w/core/Cargo.toml` | 80 passed, 0 failed |
| `cargo check --workspace --all-targets` | pass |
| `cargo check --release --target thumbv8m.main-none-eabihf` | pass |
| Release clippy on `thumbv8m.main-none-eabihf` | pass |
| UF2 conversion and family check | pass (`rp2350-arm-s`, `0xe48bff59`) |
| SWD flash and read-back verify on the robot | 174592 bytes written, 174592 verified |
| Mission 0.1.7 accepted the 47-byte `DETAIL` frame | pass, no further `InvalidLength` events |

The image was written over the bench SWD link (§6 of `docs/flashing.md`) while
the robot was on blocks, and the mission service on the Pi decoded `DETAIL` with
fresh IMU ages afterwards. No arming, motor demand or powered drive was performed
while freezing this release: the watchdog fix is covered by unit tests only and
still needs one real ARM/DISARM pass on the bench.

Known state at this release:

- Console arming and console drive work; a settled hold stays near the effective
  home pitch.
- Runtime home calibration, baseline reporting and restore are present.
- The radio path (XR1/CRSF ingest, channel map, arm gate, failsafe, link
  statistics) is in the image but has not been bound or verified on hardware.
- Mission 0.1.7 requires this image: it rejects the 31-byte `DETAIL` of `v0.02`.

## Flashing

Every powered step needs explicit approval; wheels lifted and the kill switch
reachable. Hold BOOTSEL while connecting USB, then copy the frozen UF2:

```sh
cp releases/pico2w/v0.03/xbot-fw-v0.03.uf2 /Volumes/RP2350/
```

The bootloader writes it and reboots. To verify a flashed board, re-enter
BOOTSEL and compare flash against the frozen ELF:

```sh
picotool verify -t elf releases/pico2w/v0.03/xbot-fw-v0.03.elf
```

The bench SWD alternative is `deploy/swd/flash-pico.sh` with the same ELF.

## Rollback

```sh
git checkout fw-v0.02
cd releases/pico2w/v0.02 && shasum -a 256 -c SHA256SUMS
```

Flash the matching [STM32F103 image](../../stm32f103/v0.02/MANIFEST.md) from the
same tag, and roll the mission back to a build that accepts the 31-byte `DETAIL`
frame (0.1.2 or earlier). If the checkout is used only to read the release, no
build is needed: the stored images are the rollback target.
