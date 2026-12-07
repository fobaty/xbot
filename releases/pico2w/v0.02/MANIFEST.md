# Pico 2 W firmware release v0.02

| Field | Value |
|---|---|
| Release | `v0.02` |
| Target | Pico 2 W (RP2350) |
| Frozen on | 2026-12-06 |
| Code commit | `41df2a1bc21860d6a38bd5baf105c8beffc48bc4` |
| Code commit subject | `feat(robot): add link health, home calibration and a settings page` |
| `robot.toml` SHA-256 | `a0343ee98f21d21332b59e216b372b7fc361f7ac32b78ec7d1f0d98285be0433` |
| Release tag | `fw-v0.02` |
| Paired target | [STM32F103 v0.02](../../stm32f103/v0.02/MANIFEST.md) |

This is the Pico half of the second release pair. It keeps the working balance
and console drive from `v0.01` and adds runtime home calibration, CRSF link
statistics and the mission frames that report the effective and compiled trim.
The two targets share the command and feedback contract and must be flashed from
the same release tag. This image is frozen; do not edit it in place.

## Changes since v0.01

- Home pitch is a runtime value initialised from `[control] pitch_trim_deg`.
  Manual capture records the operator-held stance while `IDLE`; auto capture
  averages only balance passes with less than 5 % wheel correction and a pitch
  rate below 8 °/s. A successful capture lasts until reboot.
- `HOME_CMD` accepts manual capture, auto capture and a restore of the compiled
  baseline. The restore only runs in `IDLE` with the motors off.
- `HOME` reports phase, reject reason, progress and the effective trim.
  `HOME_BASE` reports the compiled baseline, so the host can show the deviation.
- CRSF link statistics (`0x14`) are decoded and published on the mission link.
- Arming now checks gains and the effective trim separately: a runtime capture
  can permit arming even when `robot.toml` has no recorded home pitch.

## Artifacts

| File | Size (bytes) | SHA-256 |
|---|---:|---|
| `xbot-fw-v0.02.uf2` | 349184 | `e13be03c9f38cbf3fb89d10de7c2fd97ca3d6a2060b69d3589b756be7d5ffd1d` |
| `xbot-fw-v0.02.elf` | 3033244 | `905faabb0445e7ab4aebff15a523e9d3014df8599a8d58fc0596a17cc17574fb` |

`SHA256SUMS` repeats both hashes in `sha256sum -c`-compatible form. The UF2 has
family ID `0xe48bff59` (RP2350) and loads at `0x10000000`. The ELF is kept for
`picotool verify` and debug inspection.

Linked image size:

| text | data | bss |
|---:|---:|---:|
| 173948 | 532 | 20116 |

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

Run on 2026-12-06 against the code commit above:

| Check | Result |
|---|---|
| `cargo fmt --all -- --check` | pass |
| `cargo test --workspace` | 204 passed, 0 failed |
| `cargo test --manifest-path firmware/pico2w/fw/Cargo.toml` | 49 passed, 0 failed |
| `cargo test --manifest-path firmware/pico2w/core/Cargo.toml` | 80 passed, 0 failed |
| Host and target clippy with `-D warnings` | pass |
| `cargo check --release --target thumbv8m.main-none-eabihf` | pass |
| UF2 conversion and family check | pass (`0xe48bff59`) |

The image was flashed over USB BOOTSEL on 2026-12-06. The bootloader volume
unmounted after the write and the USB CDC console enumerated as
`/dev/cu.usbmodem00011`. No arming, motor demand or powered drive was performed
while freezing this release.

Known state at this release:

- Console arming and console drive work; a settled hold stays near the effective
  home pitch.
- Runtime home calibration, baseline reporting and restore are present.
- The radio path (XR1/CRSF ingest, channel map, arm gate, failsafe, link
  statistics) is in the image but has not been bound or verified on hardware.
- The STM32 image is byte-identical to `v0.01`; it is frozen again so both halves
  of the pair share `v0.02`.

## Flashing

Every powered step needs explicit approval; wheels lifted and the kill switch
reachable. Hold BOOTSEL while connecting USB, then copy the frozen UF2:

```sh
cp releases/pico2w/v0.02/xbot-fw-v0.02.uf2 /Volumes/RP2350/
```

The bootloader writes it and reboots. To verify a flashed board, re-enter
BOOTSEL and compare flash against the frozen ELF:

```sh
picotool verify -t elf releases/pico2w/v0.02/xbot-fw-v0.02.elf
```

## Rollback

```sh
git checkout fw-v0.01
cd releases/pico2w/v0.01 && shasum -a 256 -c SHA256SUMS
```

Flash the matching [STM32F103 image](../../stm32f103/v0.01/MANIFEST.md) from the
same tag. If the checkout is used only to read the release, no build is needed:
the stored images are the rollback target.
