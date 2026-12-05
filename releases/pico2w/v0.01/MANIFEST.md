# Pico 2 W firmware release v0.01

| Field | Value |
|---|---|
| Release | `v0.01` |
| Target | Pico 2 W (RP2350) |
| Frozen on | 2026-12-04 |
| Code commit | `2bbe35e49fb72799757d1703d324d41b11b441ea` |
| Code commit subject | `docs: record the working balance hold and joystick drive` |
| `robot.toml` SHA-256 | `b307a37444dea8c00b1bd5a5fe1b949376bbdf3397597f434a50de4f8d50cd8a` |
| Release tag | `fw-v0.01` |
| Paired target | [STM32F103 v0.01](../../stm32f103/v0.01/MANIFEST.md) |

This is the Pico half of the first minimally working release pair. The robot
balances and drives from the USB console. The two targets share the command and
feedback contract and must be flashed from the same release tag. This image is
frozen; do not edit it in place.

## Artifacts

| File | Size (bytes) | SHA-256 |
|---|---:|---|
| `xbot-fw-v0.01.uf2` | 330240 | `43e74affcf6cac5edca548bdd4ddda5c658b4ae82008b13c2c61e2df57e72404` |
| `xbot-fw-v0.01.elf` | 2919404 | `1fd08840bbca7de48907bb6096c43275ef2c0bfbfe00fa8017c806b0a0c12153` |

`SHA256SUMS` repeats both hashes in `sha256sum -c`-compatible form. The UF2 has
family ID `0xe48bff59` (RP2350) and loads at `0x10000000`. The ELF is kept for
`picotool verify` and debug inspection.

Linked image size:

| text | data | bss |
|---:|---:|---:|
| 164620 | 464 | 19788 |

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

Run on 2026-12-04 against the code commit above:

| Check | Result |
|---|---|
| `cargo fmt --all -- --check` | pass |
| `cargo check --workspace --all-targets` | pass |
| `cargo clippy --workspace --all-targets -- -D warnings` | pass |
| `cargo test --workspace` | 130 passed, 0 failed |
| `cargo test --manifest-path firmware/pico2w/fw/Cargo.toml` | 35 passed, 0 failed |
| Pico host and target clippy | pass; only the dependency future-incompatibility notice remains |
| UF2 conversion | pass |

No powered hardware run, flashing or arming was performed while freezing this
release. The release records the state that was working on the bench; it does not
re-validate it.

Known state at this release:

- Console arming and console drive work; a settled hold stays near the home
  pitch recorded in `robot.toml`.
- The radio path (XR1/CRSF ingest, channel map, arm gate, failsafe) is in the
  image but has not been bound or verified on hardware.
- The mission-computer link code is present; the Raspberry Pi transport,
  network, web UI, camera and LiDAR are not implemented.
- Charge detect on GP11 is reserved, not implemented.

## Flashing

Every powered step needs explicit approval; wheels lifted and the kill switch
reachable. Hold BOOTSEL while connecting USB, then copy the frozen UF2:

```sh
cp releases/pico2w/v0.01/xbot-fw-v0.01.uf2 /Volumes/RP2350/
```

The bootloader writes it and reboots. To verify a flashed board, re-enter
BOOTSEL and compare flash against the frozen ELF:

```sh
picotool verify -t elf releases/pico2w/v0.01/xbot-fw-v0.01.elf
```

## Rollback

```sh
git checkout fw-v0.01
cd releases/pico2w/v0.01 && shasum -a 256 -c SHA256SUMS
```

Flash the matching [STM32F103 image](../../stm32f103/v0.01/MANIFEST.md) from the
same tag. If the checkout is used only to read the release, no build is needed:
the stored images are the rollback target.
