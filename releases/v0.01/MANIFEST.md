# Firmware release v0.01

| Field | Value |
|---|---|
| Release | `v0.01` |
| Frozen on | 2026-12-04 |
| Code commit | `2bbe35e49fb72799757d1703d324d41b11b441ea` |
| Code commit subject | `docs: record the working balance hold and joystick drive` |
| `robot.toml` SHA-256 | `b307a37444dea8c00b1bd5a5fe1b949376bbdf3397597f434a50de4f8d50cd8a` |
| Release tag | `fw-v0.01` (annotated, points at the commit that adds this directory) |
| Targets | Pico 2 W, STM32F103 |

This is the first minimally working pair: the robot balances and drives from the
USB console. It is a frozen image, not a source snapshot that may be edited in
place. The two targets must be flashed as a pair.

## Artifacts

| Target | File | Size (bytes) | SHA-256 |
|---|---|---:|---|
| Pico 2 W | `pico2w/xbot-fw-v0.01.uf2` | 330240 | `43e74affcf6cac5edca548bdd4ddda5c658b4ae82008b13c2c61e2df57e72404` |
| Pico 2 W | `pico2w/xbot-fw-v0.01.elf` | 2919404 | `1fd08840bbca7de48907bb6096c43275ef2c0bfbfe00fa8017c806b0a0c12153` |
| STM32F103 | `stm32f103/hover-v0.01.bin` | 32868 | `2df5ee5556887590178d29f5c2d788ca1a6ecec0169fd118bb8516171e61ffc8` |
| STM32F103 | `stm32f103/hover-v0.01.elf` | 449252 | `7dcb1b927c6a5405c5e4e5df49e6a1fb1a85c42364c9ed3ac5f7405f3d8cd48f` |

`SHA256SUMS` repeats the four hashes in `sha256sum -c`-compatible form. The Pico
UF2 has family ID `0xe48bff59` (RP2350) and loads at `0x10000000`. The STM32
image is written at `0x08000000`.

Image sizes from the linked ELF files:

| Target | text | data | bss |
|---|---:|---:|---:|
| Pico 2 W | 164620 | 464 | 19788 |
| STM32F103 | 32408 | 460 | 3160 |

## Build environment

| Tool | Version |
|---|---|
| `rustc` | 1.99.1 (58cf8f9c3 2026-10-13) |
| `cargo` | 1.99.1 (5f94df478 2026-08-27) |
| Target | `thumbv8m.main-none-eabihf` |
| `picotool` | v2.3.1 |
| `arm-none-eabi-gcc` | 10.3.1 20210824 (release) |
| GNU Make | 3.81 |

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

The STM32 tree is built with the pinned vendor makefile:

```sh
make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART
```

`robot.toml` is embedded at build time by `firmware/pico2w/fw/app/build.rs` and
by the STM32 patch `0002`. Rebuilding from the tag with a different `robot.toml`
produces a different image and is not a rollback of this release.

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
| Pico UF2 conversion | pass |
| STM32 build | pass |

No powered hardware run, flashing or arming was performed while freezing this
release. The release records the state that was working on the bench; it does not
re-validate it.

Known state at this release:

- Console arming and console drive work; a settled hold stays near the home
  pitch recorded in `robot.toml`.
- The radio path (XR1/CRSF ingest, channel map, arm gate, failsafe) is in the
  image but has not been bound or verified on hardware.
- The mission-computer link code is present in the Pico image; the Raspberry Pi
  transport, network, web UI, camera and LiDAR are not implemented.
- Charge detect on GP11 is reserved, not implemented.
- `xbot-sim` remains a torque-mode tool; the mainboard runs `SPD_MODE`.

## Flashing

Every powered step needs explicit approval; wheels lifted and the kill switch
reachable.

### Pico 2 W

Hold BOOTSEL while connecting USB, then copy the frozen UF2 to the mass-storage
volume:

```sh
cp releases/v0.01/pico2w/xbot-fw-v0.01.uf2 /Volumes/RP2350/
```

The bootloader writes it and reboots. To verify a flashed board, re-enter
BOOTSEL and compare flash against the frozen ELF:

```sh
picotool verify -t elf releases/v0.01/pico2w/xbot-fw-v0.01.elf
```

### STM32F103

The board has no NRST wire; hold the power button during the write:

```sh
st-flash --reset write releases/v0.01/stm32f103/hover-v0.01.bin 0x8000000
```

Verify by reading the same range back and comparing it with the frozen BIN, or
use the manifest hash.

## Rollback

```sh
git checkout fw-v0.01
cd releases/v0.01 && shasum -a 256 -c SHA256SUMS
```

Then flash both targets from `releases/v0.01/`. If the checkout is used only to
read the release, no build is needed: the stored images are the rollback target.
