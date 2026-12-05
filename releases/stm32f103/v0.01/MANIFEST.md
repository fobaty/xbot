# STM32F103 firmware release v0.01

| Field | Value |
|---|---|
| Release | `v0.01` |
| Target | STM32F103RCT6 hoverboard mainboard |
| Frozen on | 2026-12-04 |
| Code commit | `2bbe35e49fb72799757d1703d324d41b11b441ea` |
| Code commit subject | `docs: record the working balance hold and joystick drive` |
| `robot.toml` SHA-256 | `b307a37444dea8c00b1bd5a5fe1b949376bbdf3397597f434a50de4f8d50cd8a` |
| Release tag | `fw-v0.01` |
| Paired target | [Pico 2 W v0.01](../../pico2w/v0.01/MANIFEST.md) |

This is the STM32 half of the first minimally working release pair. The tree is
the pinned vendor firmware plus patches `0001`–`0004`, built in speed/`SPD_MODE`
with tank steering. The two targets share the command and feedback contract and
must be flashed from the same release tag.

## Artifacts

| File | Size (bytes) | SHA-256 |
|---|---:|---|
| `hover-v0.01.bin` | 32868 | `2df5ee5556887590178d29f5c2d788ca1a6ecec0169fd118bb8516171e61ffc8` |
| `hover-v0.01.elf` | 449252 | `7dcb1b927c6a5405c5e4e5df49e6a1fb1a85c42364c9ed3ac5f7405f3d8cd48f` |

`SHA256SUMS` repeats both hashes in `sha256sum -c`-compatible form. The BIN is
written at `0x08000000`; the ELF is kept for symbol inspection.

Linked image size:

| text | data | bss |
|---:|---:|---:|
| 32408 | 460 | 3160 |

## Build environment

| Tool | Version |
|---|---|
| `arm-none-eabi-gcc` | 10.3.1 20210824 (release) |
| GNU Make | 3.81 |
| Build variant | `VARIANT_USART` |

## Build command

From the repository root:

```sh
make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART
```

`robot.toml` reaches this tree through patch `0002`. Rebuilding from the tag with
a different `robot.toml` produces a different image and is not a rollback of this
release. The patch provenance and regeneration steps are in
[`SOURCES.md`](../../../firmware/stm32f103/SOURCES.md).

## Validation

Run on 2026-12-04 against the code commit above:

| Check | Result |
|---|---|
| `make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART` | pass |
| Host workspace tests | 130 passed, 0 failed |

No powered hardware run, flashing or arming was performed while freezing this
release. The tree was previously built, flashed, read-back verified and run on
the bench; this release does not re-validate it.

Known state at this release:

- `SPD_MODE` with tank steering; the mainboard closes the wheel-speed loop.
- The serial timeout zeroes the wheel command when the Pico stops sending.
- The non-blocking enable cue and live-link inactivity suppression from patch
  `0004` are present.
- The FOC/current loop remains the pinned vendor implementation.

## Flashing

Every powered step needs explicit approval; wheels lifted and the kill switch
reachable. The board has no NRST wire, so hold the power button during the write:

```sh
st-flash --reset write releases/stm32f103/v0.01/hover-v0.01.bin 0x8000000
```

Verify by reading the same range back and comparing it with the frozen BIN, or
use the manifest hash.

## Rollback

```sh
git checkout fw-v0.01
cd releases/stm32f103/v0.01 && shasum -a 256 -c SHA256SUMS
```

Flash the matching [Pico 2 W image](../../pico2w/v0.01/MANIFEST.md) from the same
tag. If the checkout is used only to read the release, no build is needed: the
stored images are the rollback target.
