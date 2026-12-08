# STM32F103 firmware release v0.03

| Field | Value |
|---|---|
| Release | `v0.03` |
| Target | STM32F103RCT6 hoverboard mainboard |
| Frozen on | 2026-12-08 |
| Code commit | `8733f52f444aab3ed339234082abb8ff0456ecc3` |
| Code commit subject | `feat(mission): log fault counters only when they change behaviour` |
| `robot.toml` SHA-256 | `a0343ee98f21d21332b59e216b372b7fc361f7ac32b78ec7d1f0d98285be0433` |
| Release tag | `fw-v0.03` |
| Paired target | [Pico 2 W v0.03](../../pico2w/v0.03/MANIFEST.md) |

This is the STM32 half of the third release pair. The tree is the pinned vendor
firmware plus patches `0001`–`0004`, built in speed/`SPD_MODE` with tank
steering. No source, patch or `robot.toml` line changed since `v0.02`, so the
flashable image is byte-identical; it is frozen again so both halves of the pair
share `v0.03`. The two targets share the command and feedback contract and must
be flashed from the same release tag.

## Changes since v0.02

None in this tree. The `v0.02` image is still current and does not need to be
reflashed when moving to `v0.03`; only the Pico half changed.

## Artifacts

| File | Size (bytes) | SHA-256 |
|---|---:|---|
| `hover-v0.03.bin` | 32868 | `2df5ee5556887590178d29f5c2d788ca1a6ecec0169fd118bb8516171e61ffc8` |
| `hover-v0.03.elf` | 449252 | `f4473f3b27195020366e128eeb01db8512aae097612302e5b779867102c99ec9` |

`SHA256SUMS` repeats both hashes in `sha256sum -c`-compatible form. The BIN is
written at `0x08000000`; the ELF is kept for symbol inspection.

`hover-v0.03.bin` is byte-identical to `v0.02`. The ELF hash differs because the
build stamps debug metadata, not code: a clean rebuild produced sections
`.text` / `.rodata` / `.data` with SHA-256
`699885323c6d8bbec5ba17169309f16d227a3b15e631fca0accf26d6ddc5c989`, the same
as the `v0.02` ELF.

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

Run on 2026-12-08 against the code commit above:

| Check | Result |
|---|---|
| `make -C firmware/stm32f103/xbot-fork clean` then rebuild | pass |
| `hover.bin` compared with `v0.02` | byte-identical |
| ELF code sections compared with `v0.02` | identical |
| Host workspace tests | 218 passed, 0 failed |

No powered hardware run, flashing or arming was performed while freezing this
release. The identical image was previously built, flashed, read-back verified
and run on the bench for `v0.01` and `v0.02`; this release does not re-validate
it.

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
st-flash --reset write releases/stm32f103/v0.03/hover-v0.03.bin 0x8000000
```

Verify by reading the same range back and comparing it with the frozen BIN, or
use the manifest hash. A board already carrying `v0.02` needs no write: the BIN
is the same file.

## Rollback

```sh
git checkout fw-v0.02
cd releases/stm32f103/v0.02 && shasum -a 256 -c SHA256SUMS
```

Flash the matching [Pico 2 W image](../../pico2w/v0.02/MANIFEST.md) from the same
tag. If the checkout is used only to read the release, no build is needed: the
stored images are the rollback target.
