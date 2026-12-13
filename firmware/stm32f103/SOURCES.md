# STM32F103 firmware provenance

The STM32 C firmware is not stored in this repository. It lives in its own fork
and is fetched on demand for a build:

- Fork: <https://github.com/fobaty/hoverboard-firmware-hack-FOC>
- Branch: `xbot`, commit `a6dda9c30069464b45e395063eb1a5add0e3d624`, based on
  upstream `efb438b` (2023-01-08)
- Upstream: <https://github.com/EFeru/hoverboard-firmware-hack-FOC>

[`Makefile`](Makefile) holds the pinned commit and clones the branch into
`firmware/stm32f103/xbot-fork/`, which is ignored by git. The frozen BIN and ELF
under [`releases/stm32f103/`](../../releases/stm32f103) are the only tracked
firmware artifacts, so a rollback and a reflash need no source and no network.
The firmware is GPLv3; the fork keeps the upstream `LICENSE` and copyright
unchanged.

## Fetch the build tree

From the repository root:

```sh
make -C firmware/stm32f103 fetch
git -C firmware/stm32f103/xbot-fork rev-parse HEAD
```

The second command must print the pinned commit. `make build` and `make flash`
call `fetch` themselves. `make update` pulls the fork branch and moves the clone
to the pinned commit. `make distclean` removes the clone; the build output alone
is removed by `make clean`.

The fork carries the upstream history unchanged on `main`; the `xbot` branch is
based on the pinned upstream commit `efb438b`.

## Change sets on the fork branch

| Commit | Change |
|---|---|
| `ec80735` | Port of the proven hoverrobot USART2 control/feedback changes, `FOC_CTRL` + `SPD_MODE`, tank steering and the enable interlock. Removes the unused HD44780/PCF8574 display code. |
| `55948a9` | XBOT limits (`10 A`, `12 A`, `400 rpm`), the 100 ms serial timeout and checksum coverage for the position fields in the feedback frame. |
| `9921203` | USART2 recovery: re-arm the receive DMA after a line error and abort a transmit stuck for 10 ms. |
| `93bef10` | Timer-driven motor-enable cue instead of the blocking vendor beeps, and inactivity-poweroff suppression while the control link is live. |
| docs commit | Fork README banner and `XBOT.md` (branch tip). |

Reference: <https://github.com/patoGarces/hoverrobot-firmware-hack-FOC>, branch
`ft/hoverrobot-config-and-pos-control`, HEAD
`1b49064f3793d63947b5c97cc1814aa9c6bb98ee` (2025-09-29). Its `main` branch is
the same upstream base, and `ec80735` contains the diff of that feature branch.

The numeric settings in the fetched tree mirror [`robot.toml`](../../robot.toml).
The fork branch is the source of truth: a change there is followed by a new
`FORK_COMMIT` in the Makefile and a fresh release. Pins and cables are owned by
[`docs/wiring.md`](../../docs/wiring.md); wire bytes by
[`docs/protocol.md`](../../docs/protocol.md).

## Reproducibility check

On 2026-12-13 the pushed `xbot` branch was cloned fresh from GitHub with
`make -C firmware/stm32f103 fetch` and built with `arm-none-eabi-gcc` 10.3.1:

```sh
make -C firmware/stm32f103 build
```

The build produced `text 32408 / data 460 / bss 3160`, a 32868-byte
`build/hover.bin` and SHA-256
`2df5ee5556887590178d29f5c2d788ca1a6ecec0169fd118bb8516171e61ffc8`, identical to
[`releases/stm32f103/v0.03/hover-v0.03.bin`](../../releases/stm32f103/v0.03/MANIFEST.md).
