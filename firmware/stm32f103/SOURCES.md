# STM32F103 vendor snapshots

Both trees are third-party C firmware snapshots committed to this repository so
that a build needs no network and its exact source is reviewable. Neither tree
contains a nested `.git` directory. Both are GPLv3; their `LICENSE` files are
part of the snapshots and must not be removed.

Only files needed to build are tracked: `Src/`, `Inc/`, the STM32 HAL and CMSIS
core/device headers, the linker script, startup file, `Makefile`, `platformio.ini`,
`LICENSE` and the project README. Upstream PDFs, pictures, PPTX, prebuilt CMSIS
`Lib/` binaries and `DSP_Lib/` examples are excluded via `.gitignore`; the build
was verified without them.

| Path | Revision | Date | Role |
|---|---|---|---|
| `eferu-foc/` | `efb438bf514c9f8c80471f79ab87d2f7099746ea` | 2023-01-08 | Pristine upstream base, read-only |
| `xbot-fork/` | upstream base + `patches/0001` + `patches/0002` + `patches/0003` + `patches/0004` | 2026-12-03 | The tree that is actually built and flashed |

Upstream: https://github.com/EFeru/hoverboard-firmware-hack-FOC

Reference: https://github.com/patoGarces/hoverrobot-firmware-hack-FOC — branch
`ft/hoverrobot-config-and-pos-control`, HEAD
`1b49064f3793d63947b5c97cc1814aa9c6bb98ee` (2025-09-29). Its `main` branch is
identical to the pinned upstream base; the control, speed and feedback changes
live on that feature branch. `patches/0001` is the exact diff of that branch
against `eferu-foc/`.

`patches/0002` contains the XBOT deltas: speed/current limits from `robot.toml`,
the 5 ms-based serial timeout, and checksum coverage for the position fields in
the feedback frame. It adds no new firmware variant; `xbot-fork/` is the only
build target.

`patches/0004` contains the two main-loop deltas found on the bench: the motor
enable cue is timer driven (`beepPair()` / `beepService()`) instead of the
blocking vendor beeps, and a live control link suppresses the inactivity
poweroff. Both are required for the Pico to arm over the serial link.

## Regenerate `xbot-fork/`

From the repository root:

```sh
mkdir -p .opencode-tmp/regenerated
git clone https://github.com/EFeru/hoverboard-firmware-hack-FOC.git .opencode-tmp/eferu
git -C .opencode-tmp/eferu archive efb438bf514c9f8c80471f79ab87d2f7099746ea | tar -x -C .opencode-tmp/regenerated
cd .opencode-tmp/regenerated
for dir in Drivers/CMSIS/DSP_Lib Drivers/CMSIS/Lib docs Arduino MDK-ARM; do rm -rf "$dir"; done
git init -q
git apply ../../firmware/stm32f103/patches/0001-pato-usart-speed-mode-and-feedback.patch
git apply ../../firmware/stm32f103/patches/0002-xbot-limits-timeout-and-feedback.patch
git apply ../../firmware/stm32f103/patches/0003-uart-error-recovery.patch
git apply ../../firmware/stm32f103/patches/0004-xbot-nonblocking-enable-cue-and-link-activity.patch
rm -rf .git
diff -rq --exclude=build --exclude=.dep . ../../firmware/stm32f103/xbot-fork
```

`0004` starts with two `#` comment lines; `git apply` skips them. The expected
result of the `diff` is no output. A `.DS_Store` file is the only difference that
may remain; it is local metadata, not build input.

`0001` carries upstream trailing whitespace warnings; do not reformat it, or
the recorded provenance stops matching the reference branch.
