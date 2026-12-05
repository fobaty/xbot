# Firmware releases

This directory owns the frozen firmware images used for rollback. A release is a
**matched pair** of the Pico 2 W and STM32F103 images built from one repository
commit. Flashing one target from one release and the other target from another
is not supported: the two images share the command/feedback contract and the
`robot.toml` build-time configuration.

## Version scheme

- `v0.01`, `v0.02`, ... are release sets. The number lives in the tag and in the
  release directory, not in the firmware image yet.
- The first frozen set, `v0.01`, is the first minimally working pair: the robot
  balances and drives from the USB console.
- A later release may contain an unchanged target; both images are still stored
  so the pair stays explicit.
- The source of truth for code is the git tag; the source of truth for the
  image is the file plus its SHA-256 in the release manifest.
- The firmware does not print a version string yet. Until it does, identify a
  flashed board by the release manifest and the image hash, not by `STATUS`.

## What belongs in a release

Each `vX.YY/` directory contains:

- flashable images for both targets;
- ELF files for verification and debugging;
- `MANIFEST.md` with the code commit, configuration hash, toolchain, build
  commands, validation evidence and flash procedure;
- `SHA256SUMS` covering every stored artifact.

The numeric configuration is embedded at build time from `robot.toml`. A release
manifest records the `robot.toml` hash as well as the code commit; rebuilding
from the tag must use that same file.

## Rollback

1. Read the tag's `MANIFEST.md` and check the state it was tested in.
2. Verify every artifact against `SHA256SUMS`.
3. Flash the matching Pico and STM32 images from the same release.
4. Do not rebuild from a later `robot.toml`: the image already contains the
   configuration it was validated with.

The full flash procedure, including the no-NRST power-button hold on the STM32,
is in the release manifest and in the target READMEs. No flashing or powered run
happens without explicit approval; bench work starts with wheels lifted and the
kill switch reachable.

## Adding the next release

After the code and tests are green, build both targets from a clean tree, copy
the images into a new `vX.YY/` directory, write the manifest and checksums, then
create an annotated tag pointing at the release commit. Do not edit an existing
release directory in place: a frozen image and its hash must never change.
