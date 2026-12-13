# Releases

This directory owns the frozen firmware images used for rollback and the frozen
Raspberry Pi mission bundle. A firmware release is a
**matched pair** of the Pico 2 W and STM32F103 images built from one repository
commit. Flashing one target from one release and the other target from another
is not supported: the two images share the command/feedback contract and the
`robot.toml` build-time configuration.

## Layout

Releases are grouped by target and then by version:

```
releases/
├── pico2w/
│   └── v0.03/
│       ├── MANIFEST.md
│       ├── SHA256SUMS
│       ├── xbot-fw-v0.03.elf
│       └── xbot-fw-v0.03.uf2
├── stm32f103/
│   └── v0.03/
│       ├── MANIFEST.md
│       ├── SHA256SUMS
│       ├── hover-v0.03.bin
│       └── hover-v0.03.elf
└── mission/
    └── v0.1.2/
        ├── MANIFEST.md
        ├── SHA256SUMS
        └── xbot-mission-0.1.2-aarch64.tar.gz
```

Older versions keep the same shape under their own directory and tag. A target
directory contains only that target's artifacts. The firmware pair is tied
together by the shared `v0.03` version and the `fw-v0.03` tag.

## Version scheme

- `v0.01`, `v0.02`, ... are release sets. The number lives in the tag and in
  the target directories, not in the firmware image yet.
- The first frozen set, `v0.01`, is the first minimally working pair: the robot
  balances and drives from the USB console.
- The second frozen set, `v0.02`, adds runtime home calibration, CRSF link
  statistics and the mission frames that report the compiled baseline. The
  STM32 image is byte-identical to `v0.01`; it is still stored so the pair stays
  explicit.
- The current set, `v0.03`, fixes the watchdog re-arm path and grows `DETAIL`
  from 31 to 47 bytes so the host can name the counter-only guards. Mission
  0.1.7 rejects the `v0.02` frame, so the Pico half of this pair is required.
  The STM32 image is byte-identical to `v0.02` and does not need a reflash.
- A later release may contain an unchanged target; both targets are still stored
  so the pair stays explicit.
- The source of truth for code is the git tag; the source of truth for the
  image is the file plus its SHA-256 in the target manifest.
- The firmware does not print a version string yet. Until it does, identify a
  flashed board by the release manifest and the image hash, not by `STATUS`.

## What belongs in a target directory

Each `releases/<target>/vX.YY/` directory contains:

- the flashable image;
- the ELF file for verification and debugging;
- `MANIFEST.md` with the code commit, configuration hash, toolchain, build
  command, validation evidence, flash procedure and a link to the paired target;
- `SHA256SUMS` covering every stored artifact in that directory.

The numeric configuration is embedded at build time from `robot.toml`. A release
manifest records the `robot.toml` hash as well as the code commit; rebuilding
from the tag must use that same file.

## Rollback

1. `git checkout fw-v0.02`.
2. Read both target manifests and check the state they were tested in.
3. Verify each directory against its own `SHA256SUMS`:

   ```sh
   cd releases/pico2w/v0.02 && shasum -a 256 -c SHA256SUMS
   cd releases/stm32f103/v0.02 && shasum -a 256 -c SHA256SUMS
   ```

4. Flash the matching Pico and STM32 images from the same release. A mission
   host that predates `v0.03` is needed too: 0.1.7 rejects the 31-byte `DETAIL`.
5. Do not rebuild from a later `robot.toml`: the image already contains the
   configuration it was validated with.

The pair before `v0.02` remains under `fw-v0.01`.

The full flash procedure, including the no-NRST power-button hold on the STM32,
is in each target manifest and in the target READMEs. No flashing or powered run
happens without explicit approval; bench work starts with wheels lifted and the
pack disconnect within reach.

## Adding the next release

After the code and tests are green, build both targets from a clean tree, copy
each image into `releases/<target>/vX.YY/`, write the per-target manifest and
checksums, then create an annotated tag pointing at the release commit. Do not
edit an existing release directory in place: a frozen image and its hash must
never change.

## Mission computer releases

The Raspberry Pi service is released separately from the matched firmware pair.
It is not flashed onto a board and does not share the `fw-` tags:

```
releases/
└── mission/
    └── v0.1.2/
        ├── MANIFEST.md
        ├── SHA256SUMS
        └── xbot-mission-0.1.2-aarch64.tar.gz
```

`v0.1.2` follows the `xbot-mission` package version and the `mission-v0.1.2`
tag. The tarball holds the `bundle/` directory consumed by `install.sh`: the
static aarch64 binary, systemd units, the AP/STA manager and the example configs.
It is built with `deploy/mission/build.sh`; the Pi never compiles it.

`deploy/mission/bootstrap.sh` reads the same directory, so a clean Raspberry Pi
OS installs a named version without a checkout or a build:

```sh
curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh \
  | sudo bash -s -- --version 0.1.2
```

The bootstrap script verifies `SHA256SUMS` before running the installer and has
no licence step. Adding a mission version means: build the bundle, copy it here,
write the manifest and checksums, tag `mission-vX.Y.Z`, and leave the previous
directory untouched.
