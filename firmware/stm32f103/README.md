# STM32F103 firmware (deferred vendor snapshot)

The STM32F103 keeps the power stage and FOC/current loop. During bring-up it
runs a patched third-party C firmware in speed/`SPD_MODE` configuration.

## Status

The vendor snapshot is **not yet fetched** by operator decision. No patch file
exists because a patch must be written against a pinned source tree. The mainboard
baud rate and exact frame field offsets therefore remain `UNVERIFIED` in
`docs/wiring.md` and `docs/protocol.md`.

## Procedure for the bring-up commit

1. From this directory, fetch the exact pinned revision (record the commit hash
   in the commit message and below):

   ```sh
   mkdir -p vendor
   git clone --depth 1 https://github.com/patoGarces/hoverrobot-firmware-hack-FOC vendor/upstream
   rm -rf vendor/upstream/.git
   ```

2. Copy the pinned tree into `vendor/` and remove the temporary clone. The
   snapshot must contain no nested `.git` directory and must be treated as
   read-only.
3. Apply exactly one patch from `patches/`, with a short rationale for why it is
   needed for our board.
4. Build with the toolchain and command used by upstream, recording the exact
   command here. Do not change pins or protocol without an ADR.
5. Flash with ST-Link, holding the power button during write because no NRST
   wire is connected. Record the exact flash command here.
6. Configure speed/`SPD_MODE` and the command timeout from `robot.toml`.
7. Verify speed commands and hall feedback with wheels lifted and the kill
   switch reachable. Only then mark the affected wiring facts `VERIFIED`.

## Reference only

`https://github.com/patoGarces/Proyecto-Final-HoverRobot-ESP32` documents a
proven control/telemetry approach. It is a reference, not a source to copy; our
target is Pico 2 W + Rust, and its pin map is not used.
