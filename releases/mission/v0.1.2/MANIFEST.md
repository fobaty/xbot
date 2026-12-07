# Raspberry Pi mission service release v0.1.2

| Field | Value |
|---|---|
| Release | `v0.1.2` |
| Target | Raspberry Pi Zero 2 W, aarch64 (64-bit Raspberry Pi OS) |
| Frozen on | 2026-12-06 |
| Code commit | `41df2a1bc21860d6a38bd5baf105c8beffc48bc4` |
| Code commit subject | `feat(robot): add link health, home calibration and a settings page` |
| `robot.toml` SHA-256 | `a0343ee98f21d21332b59e216b372b7fc361f7ac32b78ec7d1f0d98285be0433` |
| Release tag | `mission-v0.1.2` |

This release replaces `v0.1.1` as the default installed by `bootstrap.sh`. It is
a release of the Raspberry Pi side only; the Pico and STM32 firmware pair is
frozen separately as `v0.02` under tag `fw-v0.02`.

## Changes since v0.1.1

| Change | Why |
|---|---|
| Header link chips and round horizon/compass gauges | The operator can see mission UART, mainboard, radio and browser health without reading the log, and the drive view fits on one row. |
| CRSF link statistics | The Pico reports receiver RSSI, link quality, SNR, antenna and RF mode, so a weak uplink is visible before it drops. |
| Home calibration | Manual capture records the stance with the motors off; auto capture averages only low-correction balance passes, which removes a steady forward or backward pull instead of shifting the displayed zero. |
| `HOME`, `HOME_CMD` and `HOME_BASE` frames | The page can show capture progress, the effective RAM trim and the compiled `robot.toml` baseline. |
| Restore without a reboot | `Restore robot.toml trim` drops a bad RAM capture in `IDLE`; the permanent value stays `[control] pitch_trim_deg`. |
| Settings page | Calibration and network move off the drive card, which now carries only driving and important signals. |
| Client link API and `WEB` chip | Browser latency and reachability are reported next to the physical links. |

The service still speaks mission protocol version 2. `HOME`, `HOME_CMD` and
`HOME_BASE` are additive frame types, so a host that does not know them ignores
them. Baseline display and restore need Pico firmware `v0.02`; the rest works
with an older Pico image.

## Artifacts

| File | Size (bytes) | SHA-256 |
|---|---:|---|
| `xbot-mission-0.1.2-aarch64.tar.gz` | 1158876 | `5576ec6f3f19428ac4324b3472c765e2b4d20b7c946e99b8c40f02802e2cf2e3` |

`SHA256SUMS` repeats the hash in `sha256sum -c`-compatible form. The tarball
contains a `bundle/` directory:

- `xbot-mission` — static aarch64 ELF, 2327376 bytes, stripped,
  SHA-256 `3c293e9a5759012477f1724569a76281e30eca02c3d7501707836f02584e8aa8`;
- `install.sh`, `firstrun.sh`, `wifi_hotspot_manager.sh`;
- `xbot-mission.service`, `xbot-wifi.service`, `xbot-wifi-watchdog.service`;
- `mission.toml.example`, `network.conf.example`, `README.md`.

## Build environment

| Tool | Version |
|---|---|
| `rustc` | 1.99.1 (58cf8f9c3 2026-10-13) |
| `cargo` | 1.99.1 (5f94df478 2026-08-27) |
| Target | `aarch64-unknown-linux-musl` |
| Linker | Zig 0.17.1 through `deploy/mission/zig-linker.sh` |

Build command, from the repository root:

```sh
./deploy/mission/build.sh
```

## Validation

| Check | Result |
|---|---|
| `cargo fmt --all -- --check` | pass |
| `cargo check --workspace --all-targets` | pass |
| `cargo clippy --workspace --all-targets -- -D warnings` | pass |
| `cargo test --workspace` | pass (204 tests) |
| `cargo test --manifest-path firmware/pico2w/fw/Cargo.toml` | pass (49 codec tests) |
| `cargo test --manifest-path firmware/pico2w/core/Cargo.toml` | pass (80 tests) |
| Cross build, `file bundle/xbot-mission` | static aarch64 ELF, stripped |
| `shellcheck deploy/mission/*.sh` | pass |
| `sha256sum -c SHA256SUMS` and `tar -tzf` | pass |
| Browser smoke test | Drive and Settings routing, calibration inputs and the narrow stacked layout render with no script errors; the Pico was absent, so actions stayed disabled |

The `0.1.2` tree was deployed earlier to `pi@192.168.1.101`; the service was
active and `/healthz` returned `ok:true` with fresh telemetry from the robot.
The final bundle (Settings page, `HOME_BASE` display and restore) was not
re-deployed before freezing. The Pico `v0.02` image was flashed and enumerated
as USB CDC; no arming or powered drive was performed.

## Install

On a clean 64-bit Raspberry Pi OS Lite (Bookworm or later):

```sh
curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh \
  | sudo bash -s -- --version 0.1.2
```

`--version` may be omitted: `DEFAULT_VERSION` is `0.1.2`. The bootstrap script
fetches this directory from `main`, verifies `SHA256SUMS`, unpacks the bundle
and runs `install.sh`. It then asks for one reboot so the UART overlay takes
effect. There is no licence step and no interactive prompt.

The repository is private at the time of writing, so the anonymous request above
returns 404. Either pass `XBOT_MISSION_TOKEN`, or copy this directory to the Pi
and run `sudo ./bootstrap.sh --archive ./xbot-mission-0.1.2-aarch64.tar.gz`.
`deploy/mission/README.md` shows both forms.

## Rollback

The previous release directory stays untouched. To return to it:

```sh
curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh \
  | sudo bash -s -- --version 0.1.1
```

A rollback reuses the host configuration in `/etc/xbot/`: `install.sh` preserves
existing `mission.toml` and `network.conf` and only replaces the binary, units
and the network manager.
