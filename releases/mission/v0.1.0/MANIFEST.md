# Raspberry Pi mission service release v0.1.0

| Field | Value |
|---|---|
| Release | `v0.1.0` |
| Target | Raspberry Pi Zero 2 W, aarch64 (64-bit Raspberry Pi OS) |
| Frozen on | 2026-12-05 |
| Code commit | `d62fb88` |
| Code commit subject | `feat(mission): bootstrap a clean Raspberry Pi OS from a frozen release` |
| `robot.toml` SHA-256 | `585d407f017faedccfcfed5e2d47d306f55ae248514052590d59cfeacc090f03` |
| Release tag | `mission-v0.1.0` |

This is the first frozen mission bundle: the `xbot-mission` web service and its
mission-link transport for the Pico UART, plus the systemd units, the
NetworkManager AP/STA manager and the example configurations. It is a release of
the Raspberry Pi side only; the Pico and STM32 firmware pair stays in `v0.01`.

## Artifacts

| File | Size (bytes) | SHA-256 |
|---|---:|---|
| `xbot-mission-0.1.0-aarch64.tar.gz` | 1066231 | `36468949ec0ea2f3ed1c7e8288a734090a652a1cfd1069d9e15423c02ed0bc99` |

`SHA256SUMS` repeats the hash in `sha256sum -c`-compatible form. The tarball
contains a `bundle/` directory:

- `xbot-mission` — static aarch64 ELF, 2100528 bytes, stripped;
- `install.sh`, `firstrun.sh`, `wifi_hotspot_manager.sh`;
- `xbot-mission.service`, `xbot-wifi.service`;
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

Zig supplies the musl startup objects, so `build.sh` adds
`-C link-self-contained=no` for that linker and the shim drops the two GNU ld
flags its lld rejects. The result is statically linked and has no runtime
library dependencies beyond the kernel.

## Validation

| Check | Result |
|---|---|
| `cargo fmt --all -- --check` | pass |
| `cargo check -p xbot-mission` | pass |
| `cargo clippy -p xbot-mission --all-targets -- -D warnings` | pass |
| `cargo test --workspace` | pass (run at `4a86019`; only docs, scripts and ignore rules changed since) |
| `cargo test --manifest-path firmware/pico2w/fw/Cargo.toml` | pass |
| Cross build, `file deploy/mission/bundle/xbot-mission` | static aarch64 ELF |
| `shellcheck deploy/mission/*.sh` | pass |
| `sha256sum` + `tar -tzf` of the archive | pass |

The binary was not executed on a Raspberry Pi while freezing this release and no
powered hardware run was performed. It was built from the source tree at the
commit above; the board-level checks are in `deploy/mission/README.md`.

## Install

On a clean 64-bit Raspberry Pi OS Lite (Bookworm or later):

```sh
curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh \
  | sudo bash -s -- --version 0.1.0
```

The bootstrap script fetches this directory from `main`, verifies `SHA256SUMS`,
unpacks the bundle and runs `install.sh`. It then asks for one reboot so the UART
overlay takes effect. There is no licence step and no interactive prompt.

The repository is private at the time of writing, so the anonymous request above
returns 404. Either pass `XBOT_MISSION_TOKEN`, or copy this directory to the Pi
and run `sudo ./bootstrap.sh --archive ./xbot-mission-0.1.0-aarch64.tar.gz`.
`deploy/mission/README.md` shows both forms.

## Rollback

The previous release directory, if any, stays untouched. To return to it:

```sh
curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh \
  | sudo bash -s -- --version <previous>
```

A rollback reuses the host configuration in `/etc/xbot/`; `install.sh` preserves
existing `mission.toml` and `network.conf` and only replaces the binary, units
and the network manager.
