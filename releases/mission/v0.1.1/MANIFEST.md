# Raspberry Pi mission service release v0.1.1

| Field | Value |
|---|---|
| Release | `v0.1.1` |
| Target | Raspberry Pi Zero 2 W, aarch64 (64-bit Raspberry Pi OS) |
| Frozen on | 2026-12-06 |
| Code commit | `e76581a` |
| Code commit subject | `chore(release): prepare the mission 0.1.1 bundle` |
| `robot.toml` SHA-256 | `a0343ee98f21d21332b59e216b372b7fc361f7ac32b78ec7d1f0d98285be0433` |
| Release tag | `mission-v0.1.1` |

This release replaces `v0.1.0` as the default installed by `bootstrap.sh`. It is
a release of the Raspberry Pi side only; the Pico and STM32 firmware pair stays
in `v0.01`.

## Changes since v0.1.0

| Change | Why |
|---|---|
| `mission_authority_window_ms` 300 -> 600 | A congested 2.4 GHz uplink delayed the browser's control tick past 300 ms and the service kept disarming with `web control lease expired`. The Pico's own 300 ms window never sees the gap because setpoints still stream every 50 ms over the local UART. |
| Access point subnet `192.168.11.0/24` | The hotspot used the office router's own `192.168.10.0/24`, so a client joined to both networks sent every packet to the wrong gateway. |
| Hotspot pinned to WPA2-PSK with CCMP | Recent iOS and Android clients refuse an access point that still offers TKIP. PMF is disabled by name, not by the version-dependent numeric enum. |
| `xbot-wifi-watchdog.service` | The manager decided the mode once at boot, so a router that disappeared afterwards left the robot unreachable. The watchdog starts the hotspot after 60 s without a usable uplink. |
| Wi-Fi power save disabled on the station profile | The brcmfmac power-save cycle added hundreds of milliseconds of latency to the control path. |

## Artifacts

| File | Size (bytes) | SHA-256 |
|---|---:|---|
| `xbot-mission-0.1.1-aarch64.tar.gz` | 1140271 | `91c8ef73ec9b6ad773b08179b654419be158258b7be8c559fce6bbb3e0e9e12f` |

`SHA256SUMS` repeats the hash in `sha256sum -c`-compatible form. The tarball
contains a `bundle/` directory:

- `xbot-mission` — static aarch64 ELF, 2275912 bytes, stripped,
  SHA-256 `d7f782688bb425da9baceb22cac908b26ba4b631fc7697c99eb14697cf36747e`;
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
| `cargo test --workspace` | pass (179 tests) |
| `cargo test --manifest-path firmware/pico2w/fw/Cargo.toml` | pass (38 tests) |
| Cross build, `file bundle/xbot-mission` | static aarch64 ELF, stripped |
| `shellcheck deploy/mission/*.sh` | pass |
| `sha256sum -c SHA256SUMS` and `tar -tzf` | pass |

Unlike `v0.1.0`, this bundle was exercised on the hardware. On the robot
(`pi@192.168.10.193`, Raspberry Pi Zero 2 W): the station profile joined the
uplink, the service held an ARM for 2095 s with zero `web control lease
expired` lines, two clients associated with the hotspot and received
`192.168.11.11` and `192.168.11.91`, and the watchdog started the hotspot 64 s
after the uplink was blackholed and stayed quiet while the uplink was healthy.
The tarball itself was not re-installed on the board after freezing; the same
tree was deployed there with `deploy/mission/update.sh --full`.

## Install

On a clean 64-bit Raspberry Pi OS Lite (Bookworm or later):

```sh
curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh \
  | sudo bash -s -- --version 0.1.1
```

`--version` may be omitted: `DEFAULT_VERSION` is `0.1.1`. The bootstrap script
fetches this directory from `main`, verifies `SHA256SUMS`, unpacks the bundle
and runs `install.sh`. It then asks for one reboot so the UART overlay takes
effect. There is no licence step and no interactive prompt.

The repository is private at the time of writing, so the anonymous request above
returns 404. Either pass `XBOT_MISSION_TOKEN`, or copy this directory to the Pi
and run `sudo ./bootstrap.sh --archive ./xbot-mission-0.1.1-aarch64.tar.gz`.
`deploy/mission/README.md` shows both forms.

## Rollback

The previous release directory stays untouched. To return to it:

```sh
curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh \
  | sudo bash -s -- --version 0.1.0
```

A rollback reuses the host configuration in `/etc/xbot/`: `install.sh` preserves
existing `mission.toml` and `network.conf` and only replaces the binary, units
and the network manager. Note that `v0.1.0` carries the 300 ms window and the
`192.168.10.0/24` hotspot; rolling back reintroduces both problems.
