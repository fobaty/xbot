# Mission computer deployment

Runs the XBOT web UI and the Raspberry Pi side of the mission UART on a
Raspberry Pi Zero 2 W. The Pico remains the safety authority: this service
requests mission arming, holds a browser deadman and stops sending torque the
moment the page or the link is lost.

## What gets installed

| Path | Purpose |
|---|---|
| `/usr/local/bin/xbot-mission` | Rust web service and mission-link transport |
| `/usr/local/lib/xbot/wifi_hotspot_manager.sh` | AP/STA NetworkManager manager |
| `/etc/systemd/system/xbot-mission.service` | Web service unit |
| `/etc/systemd/system/xbot-wifi.service` | Network manager unit |
| `/etc/xbot/mission.toml` | Bind address, web password, serial device (0600) |
| `/etc/xbot/network.conf` | AP SSID/password and optional uplink profile (0600) |
| `/opt/xbot` | Reserved for logs and future mission assets |

The service binds `0.0.0.0:8080` by default. It has no TLS because it runs on a
local AP or a trusted bench LAN; do not expose the port to the internet.

## Prerequisites

- Raspberry Pi OS Lite, 64-bit, Bookworm or later. Bookworm ships
  NetworkManager, which both the network script and the UI require.
- A user created by Raspberry Pi Imager (the scripts run as root and do not
  create a login account).
- Wired mission link: Pico GP6 TX → Pi GPIO15 RX, Pico GP7 RX → Pi GPIO14 TX,
  common ground. See [`docs/wiring.md`](../../docs/wiring.md).
- Wi-Fi country code if required by local regulation.

## Build on the workstation

```sh
./deploy/mission/build.sh
```

Produces `deploy/mission/bundle/` and
`deploy/mission/dist/xbot-mission-<version>-aarch64.tar.gz`. The default target
is `aarch64-unknown-linux-musl`, so the binary has no runtime library
dependencies. The script uses `aarch64-linux-gnu-gcc` when present, otherwise
Zig's C compiler through `zig-linker.sh`. Set `XBOT_LINKER` to override.

On an aarch64 Linux host the script builds natively and skips the cross linker.

## Install on a clean Raspberry Pi OS

A freshly flashed 64-bit Raspberry Pi OS Lite (Bookworm or later) needs one
command. It downloads the frozen bundle from this repository, verifies it and
runs the installer:

```sh
curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh | sudo bash
```

Pin a version or use a mirror:

```sh
curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh \
  | sudo bash -s -- --version 0.1.0
curl -fsSL https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh \
  | sudo bash -s -- --url https://example.invalid/xbot/mission
```

The repository is private at the time of writing, so the anonymous one-liner
returns 404. Pass a fine-grained token with read access to it, or copy the
release directory over and use `--archive`:

```sh
curl -fsSL -H "Authorization: Bearer ${XBOT_MISSION_TOKEN}" \
  https://raw.githubusercontent.com/fobaty/xbot/main/deploy/mission/bootstrap.sh \
  | sudo XBOT_MISSION_TOKEN="${XBOT_MISSION_TOKEN}" bash
```

```sh
# from the workstation, with releases/mission/v0.1.0/ already copied over
sudo ./bootstrap.sh --archive ./xbot-mission-0.1.0-aarch64.tar.gz
```

The bootstrap script requires an aarch64 OS with NetworkManager, fetches
`xbot-mission-<version>-aarch64.tar.gz` and `SHA256SUMS` from
`releases/mission/v<version>/`, verifies the hash, runs `install.sh` and asks for
one reboot so the UART overlay takes effect. It has no licence step, no account
and no interactive prompt; the generated credentials are printed at the end.
Release artifacts are stored in the repository, so no build happens on the Pi.

## Provision a card

Flash Raspberry Pi OS Lite with Raspberry Pi Imager, mount the boot partition
and run:

```sh
sudo ./deploy/mission/provision-sd.sh /Volumes/bootfs
```

Use `--boot-path /boot` for Bullseye, whose boot files live at `/boot` on the
device. Add `--ssh` if you want the SSH marker file. The script:

1. copies the bundle to `xbot-mission/` on the boot partition;
2. copies `firstrun.sh` next to `config.txt`;
3. appends a one-shot `systemd.run=/boot/firmware/firstrun.sh` hook to
   `cmdline.txt`.

On first boot `firstrun.sh` installs everything, generates the web password and
AP credentials, enables the UART (`enable_uart=1`, `dtoverlay=disable-bt`),
removes the serial console from the kernel command line, deletes the one-shot
hook and reboots. The second boot starts the web service and the network
manager.

Retrieve the generated credentials from the Pi:

```sh
sudo grep '^password' /etc/xbot/mission.toml
sudo grep '^AP_' /etc/xbot/network.conf
```

They are also printed by `install.sh` on the serial console during first boot.

## Install on an existing Pi

Copy the `deploy/mission/bundle/` directory to the Pi and run:

```sh
sudo ./install.sh
```

The installer is idempotent: existing `/etc/xbot/mission.toml` and
`/etc/xbot/network.conf` are preserved. It enables both units and restarts
them. Reboot after the first install so the UART overlay takes effect.

## Network behaviour

`wifi_hotspot_manager.sh` reads `/etc/xbot/network.conf` and:

1. waits for `wlan0` and enables the radio;
2. joins a saved uplink profile, preferring one whose SSID is currently visible;
3. with the uplink up, creates `uap0` and serves the access point beside it,
   always on the uplink channel — the BCM43430 AP + station combination is
   single-channel, and a mismatch tears the AP down as soon as the station
   tunes away;
4. when no uplink is in range, serves the AP on `wlan0` instead, so the robot
   stays reachable without a router;
5. uses `ipv4.method shared`, so NetworkManager owns DHCP, DNS and NAT for AP
   clients. The AP subnet is `10.42.0.0/24` (`AP_GATEWAY`).

AP activation is idempotent: a healthy AP on the right interface and channel is
left alone, and the uplink profile is only re-activated when it is down, so
clients are not dropped by the manager's own polling.

```sh
# /etc/xbot/network.conf
WIFI_MODE=auto    # default: uplink + AP beside it, AP-only when no uplink
WIFI_MODE=ap      # hotspot only on wlan0; the uplink is disconnected
WIFI_MODE=sta     # uplink only; no hotspot
WIFI_MODE=ap+sta  # same as auto, but never falls back to AP-only
```

Verified on the Zero 2 W with an iPhone: station stays associated and unicast
traffic flows while the robot is also connected to the router. Earlier reports
of clients dropping after a few seconds came from the manager restarting the
uplink connection on every poll, not from the radio.

The selected mode and every AP transition are logged:

```sh
journalctl -u xbot-wifi -f
```

In `auto`, the uplink probe is skipped while a client is attached to an AP that
runs on `wlan0` (no uplink), so the UI does not drop during a run.

Set `STA_CONNECTION` to a profile name to force a specific uplink. Leave it
empty to try the first saved Wi-Fi profile. Adding an uplink is easiest through
the Network panel while connected to the robot's AP.

## Service operations

```sh
systemctl status xbot-mission xbot-wifi
journalctl -u xbot-mission -f
curl -s http://127.0.0.1:8080/healthz
```

`xbot-mission.service` runs as root because `nmcli` needs to manage
NetworkManager profiles, but it keeps `ProtectSystem=strict`,
`NoNewPrivileges=yes`, `PrivateTmp=yes` and a single writable path for
NetworkManager profiles. The serial device and `/etc/xbot/mission.toml` are
read-only inputs.

The unit restarts on crash. Uptime, link counters, CRC errors, reconnects and
the last error are visible in the web UI. `/healthz` is a small probe: it
returns 200 with `ok`, `linkOpen` and `telemetryAgeMs`, where `ok` requires both
an open mission link and fresh telemetry.

## Safety contract

- The UI sends a SETPOINT frame every `[mission] control_period_ms`, including
  while disarmed, so the Pico keeps producing telemetry.
- ARM asks the Pico for mission authority. The Pico refuses unless the robot is
  idle, the gains and home are present, the sensors are fresh and no other
  authority is armed. The refusal reason is shown in the page.
- The browser refreshes the control lease while the page is visible. Hiding the
  tab, closing it, losing the network or a service crash expires the lease and
  zeroes the mission setpoints. The Pico also expires mission authority on its
  own after `[time] mission_authority_window_ms`.
- STOP clears the web lease and latches web ARM off. It is not the emergency
  stop; the hardware kill switch remains the emergency path.
- A lost UART, stale telemetry or a Pico disarm clears the web request. The
  service never retries an arm automatically.

## Bench test matrix

Run with the wheels lifted and the kill switch reachable.

| Case | Expected |
|---|---|
| No uplink, no saved profile | `XBOT-XXXX` AP appears; page loads at the AP address |
| Saved uplink reachable | Robot joins the LAN; AP appears only if the radio supports AP+STA |
| Wrong uplink password | AP fallback stays reachable; journal names the failed profile |
| Uplink lost after boot | AP fallback starts within one manager interval |
| Browser hidden or closed while armed | Mission lease expires; Pico disarms mission authority |
| UART unplugged while armed | Link error, web ARM latched off, zero setpoints sent |
| Pico refuses ARM | Page names the rejection (gains, home, tilt, stale sensor, other authority) |
| Service restart | Page reconnects; robot is not armed automatically |

## Limitations

- One radio means AP+STA concurrency is best-effort and driver-dependent.
- The page is served over plain HTTP on a local network. Anyone with the
  password can drive while the robot is mission-armed; keep the AP password and
  web password secret and use the kill switch for emergencies.
- Camera, LiDAR, mission power switching and sleep/wake are not part of this
  deployment.
