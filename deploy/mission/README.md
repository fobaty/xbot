# Mission computer deployment

Runs the XBOT web UI and the Raspberry Pi side of the mission UART on a
Raspberry Pi Zero 2 W. The Pico remains the safety authority: this service
requests mission arming, holds a browser deadman and stops sending torque the
moment the page or the link is lost.

## What gets installed

| Path | Purpose |
|---|---|
| `/usr/local/bin/xbot-mission` | Rust web service and mission-link transport |
| `/usr/local/lib/xbot/wifi_hotspot_manager.sh` | Wi-Fi/network manager (LogicGate-compatible) |
| `/etc/systemd/system/xbot-mission.service` | Web service unit |
| `/etc/systemd/system/xbot-wifi.service` | Network manager unit |
| `/etc/xbot/mission.toml` | Bind address, web password, serial device (0600) |
| `/etc/xbot/network.conf` | AP SSID/password and gateway (0600) |
| `/opt/xbot` | Reserved for logs and future mission assets |

The service binds `0.0.0.0:8080` by default. It has no TLS because it runs on a
local AP or a trusted bench LAN; do not expose the port to the internet.

## Prerequisites

- Raspberry Pi OS Lite, 64-bit, Bookworm or later. Bookworm ships
  NetworkManager, which both the network script and the UI require. `iw`,
  `nftables` (or `iptables`) and a `dnsmasq` binary for shared-mode DHCP are
  part of the base image.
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

`wifi_hotspot_manager.sh` reads `/etc/xbot/network.conf` and uses the radio in
one of two exclusive modes:

1. it joins the most recently used saved uplink, then any other saved network
   that is currently in range, and keeps that station link;
2. if no saved network answers, it serves the access point on `wlan0` at
   `GATEWAY` with DHCP and DNS from NetworkManager's shared mode;
3. with an uplink it sets `ip_forward`, masquerades `192.168.10.0/24` out of the
   default-route interface and inserts `FORWARD` accept rules in both
   directions, so AP clients get internet even when another firewall owns the
   `FORWARD` policy.

The mode is decided once at start: the access point does not appear while an
uplink is connected, and the uplink is not retried while the access point is up.
Restart the unit after the network changes. `--force-ap` disconnects the station
and serves the hotspot regardless of saved networks; `--force` reconnects a
saved uplink from scratch.

```sh
# /etc/xbot/network.conf
SSID=XBOT_C15D            # access point name
PASS=xBot54321            # WPA2-PSK passphrase (8..=63 characters)
GATEWAY=192.168.10.1      # AP subnet and gateway
```

The access point profile is rebuilt on every run on channel `7`, with WPA2-PSK
and 802.11w (PMF) explicitly disabled: the brcmfmac firmware rejects the group
key install when PMF is negotiated, after which clients associate but receive no
unicast traffic. A failed activation recycles the radio (Wi-Fi off/on) and
retries once, because brcmfmac can stay wedged in station mode otherwise.

Every transition is logged:

```sh
journalctl -u xbot-wifi -b
```

`xbot-wifi.service` is a oneshot unit: it configures the network once at boot
and leaves the result in place. Restart it after changing the configuration or
after moving the robot to another router.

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
| No uplink, no saved profile | `XBOT_XXXX` AP appears at `192.168.10.1`; page loads |
| Saved uplink reachable | Robot joins the LAN; no access point is served |
| Wrong uplink password | Hotspot appears; journal names the failed profile |
| AP activation fails | Radio is power-cycled once and retried; journal shows the retry |
| Uplink lost after boot | Nothing changes until `systemctl restart xbot-wifi` |
| Browser hidden or closed while armed | Mission lease expires; Pico disarms mission authority |
| UART unplugged while armed | Link error, web ARM latched off, zero setpoints sent |
| Pico refuses ARM | Page names the rejection (gains, home, tilt, stale sensor, other authority) |
| Service restart | Page reconnects; robot is not armed automatically |

## Limitations

- The access point and a Wi-Fi uplink are exclusive: with a reachable saved
  network the robot has no hotspot. Restart the unit with `--force-ap` to serve
  the hotspot instead.
- On the Zero 2 W the access point is still unreliable: clients associate and
  receive a DHCP lease, then unicast from the AP stops. A `hostapd` access point
  with 802.11n disabled held a client for 12 seconds in a bench test but was not
  verified further; use the station mode or an external access point until that
  is resolved.
- `xbot-wifi.service` is a oneshot unit: it applies the configuration once at
  boot. Restart it after moving the robot to another network.
- The page is served over plain HTTP on a local network. Anyone with the
  password can drive while the robot is mission-armed; keep the AP password and
  web password secret and use the kill switch for emergencies.
- Camera, LiDAR, mission power switching and sleep/wake are not part of this
  deployment.
