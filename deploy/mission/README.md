# Mission computer deployment

Runs the XBOT web UI and the Raspberry Pi side of the mission UART on a
Raspberry Pi Zero 2 W. The Pico remains the safety authority: this service
requests mission arming, holds a browser deadman and stops sending torque the
moment the page or the link is lost.

## What gets installed

| Path | Purpose |
|---|---|
| `/usr/local/bin/xbot-mission` | Rust web service and mission-link transport |
| `/usr/local/bin/xbot-map` | Offline mapping pass: one recorded run in, one map file out |
| `/usr/local/lib/xbot/wifi_hotspot_manager.sh` | Wi-Fi manager: joins a saved uplink and serves the concurrent access point |
| `/usr/local/lib/xbot/network_debug.sh` | Opt-in network diagnostic sampler writing persistent samples to `/var/log/xbot/net-debug.log` |
| `/etc/systemd/system/xbot-mission.service` | Web service unit |
| `/etc/systemd/system/xbot-wifi.service` | Network manager unit |
| `/etc/systemd/system/xbot-wifi-watchdog.service` | Samples the uplink every 10 s and starts the hotspot after 60 s without one |
| `/etc/systemd/system/xbot-net-debug.service` | Optional network diagnostic sampler; disabled until started explicitly |
| `/etc/xbot/mission.toml` | Bind address, web password, serial devices, logging (0600) |
| `/etc/xbot/network.conf` | AP SSID/password and gateway (0600) |
| `/opt/xbot` | Installed `README.md` and the Wi-Fi manager's saved uplink |
| `/var/lib/xbot/logs` | Rotating JSONL archive, created by `StateDirectory=xbot` |
| `/var/lib/xbot/maps` | Saved occupancy maps for `[navigation]` |
| `/var/lib/xbot/motion-runs` | Bounded 50 Hz motion traces toggled from the web UI, pruned by the service |
| `/var/lib/xbot/recordings` | Bounded microphone clips, camera snapshots, plus the noise log CSV and event clips, created and pruned by the service |
| `/var/lib/xbot/tls` | Local CA, HTTPS leaf certificate and private keys, created on first start |
| `/var/lib/xbot/ui-settings.json` | Shared ToF overlay switches, 180° flip and camera alignment, created on first change |

The service binds `0.0.0.0:443` and terminates TLS itself. It runs on a local
AP or a trusted bench LAN; do not expose the port to the internet.

On first start it generates a local ECDSA P-256 CA in `/var/lib/xbot/tls` and
signs a leaf certificate for `tls_names` (default `xbot.local`, `localhost`,
`192.168.11.1`, `127.0.0.1`). The leaf is valid for 396 days and is re-signed
at startup once it is older than 300 days, so the CA stays stable. If the page
is opened through an uplink LAN address, add that address to `tls_names` and
restart the service.

Browsers warn until they trust the local CA; the private key never leaves the
Pi, and every client that installs the CA trusts only the robot's certificates.
Copy `/var/lib/xbot/tls/ca.pem` from the Pi and install it as a trusted root:

- macOS: `sudo security add-trusted-cert -d -r trustRoot -k /Library/Keychains/System.keychain ca.pem`
- iOS/iPadOS: AirDrop or email `ca.pem` (rename to `ca.crt` if the import is
  refused), install the profile, then enable it under Settings > General >
  About > Certificate Trust Settings.
- Android: Settings > Security > Encryption & credentials > Install a
  certificate > CA certificate.
- Linux/Windows: import it into the system trust store or the browser's
  trusted roots.

Renaming or regenerating the CA (for example after deleting `/var/lib/xbot/tls`)
invalidates the trust installed on every client.

## Prerequisites

- Raspberry Pi OS Lite, 64-bit, Bookworm or later. Bookworm ships
  NetworkManager, which both the network script and the UI require. `iw`,
  `nftables` (or `iptables`) and a `dnsmasq` binary for shared-mode DHCP are
  part of the base image.
- A user created by Raspberry Pi Imager (the scripts run as root and do not
  create a login account).
- Wired mission link: Pico GP16 TX → Pi GPIO15 RX, Pico GP17 RX → Pi GPIO14 TX,
  common ground. See [`docs/wiring.md`](../../docs/wiring.md).
- `alsa-utils` when `[audio] enabled = true`: the service spawns `arecord` and
  `aplay`, and a missing binary shows as an error on the Settings card.
- `mpg123` for online radio playback and `espeak-ng` (Ukrainian `uk` for
  Cyrillic phrases, English `en` otherwise) for speech playback when radio and
  speech are used; a missing binary
  is reported on the Settings card without stopping capture.
- `device-tree-compiler` (`dtc`) when `[audio] enabled = true`: `install.sh`
  compiles `xbot-audio.dts` into `/boot/firmware/overlays/xbot-audio.dtbo`.
  Without `dtc` the installer keeps the existing audio configuration.
- `rpicam-apps` when `[camera] enabled = true`: the service spawns
  `rpicam-vid`/`rpicam-still`, and a missing binary shows as a capture error on
  the Camera card. Enable CSI capture in the boot firmware if the image does
  not already do so.
- Wi-Fi country code if required by local regulation.

## Build on the workstation

```sh
./deploy/mission/build.sh
```

Produces `deploy/mission/bundle/` and
`deploy/mission/dist/xbot-mission-<version>-aarch64.tar.gz`. The default target
is `aarch64-unknown-linux-musl`, so the binary has no runtime library
dependencies. The script uses `aarch64-linux-gnu-gcc` when present, otherwise
Zig's C compiler through `zig-linker.sh`. Set `XBOT_LINKER` to override. When
Zig is selected, `zig-cc.sh` and `zig-ar.sh` also provide the target C compiler
and archiver that `ring` needs through the `cc` crate; with a GNU cross
toolchain set `CC_aarch64_unknown_linux_musl` to that compiler.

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
  | sudo bash -s -- --version 0.1.2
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
# from the workstation, with releases/mission/v0.1.2/ already copied over
sudo ./bootstrap.sh --archive ./xbot-mission-0.1.2-aarch64.tar.gz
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
AP credentials, writes the AP configuration, enables the UART
(`enable_uart=1`, `dtoverlay=disable-bt`), enables I2C1 for the battery gauge
(`dtparam=i2c_arm=on`), removes the serial console from the kernel command line,
deletes the one-shot hook and reboots. The reboot starts the web service and the
network manager with the new UART.

Retrieve the generated credentials from the Pi:

```sh
sudo grep '^password' /etc/xbot/mission.toml
sudo grep -E '^(SSID|PASS)=' /etc/xbot/network.conf
```

They are also printed by `install.sh` on the serial console during first boot.

## Install on an existing Pi

Copy the `deploy/mission/bundle/` directory to the Pi and run:

```sh
sudo ./install.sh
```

The installer is idempotent: existing `/etc/xbot/mission.toml` and
`/etc/xbot/network.conf` are preserved. It also prepares the radio itself: it
unblocks the Wi-Fi radio, hands `wlan0` back to NetworkManager when an image left
it unmanaged, writes `network.conf` on the first install, enables both network
units and starts them immediately, then prints whether the robot joined an
uplink or serves the access point. Reboot after the first install so the UART
overlay takes effect.

## Fast update loop

The web UI is compiled into the binary, so every change needs a rebuild and a
binary swap. One command does both over SSH:

```sh
./deploy/mission/update.sh pi@xbot.local
```

It cross-builds the aarch64 bundle, streams `xbot-mission` to the Pi, verifies
the sha256, installs it and restarts the unit. `/etc/xbot` is not touched and
no reboot is needed. The host may also come from `XBOT_PI`; an `~/.ssh/config`
alias keeps the command short.

```sh
XBOT_PI=pi@xbot.local ./deploy/mission/update.sh
./deploy/mission/update.sh pi@xbot.local --no-build   # reuse the last bundle
./deploy/mission/update.sh pi@xbot.local --full       # unit, Wi-Fi or installer changes
```

`--no-build` ships `bundle/xbot-mission` exactly as it stands on the
workstation. Use it only when nothing under `app/`, `docs/` or `firmware/` has
changed since that build: a stale bundle silently keeps the old page and the old
protocol, which looks like "the change did not apply" rather than like a
deployment error. When in doubt, run without the flag.

## Pulling motion recordings

The web page toggles 50 Hz motion recordings into `/var/lib/xbot/motion-runs`.
To copy them to the workstation for `xbot-metrics`:

```sh
./deploy/mission/pull-runs.sh pi@xbot.local runs/latest
```

The destination defaults to `./runs` when omitted; `XBOT_PI` sets the host.
See `docs/diagnostics.md` for batch summaries and before/after comparison.

`--full` syncs the bundle and runs `install.sh`, which is required when
`xbot-mission.service`, `xbot-wifi.service`, `xbot-wifi-watchdog.service`,
`wifi_hotspot_manager.sh` or `install.sh` change. It also reruns the network
setup, so an active access point is recreated once and its clients reconnect. The
embedded page, `app.js` and `style.css` are served with `Cache-Control: no-store`,
so a normal reload picks up the new UI without a hard refresh.

The JSONL logging release adds `StateDirectory=xbot` to the unit, so its first
deploy needs `--full`. A fast deploy still runs, but an existing
`ProtectSystem=strict` unit cannot create `/var/lib/xbot/logs`: the archive is
disabled with a journal error and the in-memory tail keeps working.

The audio release also needs `--full`: `install.sh` compiles
`xbot-audio.dts` into `/boot/firmware/overlays/xbot-audio.dtbo`, replaces the
earlier `dtoverlay=adau7002-simple` line with `dtoverlay=xbot-audio`, keeps
`dtparam=audio=off`, and then asks for a reboot. The `xbot-audio` overlay is the
full-duplex card: INMP441 capture on GPIO20 and MAX98357A playback on GPIO21
share GPIO18/19 clocks, with `SD_MODE` on GPIO16. A compile failure or missing
`dtc` leaves the existing audio configuration untouched. The same run
uncomments or appends `dtparam=i2c_arm=on` so the battery gauge on I2C1 is
reachable. An existing `/etc/xbot/mission.toml` is preserved, so add the
section by hand to enable capture:

```toml
[audio]
enabled = true
device = "plughw:CARD=xbotmic,DEV=0"
```

Without it the service reports `disabled` on the Settings card and never starts
`arecord`. The rate, VAD gate, clip cap and playback defaults come from
`robot.toml [audio]` and need a rebuild to change. Playback command overrides
(`aplay_command`, `mpg123_command`, `speech_command`) default to the binaries
on `PATH`. Runtime gain, VAD, radio volume, speech volume, the radio URL and
the speech phrase list are saved under the recordings directory and survive a
restart. Noise logs use the same capture task and are
written to `/var/lib/xbot/recordings/noise`: one CSV row per second, stamped
with the Pi's local time, plus short WAV clips for loud events, capped at 12
hours. The event threshold comes from `robot.toml [audio] noise_event_*` and
also needs a rebuild. A service restart ends the running session, because the
session name lives in memory; start the log after the last deploy of the day.

After the reboot, verify both directions of card `xbotmic`:

```sh
arecord -l
aplay -l
arecord -D plughw:CARD=xbotmic,DEV=0 -f S16_LE -r 16000 -c 1 -d 3 ./mic.wav
aplay -D plughw:CARD=xbotmic,DEV=0 ./tone.wav
sudo dmesg | grep voicehat
```

The codec DAI runs 48 kHz stereo S32_LE and `plughw` resamples capture to
16 kHz mono; playback starts with `voicehat-codec: Enabling audio amp...` and
stops with `Disabling audio amp...` as `SD_MODE` on GPIO16 toggles. The service
runs `mpg123` for online radio and `espeak-ng` for speech, scales PCM in
software (the card exposes no mixer), and feeds raw PCM to `aplay`; only one
playback source plays at a time while capture continues.

## Camera

The camera is disabled by default and no capture process ever starts at boot.
`install.sh` writes a `[camera]` block with `enabled = false`:

```toml
[camera]
enabled = false
device = "0"
still_command = "rpicam-still"
video_command = "rpicam-vid"
directory = "/var/lib/xbot/recordings/camera"
rotation = 0
```

Fit a CSI camera (22-pin connector; 15-pin modules use the adapter cable),
install `rpicam-apps`, then set `enabled = true` in `/etc/xbot/mission.toml`
and restart `xbot-mission`. With it enabled, the Drive view's Camera card
activates an MJPEG stream only on request and stops it when the card is
stopped, logged out, or no viewer remains for the idle timeout. A reload,
Settings visit or brief hidden tab detaches the viewer and reattaches
automatically while the stream is still active. The Rotate 180° button in
Settings flips the image live and saves the choice in
`.camera-orientation.json` under the camera directory.
Manual snapshots and opt-in warn/error mission-event snapshots share
`/var/lib/xbot/recordings/camera` and are pruned to `max_files` and
`max_total_mb` (`256` and `128` unless overridden). Event snapshots stay off
until enabled in the Settings Camera card; the choice persists in
`.camera-orientation.json` next to the rotation. Geometry,
frame rate, JPEG quality, timeouts, advisory thresholds and the event cooldown
come from `robot.toml [camera]` and need a rebuild to change. Advisory vision
is a frame-difference cue only and never drives control or safety. No
continuous recording runs. The Camera & ToF card's overlay switch, floor
filter, 180° flip and alignment sliders are saved on the mission computer in
`[ui] settings_file` (`/var/lib/xbot/ui-settings.json`) so every browser sees
the same view; they survive service restarts, browser changes and Pico
reflashes, and deleting that file resets them to defaults. The firmware
orientation remains `robot.toml [tof] flip_180`. With the floor filter off, the
ToF overlay draws all 64 zones: masked floor zones keep their real returns in
the distance palette with a dashed outline and distance label, while only
unmasked zones feed the Pico gate.
Details: [`docs/camera.md`](../../docs/camera.md).

## Dashboard and working point

The Drive card draws the left and right wheel speeds as top-view tire gauges
beside the stick. The accent tread lug moves against the compiled
`limits.wheelSpeedLimitRpm` limit, centred when stopped and toward the top for
forward speed.

The Settings **Tuned working point** card summarises the values compiled from
`robot.toml` into the Pico image and the mission service: the six balance gains,
runtime `TUNE` state, drive and recovery limits, steering and mainboard scale,
mission deadband, arm gate/settle, ToF gate, active RAM trim against the
`robot.toml` baseline, auto-home state, and the BNO055 saved profile/live
calibration. The same data is available in `/api/state` under `tuning`, `home`,
`imuCalibration` and `bench`; compiled configuration persists, while RAM home
trim (changed only by an explicit `HOME_CMD` capture or baseline restore) and
runtime `TUNE` are RAM only. The ephemeral bounded zero-command HOLD offset is
reported under `holdStatus` in `/api/state` and in each recorded motion frame;
it is never folded into the home trim. Use the card to confirm that the Pico
image and mission service were built from the same `robot.toml`.

## Raspberry Pi telemetry and shutdown

The Settings **Raspberry Pi** card polls `GET /api/rpi` every 2 s while the
page is visible. It reads procfs/sysfs for hostname, Pi model, OS, kernel,
uptime, load average, CPU cores and usage delta, CPU temperature, RAM, swap and
root filesystem usage from `df -Pk /`. Missing optional files show as `--`; a
host without `/proc/stat` or `/proc/meminfo` reports `available: false` with an
error string instead of failing the request.

The Shutdown button confirms in the browser, then posts to authenticated
`POST /api/rpi/shutdown`. The service refuses with `409` while mission arming
is requested or active, while fresh telemetry reports BALANCE/DAMPING or a
non-IDLE Pico, while navigation is engaged, or while a bench motor demand is
pending. A closed link or missing fresh telemetry is already offline and
allowed. When allowed, the service runs `systemctl --no-block poweroff` as
root and reports a `503` if the command fails.

## Device inventory and gauge link test

The Settings **Raspberry Pi devices** card runs a read-only inventory of the
Pi buses and compares them with the endpoints configured in
`/etc/xbot/mission.toml`. Opening Settings starts a scan and **Scan buses**
reruns it via authenticated `POST /api/devices/scan`; one scan must not overlap
another active probe.

- **I2C** enumerates `/dev/i2c-*` and probes addresses `0x03..=0x77` with the
  standard SMBus quick-write ioctl used by `i2cdetect`. The configured
  `[gauge]` device and address (`/dev/i2c-1`, `0x55`) are marked present,
  missing or disabled.
- **1-Wire** reads `/sys/bus/w1/devices` and lists the bus master and slave
  IDs; a missing `w1-gpio` overlay reports the bus unavailable.
- **USB** reads `/sys/bus/usb/devices`, skips root hubs and lists vendor/product
  IDs, product, manufacturer, serial and speed. The LiDAR CP2102 adapter
  (`10c4:ea60`) is expected when `[lidar] enabled = true`.
- **UART** lists real serial ports from `/sys/class/tty` and checks the
  mission-link device (`[link] device`, normally `/dev/serial0`) and the LiDAR
  port (`[lidar] device`, normally `/dev/xbot-lidar`) for existence. It never
  opens them, so a scan cannot disturb the mission link or LiDAR stream.

**Test BQ34Z100** posts to authenticated `POST /api/devices/gauge-stability`
and repeats 20 voltage-register reads (`0x08`) at 20 ms spacing on the
configured gauge. The card reports successful reads, success percentage,
min/avg/max successful-read latency, last voltage, grouped error messages and a
verdict: `stable` (all reads succeeded), `unstable` (some succeeded), `no-link`
(none succeeded or the device could not be opened) or `disabled` (`[gauge]
enabled = false`). The check itself never changes the gauge polling switch,
background sampler, history, setpoints or Pico link. It serialises with the
bus scan so the two diagnostics cannot distort each other.

## Network behaviour

`wifi_hotspot_manager.sh` reads `/etc/xbot/network.conf` and selects one of
three layouts:

1. **uplink only** — on a single-vif radio (Pi 3B, Pi Zero W) a reachable saved
   network is the only link and no access point is served;
2. **uplink plus access point** — on a dual-vif radio (Zero 2 W, Pi 4/5) the
   station stays on `wlan0` and the access point runs on `uap0` at `GATEWAY`;
3. **access point only** — with no saved network in range the access point is
   served on `uap0`, or on `wlan0` when the interface cannot be created.

The manager first tries the most recently used saved uplink, then any other
saved network that is in range. With an uplink it sets `ip_forward`, masquerades
`192.168.11.0/24` out of the default-route interface and inserts `FORWARD`
accept rules in both directions, so AP clients get internet even when another
firewall owns the `FORWARD` policy.

The mode is decided once at start, and `xbot-wifi-watchdog.service` keeps
watching afterwards. It samples the uplink every 10 s and never reruns the
manager while an access point is active: after 60 s without a usable uplink
(the station profile is gone, or its gateway stops answering) it starts the
hotspot once, so an uplink that disappears after boot does not strand the robot.
An active access point is left alone, so its BSSID and client associations stay
stable; an earlier watchdog reran the whole manager every 10 s, which reset
`uap0` and prevented clients from finishing association. The station is not
retried while the access point serves clients: restart `xbot-wifi` to return to
station-first. `--force-ap` disconnects the station and serves the hotspot
regardless of saved networks; `--force` reconnects a saved uplink from scratch.

Joining or switching the uplink from the page restarts `xbot-wifi` once, because
the access point has to move to the station's new channel; an AP left on the old
channel drops every client. The restart is in the journal and takes the AP down
for a few seconds, so a browser served by the AP reconnects after it.

Every profile the page creates stores its PSK in
`/etc/NetworkManager/system-connections` with `psk-flags` 0. A profile that kept
the passphrase in an agent keyring (`psk-flags` 1 or 2) can never be activated by
this deployment, because every `nmcli` call runs with stdin closed; the page then
reports that the profile has no saved password and prefills the Join form, which
rewrites the profile with the secret.

```sh
# /etc/xbot/network.conf
SSID=XBOT_C15D            # access point name
PASS=xBot54321            # WPA2-PSK passphrase (8..=63 characters)
GATEWAY=192.168.11.1      # AP subnet and gateway; must not collide with the LAN
```

The access point profile is rebuilt on every manager run, not on every watchdog
tick. It uses WPA2-PSK with CCMP for both pairwise and group ciphers, and PMF is
disabled. On a concurrent link it follows the station channel; with no uplink it
uses channel `7` (also the fallback when the scan reports none). The pinned
profile matters: left at its defaults, NetworkManager announces WPA2/WPA3
transition mode (SAE) and a TKIP group cipher, and clients reject that mix, so
no station completes the 4-way handshake. The brcmfmac firmware also mishandles
802.11w when it is negotiated and can reject the group-key install, after which
clients associate but receive no unicast traffic. A failed activation recycles
the radio (Wi-Fi off/on) and retries once, because brcmfmac can stay wedged in
station mode otherwise.

The web page's **Network** dialog reports the role of `wlan0` and `uap0`
(station or access point), the SSID each joined or serves, the channel and
frequency of every Wi-Fi interface, and the station's signal quality; the AP
name comes from `SSID` in `/etc/xbot/network.conf`. It also lists the clients
associated with the access point with their signal, and the saved station
profiles with actions to switch or delete them. The access-point profile itself
is rebuilt by the manager and is not shown in that list.

Every transition is logged:

```sh
journalctl -u xbot-wifi -u xbot-wifi-watchdog -b
```

`xbot-wifi.service` is a oneshot unit: it configures the network once at boot
and leaves the result in place. `xbot-wifi-watchdog.service` then samples the
uplink every 10 s and serves the hotspot after 60 s without one, but only when
no access point is already active. Restart `xbot-wifi` after changing the
configuration or after moving the robot to another router.

When a link drops or the page stalls, start the network sampler for a bounded
window:

```sh
sudo systemctl enable --now xbot-net-debug
# reproduce the problem, then read the persistent log:
sudo tail -f /var/log/xbot/net-debug.log
sudo systemctl disable --now xbot-net-debug
```

It records a sample every 2 s to `/var/log/xbot/net-debug.log` (rotated at 2 MiB,
three old files) with the boot id, uptime, mission PID, `wlan0`/`uap0` link
state, station power save, gateway ping, AP client count and neighbours,
interface byte/error counters, board temperature/voltage/throttle bits and
`vcgencmd get_rsts`, plus new kernel Wi-Fi/power messages. The file survives a
reboot, so the last sample before a reset shows whether the link dropped while
the board stayed up or the Pi restarted.

## Service operations

```sh
systemctl status xbot-mission xbot-wifi xbot-wifi-watchdog
journalctl -u xbot-mission -f
curl -s --cacert /var/lib/xbot/tls/ca.pem https://127.0.0.1/healthz
```

`xbot-mission.service` runs as root because `nmcli` needs to manage
NetworkManager profiles, but it keeps `ProtectSystem=strict`,
`NoNewPrivileges=yes`, `PrivateTmp=yes`, writable state under `/var/lib/xbot`
and a writable path for NetworkManager profiles. The serial device and
`/etc/xbot/mission.toml` are read-only inputs.

The unit restarts on crash. Uptime, link counters, CRC errors, reconnects and
the last error are visible in the web UI. `/healthz` is a small probe: it
returns 200 with `ok`, `linkOpen` and `telemetryAgeMs`, where `ok` requires both
an open mission link and fresh telemetry.

## Mapping

Mapping is a separate pass from navigation; a map never changes under a plan.
For the calibrated robot path, record a slow drive with
`[recording] enabled = true`, then turn the file into the map the navigator
loads:

```sh
sudo xbot-map /var/lib/xbot/runs/run-<created_ms>.jsonl \
    /var/lib/xbot/maps/room.map \
    --origin -12 -12 --cells 960 960 --resolution 0.025 --start 0 0 0
```

The tool replays the recorded wheel positions and gyro rate with per-scan yaw
deskew, integrates each revolution and prints the grid, the cell counts, the
repeated 2 cm voxel total when 3D evidence exists, and the end pose. The CLI
defaults are an 800 × 800 grid at 2.5 cm with origin `(-10, -10)`; pass the
mission grid explicitly for a map the robot will load. It refuses a run recorded before `[geometry]` carried the bench
measurements, because a map drawn at an invented scale is worse than no map.
Pass `--matched` to correct that wheel+gyro odometry with scan matching against
the last keyframe; a weak or out-of-gate match falls back to the odometry pose.
On an uncalibrated test rig, pass `--handheld` to match consecutive revolutions
while carrying the LiDAR by hand, or `--stationary` to integrate every
revolution at the start pose for a single fixed-point scan; both ignore
recorded odometry and cannot be combined with `--matched`. Beams that leave
the grid are counted: widen `--origin`/`--cells` and map again. `--start`
places the first pose (metres and yaw in degrees). Point
`mission.toml [navigation] map` at the saved file and restart the service.

For a live session without a recording, enable `mission.toml [mapping]` with a
writable absolute `directory` (default `/var/lib/xbot/maps`) and open the
**360° LiDAR & Live map** card. The default `mode = "wheel"` uses calibrated
wheel+gyro odometry from the session start as the matching prior with per-scan
yaw deskew, and fails to start if the build has no `[geometry]` calibration; on
an uncalibrated bench rig set `mode = "handheld"` or `mode = "stationary"`.
The default grid is 960 × 960 cells at 2.5 cm (`origin_m = [-12.0, -12.0]`,
24 m × 24 m, about 1.8 MB of cells plus sparse height/surface/voxel evidence)
and must contain the start pose; the Live map card also switches mapping mode
and the 12 m or 24 m grid while idle (12 m is 480 × 480), remembered in
`/var/lib/xbot/ui-settings.json`. The live preview runs while idle and after a
session is stopped, so moving returns stay visible without recording. **Start
building map** opens a fresh `mapping-<ms>.jsonl` there, clears the preview and
records scans, raw odometry and health independently of `[recording]`; the
service integrates the newest LiDAR revolution into the fixed grid and
refreshes the preview when the revision changes. The live preview uses the same production
occupancy thresholds as the saved map, so a static wall sharpens over three
consistent hits instead of smearing on one noisy return; a cell already
classified occupied takes only a quarter of a free update, and `handheld`
holds a stable keyframe and a sub-cell pose gate so a stationary rig does not
drift. Moving returns are painted orange with an arrow for their direction;
static walls stay white. The view auto-fits the known cells and has Fit,
zoom −/+ and drag/wheel pan. **3D** switches the same canvas to an interactive
perspective map: occupied cells on the floor plus repeated 2 cm voxels (three
or more hits above an occupied cell) coloured blue (low) to red (high), with
the pose and motion arrows in the scene; drag orbits, shift-drag or middle/
right drag pans, wheel and −/+ zoom, and Fit or double-click resets. The live
payload carries up to 4,000 most-observed voxels and still reports the total;
a saved map view carries up to 20,000. While a session is active, manual stick commands
are capped and ramped by `robot.toml [mapping]` (`max_throttle`, `max_steer`,
`max_rate_per_s`, `max_accel_per_s2`, `max_jerk_per_s3`); zero, reductions,
STOP and arm loss stay immediate, and the profile must be bench-validated with
the wheels lifted before a floor run. **Stop & save map** closes and flushes
the session file, replays it with the configured mode into `map-<ms>.map`
beside it using the production occupancy thresholds, validates the encoded map
and shows the saved path, scan and cell counts or the replay error. Nothing on
the card feeds `[navigation]` or control. The Navigation card lists saved maps
and loads one at runtime (`GET /api/nav/maps`, `POST /api/nav/map`) without a
restart; the choice is remembered in `/var/lib/xbot/ui-settings.json`. To set
the startup default, point `mission.toml [navigation] map` at the file.

Check the goals before driving to them. `--goal X Y` plans from the pose the run
ended at through the saved map with the robot's planner and prints the path
length, or fails with the refusal; `--clearance` takes the same margin as
`[navigation] clearance_m`, so a goal the check accepts is one the robot
accepts:

```sh
sudo xbot-map /var/lib/xbot/runs/run-<created_ms>.jsonl \
    /var/lib/xbot/maps/room.map --cells 140 100 --origin -3.5 -2.5 \
    --goal 2.4 -1.0 --clearance 0.15
```

The map is written before the check, so a refusal is a diagnosis; fix the map or
the goal and run the command again.

## Logs

Every accepted telemetry frame, every DETAIL frame, every service event and one
unified journal sample per second are appended to
`/var/lib/xbot/logs/xbot-mission.jsonl` as one JSON object per line. The page
shows the live stream under **Mission log → Live tail**; uncheck **telem** to
hide the 10 Hz telemetry and detail rows.

```sh
tail -f /var/lib/xbot/logs/xbot-mission.jsonl
jq -c 'select(.kind=="event")' /var/lib/xbot/logs/xbot-mission.jsonl | tail -50
jq -c 'select(.kind=="sample") | {t, mode, power_w, energy_wh, forward_mps, pitch_deg, battery_v, gauge_soc_percent}' \
  /var/lib/xbot/logs/xbot-mission.jsonl | tail -20
jq -c 'select(.kind=="detail") | {t, heading_deg, compass, current_r_a, board_temp_c, last_fault}' \
  /var/lib/xbot/logs/xbot-mission.jsonl | tail -20
jq -c 'select(.state=="FAULT")' /var/lib/xbot/logs/xbot-mission.jsonl | tail -20
```

- `t` is the wall clock in epoch milliseconds and `up` the service uptime, so a
  power loss cannot reorder two records. The Zero 2 W has no RTC: with no
  uplink the date is only as good as the saved clock or NTP. Run `timedatectl`
  if the dates look wrong; the page renders `t` in the browser's local zone.
- Telemetry is decimated to `[logging] telemetry_hz` (10 Hz by default). A
  change of state, authority, rejection reason or fault counter is always
  written, even when it lands between decimated frames.
- `kind=="detail"` carries the compass heading, gyro rates, sensor ages,
  wheel positions, mainboard currents, temperature and the Pico's most recent
  fault (`last_fault`). It arrives at 10 Hz over the link and is archived at
  1 Hz; the page shows every frame. A new fault also produces a service event,
  so `jq -c 'select(.kind=="event")'` answers "why FAULT" without the Pico's
  own log ring.
- The forward ToF grid (`TOF_GRID 0x0E`, five 8×8 chunks per frame) is
  reassembled for the dashboard tile but is not archived; the legacy 4×4
  `TOF 0x09` frame is still decoded for an older Pico image. It is live assist data, not a blackbox record; the gate and its
  policy live on the Pico, under the same arbitration as every other setpoint.
- The file rotates at `max_file_mb`; `max_files` archives are kept beside it.
  Defaults are 64 MiB × 32 (about 2 GiB of retained multi-day history); tune
  both against free SD space. The writer never blocks the control loop: when
  its queue is full the record is counted in `logging.dropped` and visible in
  `/api/state`.
- `kind=="sample"` is the unified 1 Hz journal row. It carries the classified
  `mode` (`idle`, `balance`, `navigation`, `damping`, `sleep`, `fault`,
  `e-stop`, `shutdown`, `boot`, `self-test` or `offline`), the sample interval
  `dt_ms`, Pico telemetry (state, authority, armed, pitch, roll, speed, battery,
  faults), DETAIL sensors (heading, gyro, currents, temperatures, mainboard
  status, last fault) and, when a fresh BQ34Z100-G1 reading exists, the gauge
  voltage/current/SoC, `power_w`, `energy_wh` and `charge_mah` integrated over
  `dt_ms`. Discharge is positive and charging is negative. A missing or stale
  gauge reading leaves energy at zero instead of integrating an old current.
  Events carry the current `mode` as well.
- The **Mission log** card plots these samples for a preset or custom period
  with mode bands behind power, speed, pitch/roll and battery voltage, lists
  the events from the period and totals time, energy, charge and average power
  per mode. `GET /api/log/history?from=<ms>&to=<ms>` (session cookie required)
  returns `{archive, samples, eventsTotal, coveredSeconds, gaugeSeconds,
  totalEnergyWh, totalChargeMah, bucketSeconds, startMs, endMs, points, modes,
  segments, events}` with points downsampled to at most 900 buckets; totals are
  computed from the full period before downsampling. `from` and `to` are
  inclusive epoch milliseconds and `from > to` returns `400`.
- `GET /api/log?after=<id>&limit=200&telemetry=0` returns the in-memory tail:
  400 service events plus the newest 400 telemetry/detail rows. The two rings
  are separate, so the 10 Hz stream can never push a state change or a fault out
  of the page. It is the same data the page polls; the archive is the durable
  copy.
- The in-memory tail starts empty after a service restart. Use the JSONL file
  for anything older than the current process.

The unit runs with `StateDirectory=xbot`, so `/var/lib/xbot` is the only writable
path besides the NetworkManager profiles. If the log directory is changed, add
it to `ReadWritePaths` in `xbot-mission.service`. If it cannot be created, the
service writes the error to the journal, disables the archive and keeps running
with the in-memory tail only.

The mission link carries the last recorded fault (`last_fault` in every DETAIL
frame), so a `FAULT` state now has a named cause. The Pico's full log ring, with
timestamps and previous faults, is still console-only.

The Pico image and the host binary are a matched pair for the DETAIL layout:
a 30-byte DETAIL from an older Pico is rejected and the service reports
"reflash the Pico". Flash the Pico first: the old firmware rejects the new
`MISSION_FLAG_DISARM` bit as a CRC error, while the new firmware still accepts
frames from an old service. `TOF_GRID 0x0E` is additive: a host that does not
know it ignores it, and a Pico with no sensor still sends empty chunks, so an
older service only loses the tile. The legacy `TOF 0x09` decoder remains for
an older Pico image.

## Safety contract

- The UI sends a SETPOINT frame every `[mission] control_period_ms`, including
  while disarmed, so the Pico keeps producing telemetry.
- ARM asks the Pico for mission authority. The Pico refuses unless the robot is
  idle, the gains and home are present, the sensors are fresh and no other
  authority is armed. The refusal reason is shown in the page.
- The browser refreshes the control lease while the page is visible. Hiding the
  tab, closing it, losing the network or a service crash expires the lease and
  zeroes the mission setpoints. The first tick after ARM gets the
  arm-acknowledgement window so `/api/arm` response latency cannot consume the
  lease before the page starts ticking; after that the normal window applies and
  an aborted tick leaves room for its retry. The Pico also expires mission
  authority on its own after `[time] mission_authority_window_ms`. Losing
  authority keeps the Pico balancing; it only drops thrust. The page logs the
  measured tick gap.
- STOP clears the web lease, latches web ARM off and sends the explicit
  `MISSION_FLAG_DISARM` bit, so the Pico leaves `BALANCE` for `IDLE`. The bit is
  a burst of five frames repeated once per second until telemetry reports
  `IDLE`, so it stops a balancing robot without cancelling a console or radio
  session on every later frame. It is not the emergency stop; the pack
  disconnect remains the only emergency path.
- A lost UART, stale telemetry or a Pico disarm clears the web request. The
  service never retries an arm automatically.

## Bench test matrix

Run with the wheels lifted and the pack disconnect within reach.

| Case | Expected |
|---|---|
| No uplink, no saved profile | `XBOT_XXXX` AP appears at `192.168.11.1`; page loads |
| Saved uplink reachable | Robot joins the LAN and serves `XBOT_XXXX` on `uap0` on the same channel |
| AP client associates | BSSID stays stable, DHCP lease arrives, page loads through the AP |
| Wrong uplink password | Hotspot appears; journal names the failed profile |
| Saved profile without a stored PSK | Switch reports `… has no saved password`, the Join form is prefilled; joining repairs the profile |
| Uplink switched from the page | `xbot-wifi` restarts once, the AP moves to the new channel, clients reconnect |
| AP activation fails | Radio is power-cycled once and retried; journal shows the retry |
| Uplink lost after boot | Hotspot starts after 60 s without a usable uplink and is not recreated |
| Browser hidden or closed while armed | Mission lease expires; Pico disarms mission authority |
| UART unplugged while armed | Link error, web ARM latched off, zero setpoints sent |
| Pico refuses ARM | Page names the rejection (gains, home, tilt, stale sensor, other authority) |
| Service restart | Page reconnects; robot is not armed automatically |
| Microphone absent with `[audio] enabled = true` | Card shows `error` with the `arecord` reason and retries; balance and mission control unaffected |
| `aplay` exits 0 but no speaker sound | Card and `voicehat` amp enable/disable logs are present; check MAX98357A `VIN` 5 V, speaker across `OUT+`/`OUT-` and `SD_MODE` GPIO16 |
| Radio or speech fails to start | Settings card shows the missing-binary, `mpg123` stderr or WAV error; capture and mission control continue |
| Radio stream stops or network drops | Playback returns to idle with the last decoder error on the card; press Play to retry |
| Battery gauge absent or disabled | Header and Settings gauge card show `error` with the device/address and I2C reason; balance and mission control unaffected |
| Battery gauge **Poll BQ34Z100** unchecked | Badge shows `off`; the background sampler and page stop I2C reads, the header uses the STM32 pack voltage, stored history remains available and the choice persists across restarts |
| Battery gauge present | Header and Settings gauge card show voltage, current, average current, power/direction, SOC, remaining/full capacity, temperature and decoded flags, refreshed every 2 s while the page is visible and polling is enabled; the history period shows separate charged and discharged mAh/Wh totals |
| Settings → Raspberry Pi | Card shows hostname, model, OS, kernel, uptime, load, CPU cores/usage, temperature, memory, swap and root disk, refreshed every 2 s while the page is visible |
| Settings → Raspberry Pi Shutdown | Refused while armed, balancing, navigating, holding a bench demand or fresh telemetry is not IDLE; confirmed and accepted only when disarmed/IDLE, offline or without fresh telemetry |
| Settings → Raspberry Pi devices | Four bus sections list detected devices and configured expected entries; badge is `missing` when a configured gauge, LiDAR adapter/port or mission-link device is absent |
| Settings → Test BQ34Z100 | `stable` when all 20 voltage reads succeed, `unstable` on partial success, `no-link` when the gauge or bus does not answer, `disabled` when `[gauge] enabled = false`; card shows success rate, latency, last voltage and error counts |
| Record clip from Settings | WAV plays back in the card, `frames` rises only while `arecord` is alive, and the clip is pruned by the quota |
| Noise log running | One CSV row per second with the Pi's local time; a loud event adds a clip under `recordings/noise`, pruned separately from the request clips |
| Service restart while logging | Earlier rows stay in the CSV, but the page loses the session name; start a new log |
| Camera disabled | Both Camera cards show `disabled`; no `rpicam-*` process is spawned and the endpoints answer `503` |
| Camera absent or capture fails with `[camera] enabled = true` | Camera card shows `error` with the `rpicam-*` stderr tail; telemetry, LiDAR and mission control are unaffected |
| Camera stream active | Drive card shows live MJPEG, frame count and advisory state; stopping, logging out or the idle timeout with no viewer kills `rpicam-vid`; a reload reattaches to the active stream |
| Mission warn/error event with camera enabled | One `event-*.jpg` plus `.json` sidecar is saved under `recordings/camera`, collapsed by the event cooldown and pruned by the quota |
| Settings → Tuned working point | Gains/limits match `/api/state` `tuning`; runtime `TUNE` shows compiled or active override; active trim is distinguished from the `robot.toml` baseline |
| Drive wheel gauges | Tire marks centre while stopped, move toward the top for forward speed and have full scale at `limits.wheelSpeedLimitRpm` |
| ToF overlay with floor filter off | All 64 zones draw real returns; masked floor zones have a dashed outline and never affect the Pico gate |

## Limitations

- Dual-vif radios (Zero 2 W, Pi 4/5) serve the access point on `uap0` alongside
  the uplink. Single-vif radios (Pi 3B, Pi Zero W) cannot run both roles: with a
  reachable saved network they have no hotspot. Restart the unit with
  `--force-ap` to serve the hotspot there.
- On the Zero 2 W the access point is stable only while the watchdog leaves an
  active AP alone. Rerunning `wifi_hotspot_manager.sh` resets `uap0`, changes its
  BSSID and drops every client; `xbot-wifi-watchdog.service` therefore never
  reruns the manager while an AP is active. Joining or switching the uplink from
  the page restarts `xbot-wifi` once for the new channel, and so does a manual
  `systemctl restart xbot-wifi`.
- `xbot-wifi.service` is a oneshot unit: it selects the uplink or the hotspot
  once at boot. `xbot-wifi-watchdog.service` only fails over from station to
  hotspot, never back: restart `xbot-wifi` after moving the robot to another
  network.
- The page is served over HTTPS with a local CA on port 443. Anyone with the
  password on a client that trusts the CA can drive while the robot is
  mission-armed; keep the AP password, web password and CA key secret and
  disconnect the pack for emergencies.
- The LiDAR adapter gets `/dev/xbot-lidar` from a udev rule installed by
  `install.sh`; the service opens it when `[lidar] enabled = true` and retries
  with backoff. An absent sensor only affects the LiDAR tile.
- The BQ34Z100-G1 gauge is a monitor read for the header and Settings card, the
  configured multi-day history (`[gauge] history_days`, default 30 days,
  persisted at `[gauge] history_file`, default
  `/var/lib/xbot/gauge-history.csv`), its separate charged and discharged
  mAh/Wh totals per selected period (with Pi-off gaps reconciled from remaining
  capacity) and the journal's energy totals; the Settings **Poll BQ34Z100**
  checkbox pauses and resumes I2C polling at runtime and persists in
  `[ui] settings_file` (`[gauge] enabled = false` remains the deployment
  switch); the
  control loop and the CRSF telemetry still use the Pico/mainboard battery
  path. The 5 mΩ shunt is fitted
  and current is calibrated at 1.002 A, but full-range current/SOC validation
  and Pico gauge integration are still pending.
- `[recording] enabled = true` writes one JSONL run per service start under
  `/var/lib/xbot/runs` (about 200 MB per hour with the LiDAR spinning). It is off
  by default: enable it for a mapping run and copy the file off the Pi with
  `scp` before it is deleted. The page shows a `REC` chip while it writes.
- Camera support is built into `xbot-mission` but requires `rpicam-apps` and a
  fitted CSI camera; H.264/WebRTC, explicit bounded video recording and
  on-hardware CPU/thermal verification are still pending. Mission power
  switching and sleep/wake are not part of this deployment.
