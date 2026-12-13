# SWD flashing path

The Pico 2 W is flashed over SWD from the Raspberry Pi as the primary path; USB
BOOTSEL is the fallback. The same link also writes the STM32F103 mainboard when no
ST-Link is at hand. This directory holds the OpenOCD writers: they write the image
without a USB data path and without the Pico BOOTSEL button.

The mission Raspberry Pi carries the SWD link, so the assembled robot flashes both
targets from the Pi. On the bench a separate Raspberry Pi and Pico are wired
together the same way, and the path also covers a Pico whose USB port is
unreachable.

Pins and the resistor belong to [`docs/wiring.md`](../../docs/wiring.md#pico-swd-link-raspberry-pi).
The procedure, power rules and troubleshooting are in
[`docs/flashing.md`](../../docs/flashing.md#5-flash-the-pico-2-w-over-swd-primary).

## What the install script does

`install.sh` prepares the Raspberry Pi host:

- installs `openocd` and checks that it carries the `linuxspidev` adapter and the
  `rp2350` target script;
- enables SPI0 through `raspi-config` when `/dev/spidev0.0` is missing (a reboot is
  then required);
- links `/dev/spidev0.0` to `/dev/spidev_swd0` with a `tmpfiles.d` rule, which is
  the alias `probe-rs` accepts in a probe list;
- with `--with-probe-rs`, installs the `probe-rs` CLI used for chip
  identification, register and memory reads.

The scripts need no network after this step. Flashing itself runs as the normal
user: the Pi user is in the `spi` group and `/dev/spidev0.0` is `root:spi`.

## Flashing

```sh
sudo ./install.sh --with-probe-rs      # once per host
sudo reboot                            # only if SPI was just enabled

./flash-pico.sh ../../releases/pico2w/v0.03/xbot-fw-v0.03.elf
```

The script writes the image, verifies flash against the file, and resets into it.
`--no-reset` leaves the core halted, `--speed KHZ` sets the SWD clock, and
`--device PATH` selects another spidev node.

A measured run on a Pi Zero 2 W at 1000 kHz wrote and verified the `v0.03` image:

```text
SWD DPIDR 0x4c013477 DPv3
RP2350 rev 2, QSPI Flash win w25q32fv/jv id = 0x1640ef size = 4096 KiB in 1024 sectors
wrote 174592 bytes ... in 6.7s (25.5 KiB/s)
verified 174592 bytes in 0.4s (433.6 KiB/s)
```

## STM32F103 fallback

With no ST-Link, `flash-stm32.sh` writes the mainboard BIN over the same link. The
target script and image format differ: STM32 PA13 is SWDIO, PA14 is SWCLK, and the
image is a raw BIN written and verified at `0x08000000`.

```sh
./flash-stm32.sh ../../releases/stm32f103/v0.03/hover-v0.03.bin
```

Hold the mainboard power button through the whole write: the application is erased,
so its power latch cannot keep the board alive. The script forces the reset through
`SYSRESETREQ` because the link carries no NRST wire. `--no-reset`, `--speed KHZ`
and `--device PATH` behave as for the Pico.

## Inspection without flashing

`probe-rs` reads the chip over the same link and is the quickest way to tell a
wiring fault from a firmware fault:

```sh
probe-rs list
probe-rs info --probe 0:0:/dev/spidev0.0 --protocol swd --chip RP235x --speed 1000 -v
```

`probe-rs download` and `probe-rs attach` are **not** part of this path. The
RP2350 reset sequence in `probe-rs` drops the debug power request and the bit-bang
driver retries the resulting `WAIT` only once, so a write fails deterministically.
OpenOCD uses a different reset flow and is the supported writer here.

When the DP does not answer, separate a dead data line from a dead clock with a
raw spidev transfer. The 1 kOhm resistor ties MOSI to SWDIO and MISO reads the
same node, so a working SWDIO echoes the MOSI pattern even while SWCLK is open
and the DP stays silent:

```sh
python3 - <<'EOF'
import spidev
spi = spidev.SpiDev(); spi.open(0, 0); spi.mode = 3; spi.max_speed_hz = 100000
for tx in (0xAA, 0x55, 0x00, 0xFF):
    print(f"{tx:02X} -> " + " ".join(f"{b:02X}" for b in spi.xfer2([tx] * 4)))
EOF
```

A clean echo proves the SWDIO conductor and pad; `cannot read IDR` then points at
SWCLK, ground or a latched debug port, not at the data line.

## Known quirks

After a session that halts the core, the SWD link can stop answering
(`Error connecting DP: cannot read IDR`). Power-cycle the Pico and retry; the
flash contents are unaffected. If a power cycle does not bring the DP back,
check the SWCLK conductor and the pad order before assuming the port is dead:
the SWDIO echo above still passes with SWCLK open.

`target was in unknown state when halt was requested` is expected on this flow:
the reset hands the core to the bootrom before the write begins, and OpenOCD halts
it immediately after.
