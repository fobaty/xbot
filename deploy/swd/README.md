# SWD flashing path (bench)

The Pico 2 W is normally flashed over USB BOOTSEL. This directory holds the
second option: writing the image over SWD from a Raspberry Pi, without touching
the BOOTSEL button and without a USB data path.

The assembled robot does **not** have an RPi-to-Pico SWD link; the harness carries
only the mission UART and ground. This path exists for bench work, where a separate
Raspberry Pi and Pico are wired together on the bench, and for a Pico whose USB
port is unreachable.

Pins and the resistor belong to [`docs/wiring.md`](../../docs/wiring.md#pico-swd-bench-link-raspberry-pi).
The procedure, power rules and troubleshooting are in
[`docs/flashing.md`](../../docs/flashing.md#6-flash-the-pico-2-w-over-swd-bench-alternative).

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

./flash-pico.sh ../../releases/pico2w/v0.02/xbot-fw-v0.02.elf
```

The script writes the image, verifies flash against the file, and resets into it.
`--no-reset` leaves the core halted, `--speed KHZ` sets the SWD clock, and
`--device PATH` selects another spidev node.

A measured run on a Pi Zero 2 W at 1000 kHz wrote and verified the `v0.02` image:

```text
SWD DPIDR 0x4c013477 DPv3
RP2350 rev 2, QSPI Flash win w25q32fv/jv id = 0x1640ef size = 4096 KiB in 1024 sectors
wrote 174592 bytes ... in 6.4s (26.6 KiB/s)
verified 174480 bytes in 0.4s (424.9 KiB/s)
```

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

## Known quirks

After a session that halts the core, the SWD link can stop answering
(`Error connecting DP: cannot read IDR`). Power-cycle the Pico and retry; the
flash contents are unaffected.

`target was in unknown state when halt was requested` is expected on this flow:
the reset hands the core to the bootrom before the write begins, and OpenOCD halts
it immediately after.
