# Pico 2 W firmware

Target: `thumbv8m.main-none-eabihf`. Framework: Embassy with `embassy-time`.
Shared dependencies: `defmt`, `heapless`, `micromath`, COBS and CRC-16.

## Split

- `core/`: `no_std`, `forbid(unsafe_code)`, I/O-free, host-tested. Owns units,
  filters, PID/cascade control, protocol codecs, the state machine and the
  config schema. It is a member of the host workspace.
- `fw/`: Embassy hardware tasks, in a separate target workspace. Step 4
  implements IMU, mainboard link, balance tick, USB console and watchdog. Radio
  and mission links are added in steps 5/6 once their pins are connected.

`fw/codec/` is host-tested; `fw/app/` cross-builds for `thumbv8m.main-none-eabihf`.
No powered run or flashing happens without explicit approval.
