# Pico 2 W firmware

Target: `thumbv8m.main-none-eabihf`. Framework: Embassy with `embassy-time`.
Shared dependencies: `defmt`, `heapless`, `micromath`, COBS and CRC-16.

## Split

- `core/`: `no_std`, `forbid(unsafe_code)`, I/O-free, host-tested. Owns units,
  filters, PID/cascade control, protocol codecs, the state machine and the
  config schema. It is a member of the host workspace.
- `fw/`: Embassy hardware tasks (IMU, mainboard link, balance, USB console,
  radio, mission link, watchdog). It will be a separate target workspace and is
  created at build step 4, after `core/` passes all quality gates.

No hardware task exists yet. This is deliberate: a layer is created only when
it can be implemented completely with tests.
