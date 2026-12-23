# Spec-first FOC rewrite (MIT)

Goal: replace `firmware/stm32f103/r-foc/` with an MIT-licensed implementation
written from the behavioural specification in this directory, without copying
the GPLv3 expression in the upstream EFeru tree, `xbot-fork/` or the existing
`r-foc/` translation.

Status: modules 1–3 (command link, feedback frame, input stage) are implemented
in `firmware/stm32f103/foc/core/` and host-tested. Persistence is next.
`r-foc` remains GPL-3.0-only until the swap.

## Why a rewrite is required

The upstream EFeru tree is third-party firmware under GPLv3, and `xbot-fork/`
is that tree plus the XBOT changes, so it stays GPLv3. `r-foc/` is a 1:1
translation of that tree: a translation is a derivative work, and authorship of
the translation does not replace the upstream licence. MIT can only cover code
that does not reproduce the GPL expression.

Facts (pin numbers, frame layouts, numeric constants, register settings) are not
copyrightable and may be reused. The implementation must be independent.

## Roles

- **Spec author** reads the C tree and writes `docs/specs/foc/*.md` plus golden
  vectors. Output describes behaviour; it never transcribes code.
- **Implementer** sees only the spec, `docs/protocol.md`, `docs/wiring.md`,
  `robot.toml` and the golden vectors. It must not open `xbot-fork/`, the fork
  repository, the old `r-foc/` sources or their git history.
- **Reviewer** checks the diff for structural resemblance and re-runs the
  acceptance tests.

Both roles are played by this agent in separate sessions; the spec is the
hand-off boundary and the only channel the implementer reads.

## Rules for a spec

1. Own words, no C snippets, no copied comments, no identifier that is not a
   hardware or protocol fact.
2. Every observable behaviour that a test can pin is written as a table row:
   input, expected output, and the phase at which it happens.
3. Surprising details are pinned explicitly, for example the timeout tick
   ordering and the DMA baseline after a line error.
4. Goldens are produced by the reference build and stored as data with the
   command that regenerated them. Tests compare against data, not against the
   reference binary.
5. A spec that cannot be implemented without opening the C tree is incomplete.

## Layout

```text
docs/specs/foc/
  README.md            this plan
  comms.md             USART2 command reception, framing, timeout
  feedback.md          30-byte feedback frame and transmit cadence
  fixmath-input.md     clamps, rate limiter, low-pass filter, input mapping
  eeprom-flash.md      page layout, virtual addresses, flash state machine (planned)
  clock-buzzer.md      clock plan, SysTick, buzzer engine, melodies (planned)
  control.md           main-loop order, enable gate, limits, housekeeping (planned)
  foc.md               current/torque controller, tables, calibration (planned)
  board.md             pin map, timer/ADC/USART initialisation (planned)
```

Only the first three specifications exist today; the planned files are written
before their module starts.

## Successor tree

The rewrite grows in a new tree beside the GPL one:

```text
firmware/stm32f103/foc/
  Cargo.toml           workspace, license = "MIT"
  LICENSE              MIT
  core/                xbot-foc-core: pure, no_std, no HAL, host-tested
  fw/                  xbot-foc-fw: binary, HAL glue (added with board.md)
```

It is MIT from the first commit because it is written only from these specs and
the public docs. `r-foc/` stays untouched and GPL-3.0-only as the reference
implementation until the swap. The final commit removes `r-foc/`, points the
build and docs at `foc/` and records the provenance.

Keeping both trees during the migration is deliberate: it lets the implementer
work without opening GPL sources, and it keeps a known-good reference for the
bench comparison. It is not a firmware variant; it disappears at the swap, and
The C firmware remains the only flashed image until then.

## Order and acceptance

The pure `core` side of each module lands first, then the HAL glue, so the
implementer never needs the GPL tree to build or test.

| # | Module | Successor files | Acceptance |
|---|---|---|---|
| 1 | `comms.md` | `core/src/link.rs` | host tests for framing, checksum, timeout, restart baseline |
| 2 | `feedback.md` | `core/src/feedback.rs` | golden 30-byte frames, XOR vectors, 10 ms cadence |
| 3 | `fixmath-input.md` | `core/src/fixmath.rs`, `core/src/input.rs`, `core/src/config.rs` | golden arithmetic and mapping vectors |
| 4 | `eeprom-flash.md` | `core/src/eeprom.rs`, `core/src/persist.rs`, `fw/src/flash.rs` | RAM flash model tests, virtual-address map |
| 5 | `clock-buzzer.md` | `core/src/clock.rs`, `core/src/buzzer.rs`, `core/src/melody.rs`, `fw/src/time.rs`, `fw/src/buzzer.rs` | tick-exact state-machine traces |
| 6 | `control.md` | `core/src/control.rs` | golden control-loop traces, housekeeping order |
| 7 | `foc.md` | `core/src/motor.rs`, `core/src/foc/*` | golden model traces from `r-foc/core/tests/foc_golden.txt` |
| 8 | `board.md` | `fw/src/*.rs`, `main.rs` | cross-build, pin-map review, v0.03 size comparison |

Module 6 removes `fw/src/control.rs` at the swap; module 8 assembles the binary
from the finished core crates.

## Verification

Host, from `firmware/stm32f103/foc/`:

```sh
cargo test
cargo build --release --target thumbv7m-none-eabi
cargo clippy --all-targets -- -D warnings
```

Whole-tree gates from the repository root stay as in `AGENTS.md`. On-hardware
validation needs explicit approval, wheels lifted and the pack disconnect within
reach. A parity run compares the two builds on the bench before the C tree is
retired.

## Limits of this process

A formal clean room needs an implementer who has never seen the GPL code. Here
the same agent writes the spec and the implementation in separate sessions, so
the separation is procedural, not legal proof. For commercial use, have counsel
review the provenance record before relying on the MIT grant. Keeping the spec
free of code and the implementation diff free of structural similarity is what
makes the separation reviewable.
