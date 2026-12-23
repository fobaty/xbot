# foc — MIT successor tree

Spec-derived replacement for [`../r-foc/`](../r-foc/README.md). `r-foc` is a
translation of the GPLv3 upstream EFeru tree and stays GPL-3.0-only; this tree is
written from the behavioural specifications in
[`docs/specs/foc/`](../../../docs/specs/foc/README.md) and the public protocol
documents, so it is MIT from the first commit. It must never be edited by
copying from the GPL trees.

Status: modules 1–3, the USART2 command-link receiver, the feedback frame builder
and the input stage. The binary and the HAL glue land with the later modules;
the tree has no flashable image yet.

## Layout

| Path | Crate | Role |
|---|---|---|
| `core/` | `xbot-foc-core` | `no_std`, `forbid(unsafe_code)`, host-tested logic |

Implemented: `link` (9-byte command frame, DMA window, timeout, restart
baseline), `feedback` (30-byte frame, checksum, shipped position and current
quirks) and `input`/`fixmath`/`config` (type detection, deadband map, rate
limiter, low-pass filter, average speed).

## Build and test

From this directory:

```sh
cargo fmt --all -- --check
cargo test
cargo clippy --all-targets -- -D warnings
```

The crate is deliberately HAL-free, so the host tests need no target or probe.

## Provenance

The specification is the only input: `docs/specs/foc/comms.md`,
`feedback.md` and `fixmath-input.md` for the implemented modules. Every
behaviour is pinned by a table and covered by a host test. If a test needs a
fact the spec does not state, amend the spec first rather than reading the
reference implementation.

## License

MIT, see [`LICENSE`](LICENSE).
