#!/usr/bin/env bash
# Archiver shim for aarch64 musl cross builds; Zig's ar handles the target
# object format and index that the linker expects.
set -euo pipefail

exec zig ar "$@"
