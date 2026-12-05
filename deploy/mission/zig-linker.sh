#!/bin/sh
# Rust linker shim for aarch64 musl builds when no GNU cross toolchain is
# installed. Zig ships its own libc and startup objects.
exec zig cc -target aarch64-linux-musl "$@"
