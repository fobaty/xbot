#!/usr/bin/env bash
# Rust linker shim for aarch64 musl builds when no GNU cross toolchain is
# installed. Zig ships its own libc and startup objects.
#
# build.sh disables rustc's self-contained musl objects for this linker, because
# Zig already provides them, and this shim drops GNU ld flags that lld rejects.
set -euo pipefail

arguments=()
for argument in "$@"; do
  case ${argument} in
    -Wl,--fix-cortex-a53-843419 | -Wl,-O1) continue ;;
  esac
  arguments+=("${argument}")
done

exec zig cc -target aarch64-linux-musl "${arguments[@]}"
