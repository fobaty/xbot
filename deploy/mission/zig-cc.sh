#!/usr/bin/env bash
# C compiler shim for aarch64 musl cross builds. Crates with C or assembly
# sources (ring) ask the cc crate for a cross compiler; Zig provides clang and
# the musl headers, so no separate GNU toolchain is needed. The cc crate passes
# the full Rust triple (`aarch64-unknown-linux-musl`), which Zig does not
# parse; map it to Zig's own triple.
set -euo pipefail

arguments=()
skip_target=0
for argument in "$@"; do
  if [[ ${skip_target} -eq 1 ]]; then
    skip_target=0
    continue
  fi
  case ${argument} in
    --target=* | -target=*) continue ;;
    --target | -target)
      skip_target=1
      continue
      ;;
  esac
  arguments+=("${argument}")
done

exec zig cc -target aarch64-linux-musl "${arguments[@]}"
