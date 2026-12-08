#!/usr/bin/env bash
# Build the signed bare-metal image that starts a blob on a Dabao: the
# `baremetal` crate of xous-core with the additions of dabao/xous, dabao/io
# and ap_hal_baochip/host.
#   dabao/build.sh
# Needs third_party/xous-core (scripts/fetch-sources.sh) and a Rust toolchain
# with the riscv32imac-unknown-none-elf target.
#
# Output: dabao/out/image/fcbench.uf2   copy this to the BAOCHIP volume
set -euo pipefail

[[ $# -eq 0 ]] || {
  echo "usage: $0" >&2
  exit 64
}

dabao_dir=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$dabao_dir/.." && pwd)
xous=$root/third_party/xous-core
xous_commit=0b8b7b8d51e24314f04461e7865869506c1cdf63
out_dir=$dabao_dir/out/image
work=$dabao_dir/build/image

prepare_xous() {
  [[ -d $xous/.git ]] || {
    echo "error: no xous-core checkout at $xous; run scripts/fetch-sources.sh" >&2
    exit 66
  }
  [[ $(git -C "$xous" rev-parse HEAD) == "$xous_commit" ]] || {
    echo "error: $xous is not at $xous_commit; run scripts/fetch-sources.sh" >&2
    exit 66
  }
  local patch
  for patch in "$dabao_dir/xous/baremetal.patch" "$dabao_dir/io/baremetal-io.patch"; do
    if ! git -C "$xous" apply --reverse --check "$patch" 2>/dev/null; then
      git -C "$xous" apply "$patch"
    fi
  done
  cp "$dabao_dir/xous/fcbench.rs" "$dabao_dir/io/iobench.rs" "$root/ap_hal_baochip/host/halio.rs" \
    "$xous/baremetal/src/platform/bao1x/"
}

mkdir -p "$out_dir" "$work"
prepare_xous
# Source paths in panic messages: no home directory or checkout path in the
# image. The --cfg repeats xous-core's own setting for this target, which a
# flag list given here would otherwise replace.
remap="--remap-path-prefix=$xous=/xous-core --remap-path-prefix=$HOME/.cargo=/cargo"
remap+=" --remap-path-prefix=$HOME/.rustup=/rustup"
(
  cd "$xous"
  CARGO_TARGET_RISCV32IMAC_UNKNOWN_NONE_ELF_RUSTFLAGS="--cfg curve25519_dalek_backend=\"fiat\" $remap" \
    cargo xtask bao1x-baremetal-dabao >"$work/xtask.log" 2>&1 || {
    tail -30 "$work/xtask.log" >&2
    exit 1
  }
)
cp "$xous/target/riscv32imac-unknown-none-elf/release/baremetal.uf2" "$out_dir/fcbench.uf2"
echo "image: $out_dir/fcbench.uf2"
