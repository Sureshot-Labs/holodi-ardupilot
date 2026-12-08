#!/usr/bin/env bash
# Build one benchmark directory for one target and optimisation level.
set -euo pipefail

usage() {
  echo "usage: $0 <bench-dir> <rv32|host> <O2|Os> [libgcc|rvfplib]" >&2
  echo "the 4th argument selects the rv32 soft-float library (default libgcc)" >&2
  echo "prints the path of the built executable" >&2
  exit 64
}

[[ $# -eq 3 || $# -eq 4 ]] || usage
bench_dir=${1%/}
target=$2
opt=$3
softfloat=${4:-libgcc}

harness_dir=$(cd "$(dirname "$0")/.." && pwd)
[[ -d $bench_dir ]] || {
  echo "error: benchmark directory '$bench_dir' does not exist" >&2
  exit 66
}
case $opt in
  O2 | Os) ;;
  *) usage ;;
esac

name=$(basename "$bench_dir")

# Objects given before libgcc on the link line take precedence over it.
softfloat_sources=()
case $softfloat in
  libgcc) ;;
  rvfplib)
    softfloat_sources=("${RVFPLIB_SRC:?run inside nix develop}"/src/asm/ieee754/*.S)
    ;;
  *) usage ;;
esac
variant=$target-$opt
[[ $target == host ]] || variant+=-$softfloat

out_dir=$harness_dir/build/$name/$variant
mkdir -p "$out_dir"

common_flags=(
  "-$opt" -g -std=gnu11 -Wall -Wextra -Werror
  -I "$harness_dir/include" -I "$bench_dir"
)
# Optional extra compiler flags (include paths, defines) for this benchmark.
read -r -a extra_flags <<<"${BENCH_CFLAGS:-}"

shopt -s nullglob
c_sources=("$bench_dir"/*.c "$harness_dir/bench.c")

case $target in
  rv32)
    out=$out_dir/bench.elf
    riscv32-none-elf-gcc \
      -march=rv32imac_zicsr -mabi=ilp32 \
      "${common_flags[@]}" "${extra_flags[@]}" \
      -ffunction-sections -fdata-sections \
      -nostartfiles -T "$harness_dir/rt/link.ld" \
      -Wl,--gc-sections -Wl,--no-warn-rwx-segments -Wl,-Map="$out_dir/bench.map" \
      "$harness_dir/rt/crt0.S" "$harness_dir/rt/platform_rv32.c" \
      "${c_sources[@]}" "$bench_dir"/*.S \
      -DPERFORMANCE=1 "${softfloat_sources[@]}" -lm \
      -o "$out"
    ;;
  host)
    out=$out_dir/bench
    # -ffp-contract=off: no fused multiply-add, so results are comparable
    # bit for bit with the rv32 soft-float build.
    clang "${common_flags[@]}" "${extra_flags[@]}" -ffp-contract=off \
      "$harness_dir/host/platform_host.c" "${c_sources[@]}" -lm -o "$out"
    ;;
  *) usage ;;
esac

echo "$out"
