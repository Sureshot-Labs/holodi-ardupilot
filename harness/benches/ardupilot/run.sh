#!/usr/bin/env bash
# Build and run the ArduPilot benchmarks (see README.md).
# Run inside the pinned toolchain shell: nix develop -c just ardupilot
#
#   run.sh                  every benchmark, every variant
#   run.sh ekf3             one benchmark: ekf3, control or imu
#   run.sh ekf3 rvfplib     only the variants whose name contains the word
#
# Variants: rv32 -O2 with libgcc soft-float and with RVfplib; for ekf3 also
# RVfplib with a double-precision filter. ArduPilot's EKF and maths sources
# force -O2 themselves, so -Os gives the same counts and is not run. There is
# no host build: ArduPilot requires -fsingle-precision-constant, which clang
# lacks.
set -euo pipefail

# shellcheck source=harness/benches/ardupilot/common/build-lib.sh
source "$(dirname "$0")/common/build-lib.sh"
out_dir=$harness_dir/build/ardupilot
logs=$out_dir/logs
mkdir -p "$logs"

run_variant() { # <bench> <variant> <softfloat> <ekf_double>
  local bench=$1 variant=$2 softfloat=$3 ekf_double=$4
  local dir=$out_dir/$bench/$variant
  local softfloat_sources=()
  if [[ $softfloat == rvfplib ]]; then
    softfloat_sources=("${RVFPLIB_SRC:?run inside nix develop}"/src/asm/ieee754/*.S)
  fi
  compile_bench "$bench" "$dir/obj" "$ekf_double"
  for source in "$harness_dir/rt/platform_rv32.c" "$harness_dir/bench.c"; do
    riscv32-none-elf-gcc "${rv32_target[@]}" -std=gnu11 -Wall -Wextra -Werror \
      -ffunction-sections -fdata-sections -I "$harness_dir/include" \
      -c "$source" -o "$dir/obj/harness_$(basename "$source" .c).o"
  done
  riscv32-none-elf-g++ "${rv32_target[@]}" -nostartfiles -T "$harness_dir/rt/link.ld" \
    -Wl,--gc-sections -Wl,--no-warn-rwx-segments "-Wl,-Map=$dir/bench.map" \
    "$harness_dir/rt/crt0.S" "$dir"/obj/*.o \
    -DPERFORMANCE=1 "${softfloat_sources[@]}" -lm -o "$dir/bench.elf"
  "$harness_dir/scripts/run-rv32.sh" "$dir/bench.elf" >"$logs/$bench-$variant.log"
  echo "== $bench $variant"
  grep -E '^(EKF|STAT|ERROR) ' "$logs/$bench-$variant.log"
}

benches=(ekf3 control imu)
[[ -n ${1:-} ]] && benches=("$1")
for bench in "${benches[@]}"; do
  configure "$bench"
  variants=("libgcc libgcc 0" "rvfplib rvfplib 0")
  [[ $bench == ekf3 ]] && variants+=("rvfplib-ekfdouble rvfplib 1")
  for variant in "${variants[@]}"; do
    read -r name softfloat ekf_double <<<"$variant"
    [[ $name == *"${2:-}"* ]] || continue
    run_variant "$bench" "$name" "$softfloat" "$ekf_double"
  done
done
