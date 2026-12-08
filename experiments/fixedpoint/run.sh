#!/usr/bin/env bash
# Fixed-point EKF3 kernels experiment (see README.md): covariance prediction and
# 3-axis magnetometer fusion.
# Run inside the pinned toolchain shell:
#   nix develop -c experiments/fixedpoint/run.sh            build, run everything, summarise
#   nix develop -c experiments/fixedpoint/run.sh summary    only re-summarise existing logs
#
# Writes only below experiments/fixedpoint/build. ArduPilot's sources are read,
# never changed: the kernels are cut out of copies (tools/gen_kernel.py,
# tools/gen_magfusion.py).
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
build=$here/build
logs=$build/logs

summarise() {
  python3 "$here/tools/summarise.py" "$logs" >"$build/results.md"
  python3 "$here/tools/summarise_mag.py" "$logs" >"$build/results-mag.md"
  echo "results: $build/results.md $build/results-mag.md"
}
if [[ ${1:-} == summary ]]; then
  summarise
  exit 0
fi

# shellcheck source-path=SCRIPTDIR source=../../harness/benches/ardupilot/common/build-lib.sh
source "$here/../../harness/benches/ardupilot/common/build-lib.sh"
: "${RVFPLIB_SRC:?run inside nix develop}"
softfloat=("$RVFPLIB_SRC"/src/asm/ieee754/*.S)
mkdir -p "$logs"

ekf3_dir=$ardupilot/libraries/AP_NavEKF3
python3 "$here/tools/gen_kernel.py" "$ekf3_dir/AP_NavEKF3_core.cpp" "$build/gen"
python3 "$here/tools/gen_magfusion.py" "$ekf3_dir/AP_NavEKF3_MagFusion.cpp" \
  "$ekf3_dir/AP_NavEKF3_core.cpp" "$build/gen"

configure ekf3
ap_files=()
for file in "${files[@]}"; do
  case $file in
    */AP_NavEKF3/AP_NavEKF3_core.cpp | */AP_NavEKF3/AP_NavEKF3_MagFusion.cpp) ;;
    *) ap_files+=("$file") ;;
  esac
done
ap_files+=("$build/gen/AP_NavEKF3_core.cpp")
ap_flags=("${rv32_target[@]}" "${ardupilot_flags[@]}" "-DAPM_BUILD_DIRECTORY=$build_type"
  -DHAL_WITH_EKF_DOUBLE=0 "-iquote$ardupilot/libraries/AP_NavEKF3" "-I$here/src")
own_flags=("${rv32_target[@]}" -std=gnu++17 -fno-exceptions -fno-rtti -fno-threadsafe-statics
  -ffunction-sections -fdata-sections -Wall -Wextra -Werror "-I$here/src"
  "-I$harness_dir/include")
# The extracted originals with ArduPilot's own flags, as they are compiled in the EKF.
orig_flags=("${rv32_target[@]}" -std=gnu++11 -fno-exceptions -fno-rtti -ffunction-sections
  -fdata-sections -fsingle-precision-constant -Wall -Wextra -Werror "-I$here/src" "-I$build/gen")

echo "== compiling ArduPilot (EKF3 with the hooked copies)"
compile "$build/obj/ekf3" "${ap_files[@]}" -- riscv32-none-elf-g++ "${ap_flags[@]}" \
  -fsingle-precision-constant
# Magnetometer fusion three ways: unchanged (the covariance variants), counted
# (the float baseline of the magnetometer variants), hooked (its kernels replaced).
compile "$build/obj/mag-plain" "$ekf3_dir/AP_NavEKF3_MagFusion.cpp" -- riscv32-none-elf-g++ \
  "${ap_flags[@]}" -fsingle-precision-constant
compile "$build/obj/mag-counted" "$build/gen/MagFusion_counted.cpp" -- riscv32-none-elf-g++ \
  "${ap_flags[@]}" -fsingle-precision-constant
compile "$build/obj/mag-hooked" "$build/gen/MagFusion_hooked.cpp" -- riscv32-none-elf-g++ \
  "${ap_flags[@]}" -fsingle-precision-constant
compile "$build/obj/bench" "$bench_root/common"/*.cpp "$bench_root/ekf3/stubs.cpp" \
  "$here/src/ekf_main.cpp" -- riscv32-none-elf-g++ "${ap_flags[@]}" -Wall -Wextra
compile "$build/obj/stats" "$here/src/cov_stats.cpp" "$here/src/kernel_restruct.cpp" -- \
  riscv32-none-elf-g++ "${own_flags[@]}"
compile "$build/obj/orig" "$here/src/kernel_orig.cpp" -- riscv32-none-elf-g++ "${orig_flags[@]}"
compile "$build/obj/fixed" "$here/src/kernel_fixed.cpp" -- riscv32-none-elf-g++ "${own_flags[@]}"
compile "$build/obj/fixed-checked" "$here/src/kernel_fixed.cpp" -- riscv32-none-elf-g++ \
  "${own_flags[@]}" -DFX_CHECK
compile "$build/obj/magorig" "$here/src/mag_orig.cpp" -- riscv32-none-elf-g++ "${orig_flags[@]}"
compile "$build/obj/magrest" "$here/src/mag_restruct.cpp" -- riscv32-none-elf-g++ "${own_flags[@]}"
compile "$build/obj/magfixed" "$here/src/mag_fixed.cpp" -- riscv32-none-elf-g++ "${own_flags[@]}"
compile "$build/obj/magfixed-checked" "$here/src/mag_fixed.cpp" -- riscv32-none-elf-g++ \
  "${own_flags[@]}" -DFX_CHECK
mkdir -p "$build/obj/rt"
for source in "$harness_dir/rt/platform_rv32.c" "$harness_dir/bench.c"; do
  riscv32-none-elf-gcc "${rv32_target[@]}" -std=gnu11 -Wall -Wextra -Werror \
    -ffunction-sections -fdata-sections -I "$harness_dir/include" \
    -c "$source" -o "$build/obj/rt/$(basename "$source" .c).o"
done

link() { # <elf> <objects and flags...>
  local elf=$1
  shift
  riscv32-none-elf-g++ "${rv32_target[@]}" -nostartfiles -T "$harness_dir/rt/link.ld" \
    -Wl,--gc-sections -Wl,--no-warn-rwx-segments "-Wl,-Map=${elf%.elf}.map" \
    "$harness_dir/rt/crt0.S" "$build"/obj/rt/*.o "$@" -DPERFORMANCE=1 "${softfloat[@]}" -lm \
    -o "$elf"
}

# EKF3 bench variants: <name> <FXP_MODE> <covariance kernel objects> <FXM_MODE or ->
# <magnetometer fusion copy> <magnetometer fixed-point objects>. The first six are the
# covariance-prediction experiment (magnetometer fusion unchanged).
ekf_variants=(
  "orig 0 fixed - plain magfixed"
  "capture 1 fixed - plain magfixed"
  "restruct 2 fixed - plain magfixed"
  "fixed 3 fixed - plain magfixed"
  "fixedchk 3 fixed-checked - plain magfixed"
  "compare 4 fixed-checked - plain magfixed"
  "magorig 0 fixed 0 counted magfixed"
  "magcapture 0 fixed 1 hooked magfixed"
  "magrestruct 0 fixed 2 hooked magfixed"
  "magfixed 0 fixed 3 hooked magfixed"
  "magfixedb 0 fixed 4 hooked magfixed"
  "magfixedchk 0 fixed 3 hooked magfixed-checked"
  "magcompare 0 fixed 5 hooked magfixed-checked"
  "bothfixed 3 fixed 3 hooked magfixed"
  "bothfixedb 3 fixed 4 hooked magfixed"
)
echo "== linking the EKF3 bench variants"
for variant in "${ekf_variants[@]}"; do
  read -r name mode kernel mag_mode mag_copy mag_kernel <<<"$variant"
  dir=$build/ekf-$name
  mkdir -p "$dir"
  riscv32-none-elf-g++ "${own_flags[@]}" -DFXP_MODE="$mode" \
    -c "$here/src/fxp_hook.cpp" -o "$dir/fxp_hook.o"
  objects=("$dir/fxp_hook.o")
  if [[ $mag_mode != - ]]; then
    riscv32-none-elf-g++ "${own_flags[@]}" -DFXM_MODE="$mag_mode" \
      -c "$here/src/fxm_hook.cpp" -o "$dir/fxm_hook.o"
    objects+=("$dir/fxm_hook.o" "$build"/obj/{magorig,magrest}/*.o "$build/obj/$mag_kernel"/*.o)
  fi
  link "$dir/bench.elf" "${objects[@]}" "$build"/obj/{ekf3,bench,stats,orig}/*.o \
    "$build/obj/mag-$mag_copy"/*.o "$build/obj/$kernel"/*.o
done

echo "== running the EKF3 bench variants in QEMU (a few minutes)"
pids=()
for variant in "${ekf_variants[@]}"; do
  read -r name _ <<<"$variant"
  "$harness_dir/scripts/run-rv32.sh" "$build/ekf-$name/bench.elf" >"$logs/ekf-$name.log" &
  pids+=($!)
done
for pid in "${pids[@]}"; do
  wait "$pid"
done

echo "== stand-alone harnesses on the recorded inputs"
python3 "$here/tools/records.py" "$logs/ekf-capture.log" "$build/records.bin"
python3 "$here/tools/records.py" "$logs/ekf-magcapture.log" "$build/mag-records.bin" MAG 1202
compile "$build/obj/fixed-profile" "$here/src/kernel_fixed.cpp" -- riscv32-none-elf-g++ \
  "${own_flags[@]}" -DFX_PROFILE
compile "$build/obj/magorig-profile" "$here/src/mag_orig.cpp" -- riscv32-none-elf-g++ \
  "${orig_flags[@]}" -DMAG_PROFILE
compile "$build/obj/magfixed-profile" "$here/src/mag_fixed.cpp" -- riscv32-none-elf-g++ \
  "${own_flags[@]}" -DMAG_PROFILE
wraps=(__addsf3 __subsf3 __mulsf3 __divsf3 __gtsf2 __ltsf2 __gesf2 __lesf2)
wrap_flags=()
for routine in "${wraps[@]}"; do
  wrap_flags+=("-Wl,--wrap=$routine")
done
# <prefix> <main source> <records> <covariance kernel objects> <magnetometer objects> <name>:
# count (instruction counts), census (soft-float calls wrapped and counted; checked
# fixed-point kernels), profile (stage costs).
standalone_variants=(
  "standalone standalone_main records.bin fixed magfixed count"
  "standalone standalone_main records.bin fixed-checked magfixed-checked census"
  "standalone standalone_main records.bin fixed-profile magfixed profile"
  "magalone mag_standalone mag-records.bin fixed magfixed count"
  "magalone mag_standalone mag-records.bin fixed magfixed-checked census"
  "magalone mag_standalone mag-records.bin fixed magfixed-profile profile"
)
for variant in "${standalone_variants[@]}"; do
  read -r prefix main records kernel mag_kernel name <<<"$variant"
  dir=$build/$prefix-$name
  mkdir -p "$dir"
  defines=()
  extra=()
  mag_orig=magorig
  case $name in
    census)
      defines=(-DCENSUS)
      extra=("${wrap_flags[@]}")
      ;;
    profile)
      defines=(-DFX_PROFILE -DMAG_PROFILE)
      mag_orig=magorig-profile
      ;;
  esac
  riscv32-none-elf-g++ "${own_flags[@]}" "${defines[@]}" -c "$here/src/$main.cpp" \
    -o "$dir/$main.o"
  riscv32-none-elf-gcc "${rv32_target[@]}" "-DRECORDS_FILE=\"$build/$records\"" \
    -c "$here/src/records.S" -o "$dir/records.o"
  link "$dir/standalone.elf" "$dir"/{"$main",records}.o "$build"/obj/{stats,orig,magrest}/*.o \
    "$build/obj/$mag_orig"/*.o "$build/obj/$kernel"/*.o "$build/obj/$mag_kernel"/*.o \
    "${extra[@]}"
  "$harness_dir/scripts/run-rv32.sh" "$dir/standalone.elf" >"$logs/$prefix-$name.log"
  grep -E '^(CHECK|MCHECK|FXP|FXM|ERROR)' "$logs/$prefix-$name.log"
done

summarise
