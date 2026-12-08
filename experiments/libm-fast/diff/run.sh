#!/usr/bin/env bash
# Differential run of the integer libm in ArduPilot's EKF3 and attitude
# control (README.md of experiments/libm-fast, "Acceptance checks"). The
# benches of harness/benches/ardupilot (ekf3, control) are driven frame by
# frame by a simulated 110 s flight and are deterministic. Each is linked
# three times from the same objects:
#   newlib   newlib's libm
#   fast     the four objects of ../src ahead of -lm, as the vehicle links them
#   count    the wrappers of libm_wrap.c: every call runs both versions on the
#            same argument, counts differing results, returns the replacement's
# and run in QEMU for the whole flight. `fast` and `count` must print the same
# trace; compare.py then reports how far `fast` is from `newlib`.
# Run inside the pinned toolchain shell, from the repository root:
#   nix develop -c experiments/libm-fast/diff/run.sh            about ten minutes
#   nix develop -c experiments/libm-fast/diff/run.sh summary    only compare existing logs
# Writes only below experiments/libm-fast/build/diff; result in results.md there.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
build=$here/../build/diff
logs=$build/logs
benches=(ekf3 control)
variants=(newlib fast count)

summarise() {
  local bench
  for bench in "${benches[@]}"; do
    # The wrappers must not change what the replacement returns: the same
    # outputs (the instruction counts of the STAT lines do differ).
    cmp <(grep -E '^(TRACE|REJECT|INNOV|END|OUT) ' "$logs/$bench-count.log") \
      <(grep -E '^(TRACE|REJECT|INNOV|END|OUT) ' "$logs/$bench-fast.log") || {
      echo "error: $bench: the run with the counting wrappers differs from the plain one" >&2
      exit 1
    }
  done
  python3 "$here/compare.py" "$logs" >"$build/results.md"
  cat "$build/results.md"
  echo "results: $build/results.md"
}
if [[ ${1:-} == summary ]]; then
  summarise
  exit 0
fi

# shellcheck source-path=SCRIPTDIR source=../../../harness/benches/ardupilot/common/build-lib.sh
source "$here/../../../harness/benches/ardupilot/common/build-lib.sh"
: "${RVFPLIB_SRC:?run inside nix develop}"
mkdir -p "$logs" "$build/rt" "$build/rvfplib" "$build/libm/newlib" "$build/libm/renamed"
routines=(sinf cosf tanf asinf acosf atanf atan2f fmodf)

echo "== runtime, RVfplib, the three libm variants"
for source in "$harness_dir/rt/platform_rv32.c" "$harness_dir/bench.c"; do
  riscv32-none-elf-gcc "${rv32_target[@]}" -std=gnu11 -Wall -Wextra -Werror \
    -ffunction-sections -fdata-sections -I "$harness_dir/include" \
    -c "$source" -o "$build/rt/harness_$(basename "$source" .c).o"
done
for source in "$RVFPLIB_SRC"/src/asm/ieee754/*.S; do
  riscv32-none-elf-gcc "${rv32_target[@]}" -DPERFORMANCE=1 -c "$source" \
    -o "$build/rvfplib/softfloat_$(basename "$source" .S).o"
done
# The replacements as the vehicle compiles them (ap_hal_baochip/build.sh), and
# copies whose functions are called lf_<name>.
fast_objects=()
renamed_objects=()
to_lf=()
to_orig=()
for name in "${routines[@]}"; do
  to_lf+=(--redefine-sym "$name=lf_$name")
  to_orig+=(--redefine-sym "$name=orig_$name")
done
for routine in trig asin atan fmod; do
  riscv32-none-elf-gcc "${rv32_target[@]}" -ffunction-sections -fdata-sections -fno-builtin \
    -Wall -Wextra -Werror "-I$here/../src" -c "$here/../src/lf_$routine.c" \
    -o "$build/libm/softfloat_libm_$routine.o"
  fast_objects+=("$build/libm/softfloat_libm_$routine.o")
  riscv32-none-elf-objcopy "${to_lf[@]}" "$build/libm/softfloat_libm_$routine.o" \
    "$build/libm/renamed/lf_$routine.o"
  renamed_objects+=("$build/libm/renamed/lf_$routine.o")
done
# newlib's eight functions under the names orig_<name>, taken out of libm.a.
# ef_atan2 is among them because __ieee754_atan2f calls atanf, which must stay
# newlib's there.
libm=$(riscv32-none-elf-gcc "${rv32_target[@]}" -print-file-name=libm.a)
for member in sf_sin sf_cos sf_tan wf_asin wf_acos sf_atan wf_atan2 ef_atan2 wf_fmod; do
  (cd "$build/libm/newlib" && riscv32-none-elf-ar x "$libm" "libm_a-$member.o")
  riscv32-none-elf-objcopy "${to_orig[@]}" "$build/libm/newlib/libm_a-$member.o" \
    "$build/libm/renamed/orig_$member.o"
  renamed_objects+=("$build/libm/renamed/orig_$member.o")
done
riscv32-none-elf-gcc "${rv32_target[@]}" -std=gnu11 -Wall -Wextra -Werror -ffunction-sections \
  -fdata-sections -fno-builtin -c "$here/libm_wrap.c" -o "$build/libm/renamed/libm_wrap.o"
renamed_objects+=("$build/libm/renamed/libm_wrap.o")

# Objects of the variant's libm, given to the linker ahead of -lm.
variant_objects() { # <variant>
  case $1 in
    newlib) ;;
    fast) printf '%s\n' "${fast_objects[@]}" ;;
    count) printf '%s\n' "${renamed_objects[@]}" ;;
  esac
}

pids=()
# A failure on the way must not leave emulators running.
trap 'for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done' EXIT
for bench in "${benches[@]}"; do
  echo "== $bench: compile"
  configure "$bench"
  objects=$build/$bench/obj
  flags=("${rv32_target[@]}" "${ardupilot_flags[@]}" "-DAPM_BUILD_DIRECTORY=$build_type"
    -DHAL_WITH_EKF_DOUBLE=0 "${bench_flags[@]}")
  compile "$objects" "${files[@]}" -- riscv32-none-elf-g++ "${flags[@]}" \
    -fsingle-precision-constant
  # The harness's stubs and scenario, with this directory's main instead of its own.
  compile "$objects" "$bench_root/common"/*.cpp "$bench_root/$bench/stubs.cpp" \
    "$here/${bench}_main.cpp" -- riscv32-none-elf-g++ "${flags[@]}" -Wall -Wextra
  for variant in "${variants[@]}"; do
    dir=$build/$bench/$variant
    mkdir -p "$dir"
    libm_objects=()
    while IFS= read -r object; do
      libm_objects+=("$object")
    done < <(variant_objects "$variant")
    riscv32-none-elf-g++ "${rv32_target[@]}" -nostartfiles -T "$harness_dir/rt/link.ld" \
      -Wl,--gc-sections -Wl,--no-warn-rwx-segments "-Wl,-Map=$dir/bench.map" \
      "$harness_dir/rt/crt0.S" "$objects"/*.o "$build"/rt/harness_*.o \
      "${libm_objects[@]}" "$build"/rvfplib/*.o -lm -o "$dir/bench.elf"
    # Which libm the image really got.
    newlib_members=$(grep -cE 'libm\.a\(libm_a-(sf_sin|sf_cos|wf_atan2|wf_fmod)\.o\)' \
      "$dir/bench.map" || true)
    case $variant in
      newlib) [[ $newlib_members -gt 0 ]] ;;
      *)
        [[ $newlib_members -eq 0 ]] &&
          grep -q 'softfloat_libm_trig\.o\|lf_trig\.o' "$dir/bench.map"
        ;;
    esac || {
      echo "error: $bench $variant is not linked with the libm it should have" >&2
      exit 1
    }
    "$harness_dir/scripts/run-rv32.sh" "$dir/bench.elf" >"$logs/$bench-$variant.log" &
    pids+=($!)
  done
done

echo "== the six runs in QEMU (the whole flight)"
status=0
for pid in "${pids[@]}"; do
  wait "$pid" || status=1
done
if ((status != 0)) || grep -l '^ERROR' "$logs"/*.log; then
  echo "error: a run failed; see $logs" >&2
  exit 1
fi
summarise
