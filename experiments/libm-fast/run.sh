#!/usr/bin/env bash
# Integer sinf, cosf, tanf, asinf, acosf, atanf, atan2f and fmodf for the
# Baochip (see README.md): rebuilds everything and reruns the checks.
# Run inside the pinned toolchain shell, from the repository root:
#   nix develop -c experiments/libm-fast/run.sh              about a minute
#   nix develop -c experiments/libm-fast/run.sh exhaustive   plus all 2^32 inputs of
#                                                            each one-argument routine
#                                                            and 2.2e9 atan2f pairs
#
#   1. src/lf_gen.h is what tools/gen_tables.py generates
#   2. rv32 objects: no call to a soft-float or libgcc routine; linked ahead
#      of -lm they keep newlib's versions out of the image
#   3. host: the reference arithmetic of tools/hp.py against the host's double
#      libm, an independent implementation and identities (tools/check_hp.py);
#      the reciprocal, the quotient and the packing helper within their
#      bounds; every routine against the host's double libm (a sample of the
#      inputs, or all of them with `exhaustive`), undecided roundings settled
#      exactly
#   4. QEMU rv32: each routine on edge values and 500,000 to 700,000 random
#      inputs, bit for bit against the host build of the same source, and
#      against newlib's with the instructions of every call
#   5. mutants: deliberately broken copies must fail the host tests (exit 1)
#
# Writes only below experiments/libm-fast/build. Result lines are also
# printed; build/logs-<mode> keeps them, build/results-<mode>.md summarises
# them (mode: quick or exhaustive).
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
build=$here/build
harness_dir=$(cd "$here/../../harness" && pwd)
: "${RVFPLIB_SRC:?run inside nix develop}"
mode=${1:-quick}
[[ $mode == quick || $mode == exhaustive ]] || {
  echo "usage: $0 [quick|exhaustive]" >&2
  exit 64
}
logs=$build/logs-$mode
qemu_cases=${QEMU_CASES:-100000}

rv32_target=(-march=rv32imac_zicsr -mabi=ilp32 -O2 -g)
c_flags=(-std=gnu11 -Wall -Wextra -Werror)
rv32_c_flags=("${rv32_target[@]}" "${c_flags[@]}" -ffunction-sections -fdata-sections)
host_c_flags=(-O2 "${c_flags[@]}" "-I$here/test")
unary=(sinf cosf tanf asinf acosf atanf)
routines=("${unary[@]}" atan2f fmodf)
sources=(lf_trig lf_asin lf_atan lf_fmod)
# The host's libm has these functions too: the host build of the routines
# under test gets other names.
host_names=()
for name in "${routines[@]}"; do
  host_names+=("-D$name=lf_$name")
done

mkdir -p "$logs" "$build/gen" "$build/host" "$build/rv32/rvfplib" "$build/rv32/newlib"

echo "== tables"
python3 "$here/tools/gen_tables.py" "$build/gen"
cmp "$build/gen/lf_gen.h" "$here/src/lf_gen.h" || {
  echo "error: src/lf_gen.h is not what tools/gen_tables.py generates" >&2
  exit 1
}

echo "== rv32 objects"
# -fno-builtin: the compiler must not treat the functions as its own built-ins.
# The names are the ones a vehicle build should use: ap_hal_baochip/build.sh
# runs objects that match *softfloat_*.o from RAM.
objects=()
for source in "${sources[@]}"; do
  riscv32-none-elf-gcc "${rv32_c_flags[@]}" -fno-builtin "-I$here/src" \
    -c "$here/src/$source.c" -o "$build/rv32/softfloat_libm_${source#lf_}.o"
  objects+=("$build/rv32/softfloat_libm_${source#lf_}.o")
done
undefined=$(riscv32-none-elf-nm -u "${objects[@]}" | awk 'NF == 2 { print $2 }' | sort -u |
  tr '\n' ' ')
[[ $undefined == "__errno " ]] || {
  echo "error: the objects call out to: $undefined(only __errno is expected)" >&2
  exit 1
}
riscv32-none-elf-size "${objects[@]}" | tee "$logs/size.log"

host_build() { # <output-dir> <routine sources dir>: the routines and every host test
  local output=$1 routine_sources=$2 source test_source index
  local host_objects=()
  mkdir -p "$output"
  for source in "${sources[@]}"; do
    cc "${host_c_flags[@]}" "-I$routine_sources" "${host_names[@]}" \
      -c "$routine_sources/$source.c" -o "$output/$source.o"
    host_objects+=("$output/$source.o")
  done
  for test_source in host_helpers host_unary host_binary; do
    cc "${host_c_flags[@]}" "-I$routine_sources" "$here/test/$test_source.c" \
      "${host_objects[@]}" -lm -lpthread -o "$output/$test_source"
  done
  for index in "${!routines[@]}"; do
    cc "${host_c_flags[@]}" "-DQEMU_FUNCTION=$index" "-DQEMU_CASES=$qemu_cases" \
      "$here/test/qemu_main.c" "${host_objects[@]}" -o "$output/host_sweep.$index"
  done
}

# Largest error accepted, in ulp: a little above the largest error over all
# inputs (README.md), so that a routine that got worse fails.
max_ulp() { # <routine>
  case $1 in
    tanf) echo 0.509 ;;
    sinf | cosf | atan2f) echo 0.503 ;;
    *) echo 0.502 ;;
  esac
}

echo "== host: reference arithmetic (tools/hp.py, tools/resolve.py)"
# 25,000 inputs per function, 100,000 with `exhaustive`.
if [[ $mode == exhaustive ]]; then reference_inputs=100000; else reference_inputs=25000; fi
(cd "$here/tools" && python3 check_hp.py "$reference_inputs") | tee "$logs/reference.log"

echo "== host: helpers"
host_build "$build/host" "$here/src"
"$build/host/host_helpers" | tee "$logs/host-helpers.log"

echo "== host: every routine against the host's double libm ($mode)"
if [[ $mode == exhaustive ]]; then
  unary_range=()
  range_stride=1
  atan2_pairs=2200000000
  fmod_pairs=1000000000
else
  # Every 61st bit pattern of each sign.
  unary_range=(0 35000000 61)
  range_stride=16
  atan2_pairs=50000000
  fmod_pairs=50000000
fi
uncertain=$build/uncertain-$mode
mkdir -p "$uncertain/all" "$uncertain/range"
: >"$logs/host.log"
for name in "${unary[@]}"; do
  "$build/host/host_unary" "$name" "$(max_ulp "$name")" "$uncertain/all/$name.txt" \
    "${unary_range[@]}" | tee -a "$logs/host.log"
done
"$build/host/host_binary" atan2f "$(max_ulp atan2f)" "$uncertain/all/atan2f.txt" \
  "$atan2_pairs" | tee -a "$logs/host.log"
"$build/host/host_binary" fmodf 0 "$uncertain/all/fmodf.txt" "$fmod_pairs" |
  tee -a "$logs/host.log"
python3 "$here/tools/resolve.py" "$uncertain"/all/*.txt | tee "$logs/resolved.log"

echo "== host: the working range again, for the share of results that are not the nearest"
# 2^-12 <= |x| < pi, or < 1 for asinf and acosf: where the routines compute
# (below 2^-12 the result is x, 1 or pi/2) and where a flight controller calls them.
: >"$logs/host-range.log"
for name in "${unary[@]}"; do
  case $name in
    asinf | acosf) last=0x3f800000 ;;
    *) last=0x40490fdb ;;
  esac
  "$build/host/host_unary" "$name" "$(max_ulp "$name")" "$uncertain/range/$name.txt" \
    0x39800000 $(((last - 0x39800000) / range_stride)) "$range_stride" |
    tee -a "$logs/host-range.log"
done
python3 "$here/tools/resolve.py" "$uncertain"/range/*.txt | tee "$logs/resolved-range.log"

echo "== QEMU rv32: against the host build and against newlib"
# RVfplib as the vehicle build compiles it (ap_hal_baochip/build.sh).
for source in "$RVFPLIB_SRC"/src/asm/ieee754/*.S; do
  riscv32-none-elf-gcc "${rv32_target[@]}" -DPERFORMANCE=1 -c "$source" \
    -o "$build/rv32/rvfplib/softfloat_$(basename "$source" .S).o"
done
# newlib's routines under other names, taken out of libm.a. ef_atan2 is among
# them because __ieee754_atan2f calls atanf, which must stay newlib's there.
libm=$(riscv32-none-elf-gcc "${rv32_target[@]}" -print-file-name=libm.a)
redefine=()
for name in "${routines[@]}"; do
  redefine+=(--redefine-sym "$name=orig_$name")
done
originals=()
for member in sf_sin sf_cos sf_tan wf_asin wf_acos sf_atan wf_atan2 ef_atan2 wf_fmod; do
  (cd "$build/rv32/newlib" && riscv32-none-elf-ar x "$libm" "libm_a-$member.o")
  riscv32-none-elf-objcopy "${redefine[@]}" "$build/rv32/newlib/libm_a-$member.o" \
    "$build/rv32/orig_$member.o"
  originals+=("$build/rv32/orig_$member.o")
done
riscv32-none-elf-gcc "${rv32_c_flags[@]}" -I "$harness_dir/include" \
  -c "$harness_dir/rt/platform_rv32.c" -o "$build/rv32/platform_rv32.o"
link() { # <elf> <objects...>: the replacements come before RVfplib and libm, as in a vehicle link
  local elf=$1
  shift
  riscv32-none-elf-gcc "${rv32_target[@]}" -nostartfiles -T "$harness_dir/rt/link.ld" \
    -Wl,--gc-sections -Wl,--no-warn-rwx-segments "-Wl,-Map=${elf%.elf}.map" \
    "$harness_dir/rt/crt0.S" "$build/rv32/platform_rv32.o" "$@" "${objects[@]}" \
    "$build"/rv32/rvfplib/*.o -lm -o "$elf"
}
# Without the originals: with the eight functions defined ahead of -lm, an
# image that calls nothing else of libm must contain no object of libm.a.
riscv32-none-elf-gcc "${rv32_c_flags[@]}" -fno-builtin -c "$here/test/link_main.c" \
  -o "$build/rv32/link_main.o"
link "$build/rv32/link_check.elf" "$build/rv32/link_main.o"
if grep -E 'libm\.a\(' "$build/rv32/link_check.map"; then
  echo "error: newlib's objects were linked beside the replacements" >&2
  exit 1
fi
pids=()
for index in "${!routines[@]}"; do
  riscv32-none-elf-gcc "${rv32_c_flags[@]}" -I "$harness_dir/include" "-I$here/test" \
    "-DQEMU_FUNCTION=$index" "-DQEMU_CASES=$qemu_cases" -c "$here/test/qemu_main.c" \
    -o "$build/rv32/qemu_main.$index.o"
  link "$build/rv32/test.$index.elf" "$build/rv32/qemu_main.$index.o" "${originals[@]}"
  "$harness_dir/scripts/run-rv32.sh" "$build/rv32/test.$index.elf" \
    >"$logs/qemu-${routines[$index]}.log" &
  pids+=($!)
done
status=0
for pid in "${pids[@]}"; do
  wait "$pid" || status=1
done
: >"$logs/host-sweep.log"
for index in "${!routines[@]}"; do
  "$build/host/host_sweep.$index" >>"$logs/host-sweep.log"
  cat "$logs/qemu-${routines[$index]}.log"
done >"$logs/qemu.log"
grep '^QEMU' "$logs/qemu.log"
[[ $status -eq 0 ]] || {
  echo "error: a special value or errno differs from newlib's, or an image failed" >&2
  exit 1
}
diff <(grep '^RESULT' "$logs/qemu.log") "$logs/host-sweep.log" || {
  echo "error: the rv32 build and the host build return different results" >&2
  exit 1
}
echo "rv32 and host results identical: $(wc -l <"$logs/host-sweep.log" | tr -d ' ') classes," \
  "$(awk '{ sub("inputs=", "", $4); total += $4 } END { print total }' "$logs/host-sweep.log")" \
  "inputs"

echo "== mutants: each broken copy must fail its host test"
mutant() { # <name> <file in src/> <sed expression> <host test> <test arguments...>
  local name=$1 file=$2 expression=$3 test_name=$4
  shift 4
  local dir=$build/mutants/$name mutant_status=0
  mkdir -p "$dir/src"
  cp "$here"/src/*.c "$here"/src/*.h "$dir/src/"
  sed -e "$expression" "$here/src/$file" >"$dir/src/$file"
  if cmp -s "$here/src/$file" "$dir/src/$file"; then
    echo "error: mutant $name: the edit did not change src/$file" >&2
    exit 1
  fi
  host_build "$dir" "$dir/src"
  "$dir/$test_name" "$@" >"$logs/mutant-$name.log" || mutant_status=$?
  if [[ $mutant_status -ne 1 ]]; then
    echo "error: mutant $name was not caught (exit status $mutant_status)" >&2
    exit 1
  fi
  echo "MUTANT name=$name caught: $(grep -E 'max_ulp=|mismatches=[1-9]' "$logs/mutant-$name.log" |
    head -n 1 | cut -c 1-110)"
}
scratch=$build/mutants/uncertain.txt
mkdir -p "$build/mutants"
# The last term of a polynomial dropped.
mutant sin-last-term lf_trig.c 's/LF_SIN_2 - lf_mulhu(z, LF_SIN_3)/LF_SIN_2/' \
  host_unary sinf "$(max_ulp sinf)" "$scratch" 0x3f000000 4788186
mutant cos-last-term lf_trig.c 's/LF_COSK_2 - lf_mulhu(zh, LF_COSK_3)/LF_COSK_2/' \
  host_unary cosf "$(max_ulp cosf)" "$scratch" 0x3f000000 4788186
mutant asin-last-term lf_asin.c 's/LF_ASIN_6 + lf_mulhu(z, LF_ASIN_7)/LF_ASIN_6/' \
  host_unary asinf "$(max_ulp asinf)" "$scratch" 0x3e800000 8388608
mutant atan-table-last-term lf_atan.c 's/row->p3 + lf_mulh(h, row->p4)/row->p3/' \
  host_unary atanf "$(max_ulp atanf)" "$scratch" 0x3d000000 41943040
mutant atan2-small-term lf_atan.c 's/p = LF_ATAN_0 - lf_mulhu(z, p);/p = LF_ATAN_0;/' \
  host_binary atan2f "$(max_ulp atan2f)" "$scratch" 10000000
# The quotient's second digit shifted out: tanf is the routine it shows in.
mutant tan-short-quotient lf_common.h 's/((uint64_t)q1 << 5)/((uint64_t)q1 >> 27)/' \
  host_unary tanf "$(max_ulp tanf)" "$scratch" 0x3f490fdb 8388608
# The square root's correction step adds half of what it should.
mutant acos-root-half-correction lf_asin.c \
  's/= mulhsu(residual, r1);/= mulhsu(residual, r1) >> 1;/' \
  host_unary acosf "$(max_ulp acosf)" "$scratch" 0x3f000000 8388608
# 2/pi cut to 64 bits: arguments of 2^21 and above lose their reduced argument.
mutant trig-short-window lf_trig.c 's/^ *lf_mulhu(m, window\[8\]);$/        0;/' \
  host_unary sinf "$(max_ulp sinf)" "$scratch" 0x4a000000 8388608
# A subnormal result exactly half way rounds up instead of down.
mutant pack-half-up lf_common.h \
  's/dropped > 0x80000000u || (dropped == 0x80000000u \&\& sticky != 0)/dropped >= 0x80000000u/' \
  host_helpers
# The last conditional subtraction misses a remainder equal to the divisor.
mutant fmod-last-step lf_fmod.c 's/^    if (mx >= my) {$/    if (mx > my) {/' \
  host_binary fmodf 0 "$scratch" 1000000

python3 "$here/tools/summarise.py" "$logs" >"$build/results-$mode.md"
echo "== all checks passed; logs in $logs, summary in $build/results-$mode.md"
