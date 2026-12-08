#!/usr/bin/env bash
# Checks of build.sh's `-micro` replacements against ArduPilot's own
# functions, bit for bit (micro_test.cpp). About a minute.
# Run inside the pinned toolchain shell, from the repository root:
#   nix develop -c ap_hal_baochip/copter/micro/test/run.sh
#
#   1. host: constrain_value_line<float> on all triples of the edge values and
#      on random triples (override: MICRO_HOST_CASES per class),
#      calc_lowpass_alpha_dt called by threads taking turns, the millisecond
#      from tick periods
#   2. QEMU rv32: the same with the vehicle's compiler flags and RVfplib, and
#      the instructions per call
#   3. mutants: deliberately broken copies must fail the host test (exit 1)
#
# Writes only below dabao/build/micro-test (objects, logs, the test image).
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
micro=$(cd "$here/.." && pwd)
root=$(cd "$micro/../../.." && pwd)
build=$root/dabao/build/micro-test
logs=$build/logs
harness_dir=$root/harness
: "${RVFPLIB_SRC:?run inside nix develop}"
host_cases=${MICRO_HOST_CASES:-200000000}
host_lowpass_calls=20000000
qemu_cases=200000

port_includes=("-I$root/ap_hal_baochip/port" "-I$root/dabao/freertos" "-I$root/dabao/blob")
warnings=(-Wall -Wextra -Werror)
rv32_target=(-march=rv32imac_zicsr -mabi=ilp32 -O2 -g)
# ArduPilot's C++ flags that matter for the two functions (see the vehicle's
# build in ap_hal_baochip/build.sh).
rv32_cxx=("${rv32_target[@]}" -std=gnu++11 -fsingle-precision-constant -fno-exceptions
  -fno-rtti -ffunction-sections -fdata-sections "${warnings[@]}")

mkdir -p "$logs" "$build/gen" "$build/host" "$build/rv32/rvfplib"

echo "== the originals, cut out of ArduPilot's sources"
python3 "$micro/gen_micro.py" reference "$root/third_party/ardupilot/libraries" \
  "$build/gen/micro_reference.inc"
python3 "$micro/gen_micro.py" scheduler \
  "$root/third_party/ardupilot/libraries/AP_Scheduler/AP_Scheduler.cpp" \
  "$build/gen/AP_Scheduler.cpp"

host_build() { # <output> <directory of micro_math.cpp and port_millis.h>
  local output=$1 sources=$2
  c++ -O2 -std=c++17 "${warnings[@]}" -DMICRO_HOST_TEST "-I$build/gen" "-I$sources" \
    "${port_includes[@]}" "$here/micro_test.cpp" "$sources/micro_math.cpp" -o "$output"
}

echo "== host"
mkdir -p "$build/host/src"
cp "$micro/micro_math.cpp" "$root/ap_hal_baochip/port/port_millis.h" "$build/host/src/"
host_build "$build/host/micro_test" "$build/host/src"
"$build/host/micro_test" "$host_cases" "$host_lowpass_calls" | tee "$logs/host.log"

echo "== QEMU rv32: the vehicle's flags and soft-float routines"
for source in "$RVFPLIB_SRC"/src/asm/ieee754/*.S; do
  riscv32-none-elf-gcc "${rv32_target[@]}" -DPERFORMANCE=1 -c "$source" \
    -o "$build/rv32/rvfplib/softfloat_$(basename "$source" .S).o"
done
riscv32-none-elf-g++ "${rv32_cxx[@]}" -DMICRO_HOST_TEST "-DMICRO_QEMU_CASES=$qemu_cases" \
  "-I$build/gen" "${port_includes[@]}" -I "$harness_dir/include" \
  -c "$here/micro_test.cpp" -o "$build/rv32/micro_test.o"
riscv32-none-elf-g++ "${rv32_cxx[@]}" -DMICRO_HOST_TEST -c "$micro/micro_math.cpp" \
  -o "$build/rv32/micro_math.o"
riscv32-none-elf-gcc "${rv32_target[@]}" -std=gnu11 "${warnings[@]}" -I "$harness_dir/include" \
  -c "$harness_dir/rt/platform_rv32.c" -o "$build/rv32/platform_rv32.o"
riscv32-none-elf-g++ "${rv32_target[@]}" -nostartfiles -T "$harness_dir/rt/link.ld" \
  -Wl,--gc-sections -Wl,--no-warn-rwx-segments "-Wl,-Map=$build/rv32/test.map" \
  "$harness_dir/rt/crt0.S" "$build"/rv32/{platform_rv32,micro_test,micro_math}.o \
  "$build"/rv32/rvfplib/*.o -lm -o "$build/rv32/test.elf"
# The replacement for constrain_float must not call a soft-float routine
# unless it hands the call to the original.
riscv32-none-elf-objdump -d --no-show-raw-insn "$build/rv32/micro_math.o" \
  >"$build/rv32/micro_math.s"
if grep -E '__(add|sub|mul|div|lt|gt|le|ge|eq|ne|unord)sf[23]' "$build/rv32/micro_math.s"; then
  echo "error: micro_math.o calls a soft-float routine" >&2
  exit 1
fi
"$harness_dir/scripts/run-rv32.sh" "$build/rv32/test.elf" | tee "$logs/qemu.log"

echo "== mutants: each broken copy must fail the host test"
mutant() { # <name> <file> <sed expression>
  local name=$1 file=$2 expression=$3
  local dir=$build/mutants/$name status=0
  mkdir -p "$dir"
  cp "$build/host/src/micro_math.cpp" "$build/host/src/port_millis.h" "$dir/"
  sed -e "$expression" "$build/host/src/$file" >"$dir/$file"
  if cmp -s "$build/host/src/$file" "$dir/$file"; then
    echo "error: mutant $name: the edit did not change $file" >&2
    exit 1
  fi
  host_build "$dir/micro_test" "$dir"
  "$dir/micro_test" 2000000 2000000 >"$logs/mutant-$name.log" || status=$?
  if [[ $status -ne 1 ]]; then
    echo "error: mutant $name was not caught (exit status $status)" >&2
    exit 1
  fi
  echo "MUTANT name=$name caught: $(grep -E 'mismatches=[1-9]|FAIL' "$logs/mutant-$name.log" |
    head -n 1)"
}
# Negative values ordered by their bit patterns.
mutant constrain-sign micro_math.cpp \
  's/int32_t(SIGN - bits) : int32_t(bits)/int32_t(bits) : int32_t(bits)/'
# -0 below +0.
mutant constrain-minus-zero micro_math.cpp 's/int32_t(SIGN - bits) :/int32_t(SIGN - bits) - 1 :/'
# A NaN limit compared as a number.
mutant constrain-nan-limit micro_math.cpp 's/ || is_nan(low_bits) || is_nan(high_bits)//'
# A NaN value clamped instead of reported.
mutant constrain-nan-value micro_math.cpp 's/if (is_nan(amt_bits) || /if (/'
# The cache answers for another loop time.
mutant lowpass-key micro_math.cpp \
  's/entry.cutoff == cutoff_bits \&\& entry.dt == dt_bits/entry.cutoff == cutoff_bits/'
# A negative argument answered from the cache: no error report.
mutant lowpass-negative micro_math.cpp 's/((dt_bits | cutoff_bits) \& SIGN) != 0/false/'
# One cache for all threads, used from interrupt handlers too.
mutant lowpass-interrupt micro_math.cpp 's/if (port_in_interrupt()) {/if (false) {/'
# Milliseconds from the low 32 bits of the period count for ever.
mutant millis-32-bit port_millis.h 's/(whole >> 32) == 0/true/'

echo "== all checks passed; logs in $logs"
