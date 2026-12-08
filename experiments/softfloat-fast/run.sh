#!/usr/bin/env bash
# Fast __divsf3 and sqrtf for the Baochip (see README.md): rebuilds everything
# and reruns every check. About a minute on a ten-core machine.
# Run inside the pinned toolchain shell, from the repository root:
#   nix develop -c experiments/softfloat-fast/run.sh
#
#   1. the tables in src/ are what tools/gen_tables.py generates
#   2. rv32 objects: no call to a soft-float or libgcc routine
#   3. host: sqrtf over all 2^32 inputs; __divsf3 over the edge pairs and
#      3.4e9 random pairs (override: DIV_UNIFORM_PAIRS, DIV_STRUCTURED_PAIRS)
#   4. QEMU rv32: both against RVfplib's __divsf3 and newlib's sqrtf, bit for
#      bit, with the instructions of every call
#   5. mutants: deliberately broken copies must fail the host tests (exit 1)
#
# Writes only below experiments/softfloat-fast/build (objects, logs, the test
# image). Result lines are also printed; build/logs keeps them.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
build=$here/build
logs=$build/logs
harness_dir=$(cd "$here/../../harness" && pwd)
: "${RVFPLIB_SRC:?run inside nix develop}"
div_uniform_pairs=${DIV_UNIFORM_PAIRS:-2200000000}
div_structured_pairs=${DIV_STRUCTURED_PAIRS:-200000000}

rv32_target=(-march=rv32imac_zicsr -mabi=ilp32 -O2 -g)
c_flags=(-std=gnu11 -Wall -Wextra -Werror)
rv32_c_flags=("${rv32_target[@]}" "${c_flags[@]}" -ffunction-sections -fdata-sections)
host_c_flags=(-O2 "${c_flags[@]}" "-I$here/src" "-I$here/test")
# The host's libm has its own sqrtf and the host's compiler runtime its own
# __divsf3: the host build of the routines under test gets other names.
host_names=(-Dsqrtf=sf_fast_sqrtf -D__ieee754_sqrtf=sf_fast_ieee754_sqrtf
  -D__divsf3=sf_fast_divsf3)

mkdir -p "$logs" "$build/gen" "$build/host" "$build/rv32/rvfplib" "$build/rv32/newlib"

echo "== tables"
python3 "$here/tools/gen_tables.py" "$build/gen"
for table in divsf3_recip_table.inc sqrtf_rsqrt_table.inc; do
  cmp "$build/gen/$table" "$here/src/$table" || {
    echo "error: src/$table is not what tools/gen_tables.py generates" >&2
    exit 1
  }
done

echo "== rv32 objects"
# -fno-builtin: the compiler must not treat sqrtf as its own built-in.
for name in divsf3 sqrtf; do
  riscv32-none-elf-gcc "${rv32_c_flags[@]}" -fno-builtin "-I$here/src" \
    -c "$here/src/${name}_fast.c" -o "$build/rv32/softfloat_fast_$name.o"
done
undefined=$(riscv32-none-elf-nm -u "$build"/rv32/softfloat_fast_{divsf3,sqrtf}.o |
  awk 'NF == 2 { print $2 }' | sort | tr '\n' ' ')
[[ $undefined == "__errno " ]] || {
  echo "error: the objects call out to: $undefined(only __errno is expected)" >&2
  exit 1
}
riscv32-none-elf-size "$build"/rv32/softfloat_fast_{divsf3,sqrtf}.o | tee "$logs/size.log"

host_build() { # <output> <routine sources dir> <test source>
  local output=$1 sources=$2 test_source=$3 name
  for name in divsf3 sqrtf; do
    cc "${host_c_flags[@]}" "${host_names[@]}" -c "$sources/${name}_fast.c" \
      -o "$output.$name.o"
  done
  cc "${host_c_flags[@]}" "$test_source" "$output.divsf3.o" "$output.sqrtf.o" -lm -lpthread \
    -o "$output"
}

echo "== host: sqrtf, all 2^32 inputs"
host_build "$build/host/host_sqrt" "$here/src" "$here/test/host_sqrt.c"
"$build/host/host_sqrt" | tee "$logs/host-sqrt.log"

echo "== host: __divsf3, edge pairs and random pairs"
host_build "$build/host/host_div" "$here/src" "$here/test/host_div.c"
"$build/host/host_div" "$div_uniform_pairs" "$div_structured_pairs" | tee "$logs/host-div.log"

echo "== QEMU rv32: against RVfplib's __divsf3 and newlib's sqrtf"
# The originals, under other names. RVfplib as the vehicle build compiles it
# (ap_hal_baochip/build.sh), without its __divsf3: that one becomes orig_divsf3.
for source in "$RVFPLIB_SRC"/src/asm/ieee754/*.S; do
  riscv32-none-elf-gcc "${rv32_target[@]}" -DPERFORMANCE=1 -c "$source" \
    -o "$build/rv32/rvfplib/softfloat_$(basename "$source" .S).o"
done
riscv32-none-elf-objcopy --redefine-sym __divsf3=orig_divsf3 \
  "$build/rv32/rvfplib/softfloat___divsf3.o" "$build/rv32/orig_divsf3.o"
rm -f "$build/rv32/rvfplib/softfloat___divsf3.o"
# newlib's sqrtf wrapper and __ieee754_sqrtf, taken out of libm.a. Their own
# divisions (0/0 for a negative argument) go to the original __divsf3.
libm=$(riscv32-none-elf-gcc "${rv32_target[@]}" -print-file-name=libm.a)
(cd "$build/rv32/newlib" && riscv32-none-elf-ar x "$libm" libm_a-wf_sqrt.o libm_a-ef_sqrt.o)
for member in wf_sqrt ef_sqrt; do
  riscv32-none-elf-objcopy --redefine-sym sqrtf=orig_sqrtf \
    --redefine-sym __ieee754_sqrtf=orig_ieee754_sqrtf --redefine-sym __divsf3=orig_divsf3 \
    "$build/rv32/newlib/libm_a-$member.o" "$build/rv32/orig_$member.o"
done
riscv32-none-elf-gcc "${rv32_c_flags[@]}" -I "$harness_dir/include" "-I$here/test" \
  -c "$here/test/qemu_main.c" -o "$build/rv32/qemu_main.o"
riscv32-none-elf-gcc "${rv32_c_flags[@]}" -I "$harness_dir/include" \
  -c "$harness_dir/rt/platform_rv32.c" -o "$build/rv32/platform_rv32.o"
# The replacements come before RVfplib and libm, as in a vehicle link.
riscv32-none-elf-gcc "${rv32_target[@]}" -nostartfiles -T "$harness_dir/rt/link.ld" \
  -Wl,--gc-sections -Wl,--no-warn-rwx-segments "-Wl,-Map=$build/rv32/test.map" \
  "$harness_dir/rt/crt0.S" "$build"/rv32/{platform_rv32,qemu_main}.o \
  "$build"/rv32/softfloat_fast_{divsf3,sqrtf}.o \
  "$build"/rv32/orig_{divsf3,wf_sqrt,ef_sqrt}.o "$build"/rv32/rvfplib/*.o -lm \
  -o "$build/rv32/test.elf"
# Defining sqrtf and __ieee754_sqrtf ahead of -lm must keep newlib's two
# objects out of the image.
if grep -qE 'libm\.a\(libm_a-[ew]f_sqrt\.o\)' "$build/rv32/test.map"; then
  echo "error: libm's sqrtf objects were linked beside the replacements" >&2
  exit 1
fi
"$harness_dir/scripts/run-rv32.sh" "$build/rv32/test.elf" | tee "$logs/qemu.log"

echo "== mutants: each broken copy must fail its host test"
mutant() { # <name> <file in src/> <sed expression> <host test> [test arguments...]
  local name=$1 file=$2 expression=$3 test_name=$4
  shift 4
  local dir=$build/mutants/$name status=0
  mkdir -p "$dir"
  cp "$here"/src/*.c "$here"/src/*.h "$here"/src/*.inc "$dir/"
  sed -e "$expression" "$here/src/$file" >"$dir/$file"
  if cmp -s "$here/src/$file" "$dir/$file"; then
    echo "error: mutant $name: the edit did not change src/$file" >&2
    exit 1
  fi
  cc "${host_c_flags[@]/-I$here\/src/-I$dir}" "${host_names[@]}" -c "$dir/divsf3_fast.c" \
    -o "$dir/divsf3.o"
  cc "${host_c_flags[@]/-I$here\/src/-I$dir}" "${host_names[@]}" -c "$dir/sqrtf_fast.c" \
    -o "$dir/sqrtf.o"
  cc "${host_c_flags[@]/-I$here\/src/-I$dir}" "$here/test/$test_name.c" "$dir/divsf3.o" \
    "$dir/sqrtf.o" -lm -lpthread -o "$dir/$test_name"
  "$dir/$test_name" "$@" >"$logs/mutant-$name.log" || status=$?
  if [[ $status -ne 1 ]]; then
    echo "error: mutant $name was not caught (exit status $status)" >&2
    exit 1
  fi
  echo "MUTANT name=$name caught: $(grep -E 'mismatches=[1-9]|violations=[1-9]' \
    "$logs/mutant-$name.log" | head -n 1)"
}
# No final rounding step.
mutant div-no-rounding divsf3_fast.c 's/= 2 \* remainder > divisor;/= 0;/' \
  host_div 20000000 20000000
mutant sqrt-no-rounding sqrtf_fast.c \
  's/= residual > (int32_t)root;/= 0 \& (uint32_t)residual;/' host_sqrt
# A subnormal tie rounds up instead of to even.
mutant div-tie-up divsf3_fast.c 's/(above_half | (tie & kept))/(above_half | tie)/' \
  host_div 20000000 20000000
# The Newton step may overshoot (negation instead of complement).
mutant div-recip-overshoot divsf3_recip.h 's/= ~sf_mulhu(/= -sf_mulhu(/' \
  host_div 20000000 20000000
# errno also for -0.
mutant sqrt-errno-minus-zero sqrtf_fast.c 's/if (bits > SF_SIGN \&\&/if (bits >= SF_SIGN \&\&/' \
  host_sqrt
# The correction step of the root adds half of what it should.
mutant sqrt-half-correction sqrtf_fast.c \
  's/mulhsu(residual1, r) >> 20/mulhsu(residual1, r) >> 21/' host_sqrt

echo "== all checks passed; logs in $logs"
