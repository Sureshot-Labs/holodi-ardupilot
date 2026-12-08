#!/usr/bin/env bash
# Exhaustive hash run of the integer libm on a Dabao (README.md in this
# directory): builds the blobs, their QEMU twins and the expected hashes, and
# checks the whole chain in QEMU. It does not touch a board.
#   build.sh [ram|xip] [selection...]
# ram (default): the eight functions and the loop around them execute from
#   SRAM, as the soft-float objects of the vehicle's copter-ramwide builds do
#   (their tables stay in RRAM). xip: everything executes in place from RRAM.
# selection: sinf cosf tanf asinf acosf atanf atan2f fmodf (one function per
#   blob) and all (one blob, about four hours on the board); default: every one.
# Run inside the pinned toolchain shell: nix develop -c experiments/libm-fast/board/build.sh
#
# Output:
#   expected.txt (here)                     every expected partial and final hash
#   dabao/out/libm-hash/<selection>[-xip]/  blob.uf2 for dabao/host/cycle.sh,
#                                           twin.log: the blob's machine code in QEMU,
#                                           first part of every function
# and the checks, each of which must hold:
#   - the rv32 objects are the vehicle's (if a -fastm vehicle build is around)
#   - board blob and twin have the same instructions
#   - every twin.log matches expected.txt (check.py --partial)
#   - a blob with a broken asinf/acosf kernel is reported as FAIL
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
dabao_dir=$root/dabao
sources=$here/../src
functions=(sinf cosf tanf asinf acosf atanf atan2f fmodf)

placement=ram
if [[ ${1:-} == ram || ${1:-} == xip ]]; then
  placement=$1
  shift
fi
selections=("$@")
[[ ${#selections[@]} -gt 0 ]] || selections=("${functions[@]}" all)
suffix=
[[ $placement == ram ]] || suffix=-xip

# Must match EXTERNAL_BLOB in dabao/xous/fcbench.rs, as in dabao/ardupilot.sh.
code_origin=0x600A0000
code_length=0x80000
data_origin=0x61100000
data_length=0x70000
twin_shift=0x20000000
linker=riscv32-none-elf-gcc
build_root=$dabao_dir/build/libm-hash
# The vehicle's flags for these sources (ap_hal_baochip/build.sh, -fastm).
rv32_target=(-march=rv32imac_zicsr -mabi=ilp32 -O2 -g)
rv32_flags=("${rv32_target[@]}" -ffunction-sections -fdata-sections -fno-builtin
  -Wall -Wextra -Werror)

# Bit mask over enum function (hash_plan.h) of a selection.
selection_mask() { # <selection>
  local index
  if [[ $1 == all ]]; then
    echo 0xff
    return
  fi
  for index in "${!functions[@]}"; do
    if [[ ${functions[$index]} == "$1" ]]; then
      printf '0x%02x\n' $((1 << index))
      return
    fi
  done
  echo "error: unknown selection '$1' (${functions[*]} all)" >&2
  exit 64
}

# Compiles the four routine sources of <source dir> into <object dir>.
compile_routines() { # <source dir> <object dir>
  local routine
  mkdir -p "$2"
  for routine in trig asin atan fmod; do
    riscv32-none-elf-gcc "${rv32_flags[@]}" "-I$1" -c "$1/lf_$routine.c" \
      -o "$2/softfloat_libm_$routine.o"
  done
}

# Disassembly with relocations and the contents of the read-only data of an
# object, without anything that names the file.
code_and_tables() { # <object>
  riscv32-none-elf-objdump -d -r "$1" | tail -n +3
  riscv32-none-elf-objdump -s "$1" |
    awk '/^Contents of section/ { keep = ($4 ~ /^\.s?rodata/) } keep'
}

# Mnemonics of the eight functions, wherever the linker put them.
routine_mnemonics() { # <elf>
  local name
  for name in "${functions[@]}"; do
    riscv32-none-elf-objdump -d --no-show-raw-insn "--disassemble=$name" "$1" |
      awk '/^ *[0-9a-f]+:\t/ { print $2 }'
  done
}

# Builds blob and twin of <name> from the routine objects in <object dir>
# into <work>; leaves $work/blob.bin and $work/twin.elf.
build_blob() { # <name> <mask> <routine object dir> <work>
  local name=$1 mask=$2 routine_objects=$3
  work=$4
  local link_defines=()
  mkdir -p "$work"
  riscv32-none-elf-gcc "${rv32_flags[@]}" -std=gnu11 -I "$dabao_dir/blob" \
    "-DBLOB_NAME=\"libm-hash-$name\"" -c "$here/blob_entry.c" -o "$work/libmhash_entry.o"
  riscv32-none-elf-gcc "${rv32_flags[@]}" -std=gnu11 "-I$here" -I "$dabao_dir/blob" \
    "-DLIBMHASH_FUNCTIONS=${mask}u" -c "$here/blob_main.c" -o "$work/libmhash_loops.o"
  objects=("$work/libmhash_entry.o" "$work/libmhash_loops.o"
    "$routine_objects"/softfloat_libm_*.o "$dabao_dir/blob/blob_crt.S")
  if [[ $placement == ram ]]; then
    # blob.ld.in links the code of these files into .data, which the blob's
    # start-up code copies to SRAM.
    link_defines=("-DRAM_CODE=*softfloat_libm_*.o *libmhash_loops.o")
  fi
  build_twin_host
  link_blob "$work/blob.elf" "$code_origin" "$data_origin" blob_entry "${link_defines[@]}"
  link_blob "$work/twin.elf" "$(printf '0x%X' $((code_origin + twin_shift)))" \
    "$(printf '0x%X' $((data_origin + twin_shift)))" _start \
    -DTWIN "${link_defines[@]}" "$work/twin_crt.o" "$work/twin_host.o"
  if ! cmp <(mnemonics "$work/blob.elf") <(mnemonics "$work/twin.elf") ||
    ! cmp <(routine_mnemonics "$work/blob.elf") <(routine_mnemonics "$work/twin.elf"); then
    echo "error: $name: board blob and twin differ in their instructions" >&2
    exit 1
  fi
  if grep -qE 'libm\.a\(|__(add|sub|mul|div)[sd]f3' "$work/blob.map"; then
    echo "error: $name: newlib's libm or soft float was linked into the blob" >&2
    exit 1
  fi
  # Where the eight functions ended up: SRAM for ram, RRAM for xip.
  local address
  address=$(riscv32-none-elf-nm "$work/blob.elf" |
    awk '$3 ~ /^(sinf|cosf|tanf|asinf|acosf|atanf|atan2f|fmodf)$/ { print substr($1, 1, 3); exit }')
  if [[ $placement == ram && $address != 611 ]] || [[ $placement == xip && $address != 600 ]]; then
    echo "error: $name: the functions are at 0x$address..., not where '$placement' puts them" >&2
    exit 1
  fi
  riscv32-none-elf-objcopy -O binary "$work/blob.elf" "$work/blob.bin"
}

# shellcheck source=dabao/blob/build-lib.sh
source "$dabao_dir/blob/build-lib.sh"

echo "== rv32 objects from the frozen sources"
compile_routines "$sources" "$build_root/obj"
vehicle_objects=$dabao_dir/build/ap-hal/copter-ramwide-fastm/obj
if [[ -f $vehicle_objects/softfloat_libm_trig.o ]]; then
  for object in "$build_root"/obj/softfloat_libm_*.o; do
    if ! cmp <(code_and_tables "$object") \
      <(code_and_tables "$vehicle_objects/$(basename "$object")") >/dev/null; then
      echo "error: $(basename "$object") differs from the one in $vehicle_objects" >&2
      echo "(rebuild that vehicle if src/ changed after it was built)" >&2
      exit 1
    fi
  done
  echo "code and tables identical to the objects of the vehicle build copter-ramwide-fastm"
else
  echo "note: no -fastm vehicle build in dabao/build to compare the objects with"
fi

echo "== expected hashes (host, all cores; about two minutes)"
host_names=()
for name in "${functions[@]}"; do
  host_names+=("-D$name=lf_$name")
done
mkdir -p "$build_root/host"
host_objects=()
for routine in trig asin atan fmod; do
  cc -O2 -std=gnu11 -Wall -Wextra -Werror "-I$sources" "${host_names[@]}" \
    -c "$sources/lf_$routine.c" -o "$build_root/host/lf_$routine.o"
  host_objects+=("$build_root/host/lf_$routine.o")
done
cc -O2 -std=gnu11 -Wall -Wextra -Werror "-I$here" "$here/expected.c" "${host_objects[@]}" \
  -lpthread -o "$build_root/host/expected"
"$build_root/host/expected" >"$build_root/expected.txt"
if cmp -s "$build_root/expected.txt" "$here/expected.txt"; then
  echo "expected.txt: unchanged ($(wc -l <"$here/expected.txt" | tr -d ' ') lines)"
else
  cp "$build_root/expected.txt" "$here/expected.txt"
  echo "expected.txt: written ($(wc -l <"$here/expected.txt" | tr -d ' ') lines)"
fi

echo "== blobs and twins ($placement)"
pids=()
names=()
for selection in "${selections[@]}"; do
  mask=$(selection_mask "$selection")
  name=$selection$suffix
  out_dir=$dabao_dir/out/libm-hash/$name
  mkdir -p "$out_dir"
  build_blob "$name" "$mask" "$build_root/obj" "$build_root/$name"
  python3 "$dabao_dir/host/uf2.py" "$work/blob.bin" "$code_origin" "$out_dir/blob.uf2"
  echo "$name: $(wc -c <"$work/blob.bin" | tr -d ' ') bytes, $out_dir/blob.uf2"
  run_twin "$work/twin.elf" "$out_dir/twin.log" &
  pids+=($!)
  names+=("$name")
done

echo "== a broken copy: asinf and acosf without the last term of their polynomial"
mkdir -p "$build_root/broken/src"
cp "$sources"/*.c "$sources"/*.h "$build_root/broken/src/"
sed -e 's/LF_ASIN_6 + lf_mulhu(z, LF_ASIN_7)/LF_ASIN_6/' "$sources/lf_asin.c" \
  >"$build_root/broken/src/lf_asin.c"
if cmp -s "$sources/lf_asin.c" "$build_root/broken/src/lf_asin.c"; then
  echo "error: the edit did not change lf_asin.c" >&2
  exit 1
fi
compile_routines "$build_root/broken/src" "$build_root/broken/obj"
# asinf, acosf (broken) and atanf (not): mask 0x38.
build_blob "broken$suffix" 0x38 "$build_root/broken/obj" "$build_root/broken/blob$suffix"
broken_work=$work
run_twin "$broken_work/twin.elf" "$broken_work/twin.log" &
broken_pid=$!

echo "== twins in QEMU: the first part of every function (several minutes)"
status=0
for index in "${!pids[@]}"; do
  name=${names[$index]}
  if ! wait "${pids[$index]}"; then
    echo "error: the twin of $name failed; see $dabao_dir/out/libm-hash/$name/twin.log" >&2
    status=1
    continue
  fi
  python3 "$here/check.py" "$dabao_dir/out/libm-hash/$name/twin.log" --partial |
    sed "s/^/$name: /" || status=1
done
wait "$broken_pid" || status=1
broken_report=$(python3 "$here/check.py" "$broken_work/twin.log" --partial) && {
  echo "error: the broken blob passed the check" >&2
  status=1
}
while IFS= read -r line; do
  echo "broken: $line"
done <<<"$broken_report"
[[ $broken_report == *"FAIL asinf"* && $broken_report == *"FAIL acosf"* &&
  $broken_report == *"PASS atanf"* ]] || {
  echo "error: the broken blob must fail in asinf and acosf and pass in atanf" >&2
  status=1
}
if ((status != 0)); then
  echo "error: a check failed" >&2
  exit 1
fi
echo "== all checks passed; run a blob with dabao/host/cycle.sh libm-hash/<selection>$suffix <port>"
