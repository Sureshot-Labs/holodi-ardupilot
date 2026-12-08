#!/usr/bin/env bash
# Build one ArduPilot benchmark (harness/benches/ardupilot/<bench>) as a blob
# for a Dabao, plus its QEMU twin.
#   ardupilot.sh <ekf3|control|imu> <libgcc|rvfplib> [load]
# With `load` the blob keeps interrupts on while it runs its samples; it then
# serves as the workload of the interrupt test in dabao/io and goes to
# dabao/out/<bench>-<softfloat>-load/.
# Run inside the pinned toolchain shell: nix develop -c dabao/ardupilot.sh ekf3 rvfplib
#
# These blobs are too large for the bare-metal image's own slots, so each gets
# its own UF2 file for the start of the Xous kernel region and runs from there.
# Output in dabao/out/<bench>-<softfloat>/:
#   blob.uf2    copy to the BAOCHIP volume after an fcbench.uf2 with `fcbench x`
#   twin.log    the same machine code in QEMU: exact instruction counts
set -euo pipefail

[[ $# -eq 2 || ($# -eq 3 && $3 == load) ]] || {
  echo "usage: $0 <ekf3|control|imu> <libgcc|rvfplib> [load]" >&2
  exit 64
}
bench=$1
softfloat=$2
name=$bench-$softfloat
platform_defines=()
if [[ $# -eq 3 ]]; then
  name+=-load
  platform_defines=(-DBLOB_INTERRUPTIBLE)
fi

dabao_dir=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$dabao_dir/.." && pwd)
out_dir=$dabao_dir/out/$name
work=$dabao_dir/build/$name

# shellcheck source=harness/benches/ardupilot/common/build-lib.sh
source "$root/harness/benches/ardupilot/common/build-lib.sh"

# Must match EXTERNAL_BLOB in xous/fcbench.rs. Data, bss and heap sit in the
# RAM window that fcbench leaves to blobs; the twin runs 0x20000000 higher.
code_origin=0x600A0000
code_length=0x80000
data_origin=0x61100000
data_length=0x70000
twin_shift=0x20000000
linker=riscv32-none-elf-g++
# shellcheck source=dabao/blob/build-lib.sh
source "$dabao_dir/blob/build-lib.sh"

softfloat_sources=()
case $softfloat in
  libgcc) ;;
  rvfplib) softfloat_sources=("${RVFPLIB_SRC:?run inside nix develop}"/src/asm/ieee754/*.S) ;;
  *)
    echo "error: unknown soft-float library '$softfloat'" >&2
    exit 64
    ;;
esac

mkdir -p "$out_dir" "$work/obj"
configure "$bench"
compile_bench "$bench" "$work/obj" 0
for source in "$dabao_dir/blob/platform_blob.c" "$harness_dir/bench.c"; do
  riscv32-none-elf-gcc "${rv32_target[@]}" -std=gnu11 -Wall -Wextra -Werror \
    -ffunction-sections -fdata-sections -I "$harness_dir/include" -I "$dabao_dir/blob" \
    "-DBLOB_NAME=\"$name\"" "${platform_defines[@]}" -c "$source" \
    -o "$work/obj/blob_$(basename "$source" .c).o"
done
# PERFORMANCE=1 selects RVfplib's fast variants, as in the harness builds.
for source in "${softfloat_sources[@]}"; do
  riscv32-none-elf-gcc "${rv32_target[@]}" -DPERFORMANCE=1 -c "$source" \
    -o "$work/obj/softfloat_$(basename "$source" .S).o"
done
objects=("$work"/obj/*.o "$dabao_dir/blob/blob_crt.S")

build_twin_host
board=$work/blob.elf
twin=$work/twin.elf
link_blob "$board" "$code_origin" "$data_origin" blob_entry
link_blob "$twin" "$(printf '0x%X' $((code_origin + twin_shift)))" \
  "$(printf '0x%X' $((data_origin + twin_shift)))" _start \
  -DTWIN "$work/twin_crt.o" "$work/twin_host.o"
cmp <(mnemonics "$board") <(mnemonics "$twin") || {
  echo "error: board blob and twin differ in their instructions" >&2
  exit 1
}
riscv32-none-elf-objcopy -O binary "$board" "$work/blob.bin"
python3 "$dabao_dir/host/uf2.py" "$work/blob.bin" "$code_origin" "$out_dir/blob.uf2"
run_twin "$twin" "$out_dir/twin.log"
echo "$name: $(wc -c <"$work/blob.bin" | tr -d ' ') bytes," \
  "$(grep -cE '^(EKF|STAT) ' "$out_dir/twin.log") result lines in the twin"
echo "blob: $out_dir/blob.uf2"
