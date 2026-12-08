#!/usr/bin/env bash
# Build the FreeRTOS latency test (rtbench.c) as a blob for a Dabao, plus its
# QEMU twin, and run the twin as a functional check.
#   build.sh [twin EKF passes, default 1]
# Run inside the pinned toolchain shell: nix develop -c dabao/freertos/build.sh
#
# The blob holds FreeRTOS, the test and ArduPilot's EKF3 benchmark as the
# low-priority workload, soft-float through RVfplib. Like the ArduPilot blobs
# it is flashed at the start of the Xous kernel region and run by the
# bare-metal image (`fcbench rt`).
# Output in dabao/out/freertos/:
#   blob.uf2    copy to the BAOCHIP volume after image/fcbench.uf2
#   twin.log    the same machine code in QEMU
#   size.txt    code and data that FreeRTOS and the test add
set -euo pipefail

twin_ekf_passes=${1:-1}
dabao_dir=$(cd "$(dirname "$0")/.." && pwd)
root=$(cd "$dabao_dir/.." && pwd)
freertos_dir=$dabao_dir/freertos
kernel=$root/third_party/freertos-kernel
kernel_commit=89592801dd8b73329a7583719b7e3567b50910e5 # tag V11.3.3
out_dir=$dabao_dir/out/freertos
work=$dabao_dir/build/freertos
name=freertos-ekf3-rvfplib

[[ $(git -C "$kernel" rev-parse HEAD 2>/dev/null) == "$kernel_commit" ]] || {
  echo "error: $kernel is not FreeRTOS-Kernel at $kernel_commit; clone it with" >&2
  echo "  git clone --depth 1 --branch V11.3.3 https://github.com/FreeRTOS/FreeRTOS-Kernel.git $kernel" >&2
  exit 66
}

# shellcheck source=harness/benches/ardupilot/common/build-lib.sh
source "$root/harness/benches/ardupilot/common/build-lib.sh"

# Same placement as dabao/ardupilot.sh; must match EXTERNAL_BLOB in xous/fcbench.rs.
code_origin=0x600A0000
code_length=0x80000
data_origin=0x61100000
data_length=0x70000
twin_shift=0x20000000
linker=riscv32-none-elf-g++
# shellcheck source=dabao/blob/build-lib.sh
source "$dabao_dir/blob/build-lib.sh"

mkdir -p "$out_dir" "$work/obj" "$work/rtos"
configure ekf3
compile_bench ekf3 "$work/obj" 0

c_flags=("${rv32_target[@]}" -std=gnu11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections)
# The platform keeps interrupts on during the EKF3 samples (BLOB_INTERRUPTIBLE)
# and leaves its entry point and exit() to rtbench.c.
riscv32-none-elf-gcc "${c_flags[@]}" -I "$harness_dir/include" -I "$dabao_dir/blob" \
  "-DBLOB_NAME=\"$name\"" -DBLOB_INTERRUPTIBLE -Dblob_main=platform_blob_main \
  -Dexit=platform_exit -c "$dabao_dir/blob/platform_blob.c" -o "$work/obj/blob_platform_blob.o"
# PERFORMANCE=1 selects RVfplib's fast variants, as in the harness builds.
for source in "${RVFPLIB_SRC:?run inside nix develop}"/src/asm/ieee754/*.S; do
  riscv32-none-elf-gcc "${rv32_target[@]}" -DPERFORMANCE=1 -c "$source" \
    -o "$work/obj/softfloat_$(basename "$source" .S).o"
done

rtos_includes=(-I "$freertos_dir" -I "$kernel/include" -I "$kernel/portable/GCC/RISC-V"
  -I "$kernel/portable/GCC/RISC-V/chip_specific_extensions/RISCV_no_extensions")
for source in "$kernel"/{tasks,list,queue}.c "$kernel/portable/GCC/RISC-V/port.c" \
  "$kernel/portable/GCC/RISC-V/portASM.S"; do
  riscv32-none-elf-gcc "${c_flags[@]}" "${rtos_includes[@]}" -c "$source" \
    -o "$work/rtos/kernel_$(basename "${source%.*}").o"
done
riscv32-none-elf-gcc "${c_flags[@]}" "${rtos_includes[@]}" -I "$dabao_dir/blob" \
  -c "$freertos_dir/rtbench.c" -o "$work/rtos/rtbench.o"
objects=("$work"/obj/*.o "$work"/rtos/*.o "$dabao_dir/blob/blob_crt.S")

riscv32-none-elf-gcc -march=rv32imac_zicsr -mabi=ilp32 -O2 -ffreestanding -Wall -Wextra \
  -Werror -I "$dabao_dir/blob" -I "$freertos_dir" "-DTWIN_EKF_PASSES=$twin_ekf_passes" \
  -c "$freertos_dir/twin_rt_host.c" -o "$work/twin_rt_host.o"
riscv32-none-elf-objcopy --prefix-alloc-sections=.twin "$work/twin_rt_host.o"
riscv32-none-elf-gcc -march=rv32imac_zicsr -mabi=ilp32 -c "$dabao_dir/twin/twin_crt.S" \
  -o "$work/twin_crt.o"

board=$work/blob.elf
twin=$work/twin.elf
link_blob "$board" "$code_origin" "$data_origin" blob_entry
link_blob "$twin" "$(printf '0x%X' $((code_origin + twin_shift)))" \
  "$(printf '0x%X' $((data_origin + twin_shift)))" _start \
  -DTWIN "$work/twin_crt.o" "$work/twin_rt_host.o"
cmp <(mnemonics "$board") <(mnemonics "$twin") || {
  echo "error: board blob and twin differ in their instructions" >&2
  exit 1
}
riscv32-none-elf-objcopy -O binary "$board" "$work/blob.bin"
python3 "$dabao_dir/host/uf2.py" "$work/blob.bin" "$code_origin" "$out_dir/blob.uf2"
{
  echo "# riscv32-none-elf-size of what the test adds to the EKF3 blob, in bytes"
  riscv32-none-elf-size "$work"/rtos/*.o
  echo "# the whole blob"
  riscv32-none-elf-size "$board"
} >"$out_dir/size.txt"

run_twin "$twin" "$out_dir/twin.log"
grep -q '^RTBENCH end$' "$out_dir/twin.log" || {
  echo "error: the twin did not finish; see $out_dir/twin.log" >&2
  tail -5 "$out_dir/twin.log" >&2
  exit 1
}
echo "$name: $(wc -c <"$work/blob.bin" | tr -d ' ') bytes," \
  "$(grep -c '^RTBENCH run ' "$out_dir/twin.log") runs in the twin"
echo "blob: $out_dir/blob.uf2"
