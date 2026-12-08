# Shared by dabao/ardupilot.sh and the other blob builds: linking a blob
# for the board and for its QEMU twin. Source this file after setting
#   dabao_dir    this directory's parent (dabao/)
#   work         directory for intermediate files
#   code_length  size of the blob's code region
#   data_length  size of its data region
#   objects      array of object files to link
#   linker       compiler driver used for linking (gcc or g++ of the toolchain)
# shellcheck shell=bash

link_blob() { # <output.elf> <code origin> <data origin> <entry> [extra ld.in defines and objects...]
  local out=$1 code=$2 data=$3 entry=$4
  shift 4
  local defines=() extra=() argument
  for argument in "$@"; do
    if [[ $argument == -D* ]]; then defines+=("$argument"); else extra+=("$argument"); fi
  done
  riscv32-none-elf-cpp -P -undef -x c "${defines[@]}" \
    "-DCODE_ORIGIN=$code" "-DCODE_LENGTH=$code_length" \
    "-DDATA_ORIGIN=$data" "-DDATA_LENGTH=$data_length" \
    "-DBLOB_ENTRY_SYMBOL=$entry" "$dabao_dir/blob/blob.ld.in" -o "${out%.elf}.ld"
  "$linker" -march=rv32imac_zicsr -mabi=ilp32 -nostartfiles \
    -T "${out%.elf}.ld" -Wl,--gc-sections -Wl,--no-warn-rwx-segments \
    -Wl,-Map="${out%.elf}.map" "${objects[@]}" "${extra[@]}" -lm -o "$out"
}

# Mnemonic of every instruction of the blob's code, in order. The header is
# data (addresses), so it is left out.
mnemonics() {
  riscv32-none-elf-objdump -d -j .text --no-show-raw-insn "$1" | awk '
    /^[0-9a-f]+ <.*>:$/ { header = ($2 ~ /^<(__blob_start|blob_header|blob_name)>:$/) }
    /^ *[0-9a-f]+:\t/ { if (!header) print $2 }'
}

build_twin_host() {
  riscv32-none-elf-gcc -march=rv32imac_zicsr -mabi=ilp32 -O2 -ffreestanding -Wall -Wextra \
    -Werror -I "$dabao_dir/blob" -c "$dabao_dir/twin/twin_host.c" -o "$work/twin_host.o"
  riscv32-none-elf-objcopy --prefix-alloc-sections=.twin "$work/twin_host.o"
  riscv32-none-elf-gcc -march=rv32imac_zicsr -mabi=ilp32 -c "$dabao_dir/twin/twin_crt.S" \
    -o "$work/twin_crt.o"
}

# Runs a twin in QEMU; its counter is the retired-instruction count. A twin
# that hangs is stopped after half an hour (the longest one takes ten minutes).
run_twin() { # <twin.elf> <log>
  local status=0
  timeout 1800 qemu-system-riscv32 -M virt -cpu rv32,f=off,d=off,zfa=off -m 64M -bios none \
    -nographic -monitor none -serial stdio -icount shift=0 -kernel "$1" >"$2" || status=$?
  if ((status == 124)); then
    echo "error: the twin $1 did not end within 30 minutes; see $2" >&2
  fi
  return "$status"
}
