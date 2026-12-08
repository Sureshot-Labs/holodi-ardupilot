#!/usr/bin/env bash
# Run a bare-metal rv32 ELF in QEMU; the guest's exit code becomes ours.
set -euo pipefail

[[ $# -eq 1 ]] || {
  echo "usage: $0 <bench.elf>" >&2
  exit 64
}

# -icount shift=0 makes minstret count executed instructions exactly
#   (without it QEMU derives the counter from host time).
# f=off,d=off (zfa depends on f): any hardware floating-point instruction
#   traps, proving the binary is pure soft-float.
exec qemu-system-riscv32 \
  -M virt -cpu rv32,f=off,d=off,zfa=off -m 32M \
  -bios none -nographic -monitor none -serial stdio \
  -icount shift=0 \
  -kernel "$1"
