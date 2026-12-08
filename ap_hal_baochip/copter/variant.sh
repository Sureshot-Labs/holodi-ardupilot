#!/usr/bin/env bash
# A copter build with other parameter defaults, without compiling anything:
# takes the linked image of a case that build.sh or this script has built,
# embeds that case's parameter defaults plus the given parameter files into a
# copy, and runs the copy in the QEMU twin. Where several set a parameter, the
# last file's value counts.
#
#   variant.sh <built case> <new name> <parameter file>...
#   variant.sh copter-prof copter-prof-nogsf experiments/no_gsf.parm
#   variant.sh copter-tuned-fastrate copter-tuned-fastrate-x-fixed \
#     experiments/fastrate_fixed.parm
#   variant.sh copter-ramwide-auto copter-ramwide-stress experiments/stress_*.parm
#
# Run inside the pinned toolchain shell (nix develop -c ...). Output in
# dabao/out/ap-hal/<new name>/, as build.sh writes it; the board run is
# `dabao/host/cycle.sh ap-hal/<new name> <port>`.
#
# COPTER_TWIN_FRAMES has no effect here: the twin's length is linked into the
# built case.
set -euo pipefail

[[ $# -ge 3 ]] || {
  echo "usage: $0 <built case> <new name> <parameter file>..." >&2
  exit 64
}
base=$1
variant=$2
shift 2
extra_parameters=("$@")
[[ $variant == copter* ]] || {
  echo "error: the new name must begin with 'copter' (cycle.sh picks the report by it)" >&2
  exit 64
}
copter_dir=$(cd "$(dirname "$0")" && pwd)
dabao_dir=$(cd "$copter_dir/../.." && pwd)/dabao
base_work=$dabao_dir/build/ap-hal/$base
base_out=$dabao_dir/out/ap-hal/$base
out_dir=$dabao_dir/out/ap-hal/$variant
work=$dabao_dir/build/ap-hal/$variant
[[ -f $base_work/blob.elf && -f $base_work/twin.elf && -f $base_work/defaults.parm ]] || {
  echo "error: $base_work has no linked image; run build.sh $base first" >&2
  exit 66
}
for file in "${extra_parameters[@]}"; do
  [[ -f $file ]] || {
    echo "error: $file not found" >&2
    exit 66
  }
done
# shellcheck source=dabao/blob/build-lib.sh
source "$dabao_dir/blob/build-lib.sh"

mkdir -p "$out_dir" "$work"
cp "$base_work/blob.elf" "$work/blob.elf"
cp "$base_work/twin.elf" "$work/twin.elf"
cat "$base_work/defaults.parm" "${extra_parameters[@]}" >"$work/defaults.parm.new"
mv "$work/defaults.parm.new" "$work/defaults.parm"
python3 "$copter_dir/embed_defaults.py" "$work/defaults.parm" "$work/blob.elf" "$work/twin.elf"
riscv32-none-elf-objcopy -O binary "$work/blob.elf" "$work/blob.bin"
# Must match code_origin in build.sh.
python3 "$dabao_dir/host/uf2.py" "$work/blob.bin" 0x600A0000 "$out_dir/blob.uf2"
cp "$work/blob.elf" "$work/blob.bin" "$work/defaults.parm" "$out_dir/"
for file in blob.map symbols.txt size.md features.md size.txt; do
  cp "$base_out/$file" "$out_dir/$file"
done

run_twin "$work/twin.elf" "$out_dir/twin.log"
grep -q '^HALTEST end$' "$out_dir/twin.log" || {
  echo "error: the twin did not finish; see $out_dir/twin.log" >&2
  exit 1
}
python3 "$copter_dir/copter_report.py" "$out_dir" --log twin.log >"$out_dir/twin-report.md"
if grep -E '^(- FAIL|PROBLEM)' "$out_dir/twin-report.md" >&2; then
  echo "error: the twin's run fails checks; see $out_dir/twin-report.md" >&2
  exit 1
fi
echo "$variant: $base with ${extra_parameters[*]##*/}, twin finished"
echo "blob: $out_dir/blob.uf2"
