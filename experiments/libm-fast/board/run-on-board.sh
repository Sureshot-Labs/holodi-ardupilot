#!/usr/bin/env bash
# Runs one hash blob on a connected Dabao and checks its log (README.md in
# this directory). Flashing, running, capturing and the reset back to boot1
# are dabao/host/cycle.sh's; this adds the comparison with expected.txt.
#   run-on-board.sh <selection> <serial-port>
# <selection>: a directory of dabao/out/libm-hash (sinf ... fmodf, all, or one
# with -xip), built by build.sh. Needs what cycle.sh needs: the board in
# boot1's UF2 mode with `bootwait` enabled. macOS only.
set -euo pipefail

[[ $# -eq 2 ]] || {
  echo "usage: $0 <selection> <serial-port>" >&2
  exit 64
}
here=$(cd "$(dirname "$0")" && pwd)
dabao_dir=$(cd "$here/../../../dabao" && pwd)
out_dir=$dabao_dir/out/libm-hash/$1
[[ -f $out_dir/blob.uf2 ]] || {
  echo "error: $out_dir/blob.uf2 is missing; run build.sh first" >&2
  exit 66
}
# A log of an earlier run must not be taken for this one's.
if [[ -f $out_dir/board.log ]]; then
  mv "$out_dir/board.log" "$out_dir/board.previous.log"
fi
# cycle.sh ends with "did not finish" and status 1 for these blobs: its report
# step (ardupilot_report.py) looks for benchmark lines, which they do not print.
"$dabao_dir/host/cycle.sh" "libm-hash/$1" "$2" || true
[[ -f $out_dir/board.log ]] || {
  echo "error: no board.log was captured" >&2
  exit 1
}
python3 "$here/check.py" "$out_dir/board.log"
