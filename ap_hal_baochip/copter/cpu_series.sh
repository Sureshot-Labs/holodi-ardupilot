#!/usr/bin/env bash
# Runs the cases of research/cpu-optimisations.md on a Dabao, one after the
# other, and prints the comparison table.
#
#   cpu_series.sh <serial-port> [case...]
#
# Without cases: the baseline, each optimisation alone, and the combinations.
# Every case must have been built (build.sh or variant.sh). Run outside
# `nix develop`, like dabao/host/cycle.sh, with the board in boot1's UF2 mode.
# A case that fails is reported and the series goes on.
set -euo pipefail

[[ $# -ge 1 ]] || {
  echo "usage: $0 <serial-port> [case...]" >&2
  exit 64
}
port=$1
shift
cases=("$@")
if [[ ${#cases[@]} -eq 0 ]]; then
  all=copter-ramwide-nodcm-fxp-fastsf-fastm
  cases=(copter-ramwide copter-ramwide-fxcov copter-ramwide-fxmag copter-ramwide-fxp
    copter-ramwide-fastsf copter-ramwide-fastm copter-ramwide-x-no_gsf copter-ramwide-nodcm
    copter-ramwide-x-lowrate copter-ramwide-fxp-fastsf copter-ramwide-fxp-fastsf-fastm
    "$all" "$all-x-no_gsf")
fi
copter_dir=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$copter_dir/../.." && pwd)

done_cases=()
for name in "${cases[@]}"; do
  echo "== $name"
  if "$root/dabao/host/cycle.sh" "ap-hal/$name" "$port"; then
    done_cases+=("$name")
  else
    echo "== $name FAILED" >&2
  fi
done
python3 "$copter_dir/compare_runs.py" "${done_cases[@]}"
