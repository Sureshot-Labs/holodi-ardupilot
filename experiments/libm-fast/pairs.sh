#!/usr/bin/env bash
# More coverage for atan2f and fmodf, the two functions that cannot be run on
# every input (README.md, "Acceptance checks"):
#   1. structured sweeps (test/host_pairs.c): every significand of one
#      argument against fixed significands of the other at 97 exponent
#      differences, every pair of exponents, the subnormals, the special values
#      by C99 Annex F; for fmodf also all 2^32 dividends for four divisors
#   2. random pairs (test/host_binary.c): 2e10 for atan2f, 1e10 for fmodf
#   3. five mutants must fail the structured sweeps
# Run inside the pinned toolchain shell, from the repository root:
#   nix develop -c experiments/libm-fast/pairs.sh          about 25 minutes on ten cores
#   nix develop -c experiments/libm-fast/pairs.sh quick    every 251st value, 1e8 random
#                                                          pairs: a minute
# Writes only below experiments/libm-fast/build/pairs; logs in build/logs-pairs-<mode>.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
mode=${1:-full}
case $mode in
  full)
    stride=1
    atan2_pairs=20000000000
    fmod_pairs=10000000000
    ;;
  quick)
    stride=251
    atan2_pairs=100000000
    fmod_pairs=100000000
    ;;
  *)
    echo "usage: $0 [full|quick]" >&2
    exit 64
    ;;
esac
build=$here/build/pairs
logs=$here/build/logs-pairs-$mode
mkdir -p "$build" "$logs"

host_c_flags=(-O2 -std=gnu11 -Wall -Wextra -Werror "-I$here/test")
routines=(sinf cosf tanf asinf acosf atanf atan2f fmodf)
host_names=()
for name in "${routines[@]}"; do
  host_names+=("-D$name=lf_$name")
done

host_build() { # <output-dir> <routine sources dir>
  local output=$1 routine_sources=$2 source test_source
  local host_objects=()
  mkdir -p "$output"
  for source in lf_atan lf_fmod; do
    cc "${host_c_flags[@]}" "-I$routine_sources" "${host_names[@]}" \
      -c "$routine_sources/$source.c" -o "$output/$source.o"
    host_objects+=("$output/$source.o")
  done
  for test_source in host_pairs host_binary; do
    cc "${host_c_flags[@]}" "-I$routine_sources" "$here/test/$test_source.c" \
      "${host_objects[@]}" -lm -lpthread -o "$output/$test_source"
  done
}

host_build "$build/host" "$here/src"
status=0

echo "== structured sweeps ($mode)"
"$build/host/host_pairs" atan2f 0.503 "$build/uncertain-atan2f-sweeps.txt" "$stride" |
  tee "$logs/sweeps-atan2f.log" || status=1
"$build/host/host_pairs" fmodf 0 "$build/uncertain-fmodf-sweeps.txt" "$stride" |
  tee "$logs/sweeps-fmodf.log" || status=1

echo "== random pairs ($mode)"
"$build/host/host_binary" atan2f 0.503 "$build/uncertain-atan2f-random.txt" "$atan2_pairs" |
  tee "$logs/random-atan2f.log" || status=1
"$build/host/host_binary" fmodf 0 "$build/uncertain-fmodf-random.txt" "$fmod_pairs" |
  tee "$logs/random-fmodf.log" || status=1

echo "== roundings the double could not decide"
python3 "$here/tools/resolve.py" "$build/uncertain-atan2f-sweeps.txt" \
  "$build/uncertain-atan2f-random.txt" | tee "$logs/resolved.log"
awk '{ sub("max_ulp=", "", $5); if ($5 > 0.503) exit 1 }' "$logs/resolved.log" || {
  echo "error: a resolved atan2f result is more than 0.503 ulp off" >&2
  status=1
}

echo "== mutants: each broken copy must fail the structured sweeps"
mutant() { # <name> <file in src/> <sed expression> <function> <max-ulp>
  local name=$1 file=$2 expression=$3 dir=$build/mutants/$1 mutant_status=0
  mkdir -p "$dir/src"
  cp "$here"/src/*.c "$here"/src/*.h "$dir/src/"
  sed -e "$expression" "$here/src/$file" >"$dir/src/$file"
  if cmp -s "$here/src/$file" "$dir/src/$file"; then
    echo "error: mutant $name: the edit did not change src/$file" >&2
    exit 1
  fi
  host_build "$dir" "$dir/src"
  "$dir/host_pairs" "$4" "$5" "$dir/uncertain.txt" 251 >"$logs/mutant-$name.log" ||
    mutant_status=$?
  if [[ $mutant_status -ne 1 ]]; then
    echo "error: mutant $name was not caught (exit status $mutant_status)" >&2
    exit 1
  fi
  echo "MUTANT name=$name caught"
}
mutant atan2-small-term lf_atan.c 's/p = LF_ATAN_0 - lf_mulhu(z, p);/p = LF_ATAN_0;/' atan2f 0.503
# A subnormal argument normalised with an exponent that is one too small.
mutant atan2-subnormal-exponent lf_atan.c \
  's/^    \*exponent = 1 - (int32_t)shift;$/    *exponent = -(int32_t)shift;/' atan2f 0.503
# atan2f(+-inf, -inf) and atan2f(+-inf, +inf) swapped.
mutant atan2-infinities lf_atan.c \
  's/x_negative ? LF_3PIO4 : LF_PIO4/x_negative ? LF_PIO4 : LF_3PIO4/' atan2f 0.503
mutant fmod-last-step lf_fmod.c 's/^    if (mx >= my) {$/    if (mx > my) {/' fmodf 0
mutant fmod-subnormal-exponent lf_fmod.c \
  's/^        ey = 1 - (int32_t)shift;$/        ey = -(int32_t)shift;/' fmodf 0

if ((status != 0)); then
  echo "error: a check failed; see $logs" >&2
  exit 1
fi
echo "== all pair checks passed; logs in $logs"
