#!/usr/bin/env bash
# Host test of the live cases' quadcopter model (live/QuadModel.cpp).
# Run from anywhere; needs only the host's C++ compiler:
#   ap_hal_baochip/copter/live/test/run.sh
#
#   1. the checks of quad_model_test.cpp
#   2. mutants: copies of the model with one sign or constant changed must
#      fail the checks
#
# Writes only below dabao/build/live-test.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
live=$(cd "$here/.." && pwd)
root=$(cd "$live/../../.." && pwd)
build=$root/dabao/build/live-test
flags=(-std=gnu++17 -O2 -Wall -Wextra -Werror "-I$live")

mkdir -p "$build"

echo "== the model"
c++ "${flags[@]}" "$here/quad_model_test.cpp" "$live/QuadModel.cpp" -o "$build/quad_model_test"
"$build/quad_model_test"

# mutant <name> <text in QuadModel.cpp> <replacement>
mutant() {
  local name=$1 old=$2 new=$3 source text
  source=$build/mutant_$name.cpp
  text=$(<"$live/QuadModel.cpp")
  [[ $text == *"$old"* ]] || {
    echo "error: QuadModel.cpp no longer contains: $old" >&2
    exit 1
  }
  printf '%s\n' "${text/"$old"/"$new"}" >"$source"
  c++ "${flags[@]}" "$here/quad_model_test.cpp" "$source" -o "$build/mutant_$name"
  if "$build/mutant_$name" >"$build/mutant_$name.log"; then
    echo "error: the mutant '$name' passes the checks" >&2
    exit 1
  fi
  echo "mutant $name: fails as it must ($(grep -c '^FAIL' "$build/mutant_$name.log") checks)"
}

echo "== mutants"
mutant roll_sign 'ROLL_SIGN[4] = {-1.0f, 1.0f, 1.0f, -1.0f}' 'ROLL_SIGN[4] = {1.0f, -1.0f, -1.0f, 1.0f}'
mutant pitch_sign 'PITCH_SIGN[4] = {1.0f, -1.0f, 1.0f, -1.0f}' 'PITCH_SIGN[4] = {-1.0f, 1.0f, -1.0f, 1.0f}'
mutant yaw_sign 'YAW_SIGN[4] = {1.0f, 1.0f, -1.0f, -1.0f}' 'YAW_SIGN[4] = {-1.0f, -1.0f, 1.0f, 1.0f}'
mutant no_gravity 'accel[2] += GRAVITY_ACCEL;' ''
mutant no_ground 'if (state.position[2] >= 0.0f) {' 'if (false) {'
mutant armed_ignored 'armed ? commanded_thrust(pwm_us[i]) : 0.0f' \
  '(armed || true) ? commanded_thrust(pwm_us[i]) : 0.0f'
mutant no_step_limit 'if (dt_s > MAX_STEP_S) {' 'if (false) {'
mutant rotation_transposed 'r[row + 1] = y + z * angle[0] - x * angle[2];' \
  'r[row + 1] = y - z * angle[0] + x * angle[2];'
mutant accel_without_thrust 'imu.accel[2] -= thrust_mss;' ''
mutant no_renormalise 'if (state.steps % RENORMALISE_STEPS == 0) {' \
  'if (state.steps % RENORMALISE_STEPS == RENORMALISE_STEPS) {'
echo "live model: host checks and mutants done"
