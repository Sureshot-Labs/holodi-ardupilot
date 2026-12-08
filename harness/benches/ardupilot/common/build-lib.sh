# Shared by harness/benches/ardupilot/run.sh and dabao/ardupilot.sh: where
# ArduPilot is, how its sources are compiled, and which of them each
# benchmark needs. Source this file; it defines
#   bench_root harness_dir ardupilot
#   configure <bench>                      sets build_type, bench_flags, files
#   compile_bench <bench> <objects> <ekf_double>   compiles everything to objects
# shellcheck shell=bash

bench_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
harness_dir=$(cd "$bench_root/../.." && pwd)
ardupilot=$(cd "$harness_dir/.." && pwd)/third_party/ardupilot
ap_build_dir=$harness_dir/build/ardupilot
generated=$ap_build_dir/generated

[[ -d $ardupilot/libraries/AP_NavEKF3 ]] || {
  echo "error: ArduPilot sources not found at $ardupilot" >&2
  exit 66
}
mkdir -p "$ap_build_dir"

# MAVLink headers: ArduPilot's headers include them even with the ground
# station link compiled out.
if [[ ! -f $generated/include/mavlink/v2.0/all/version.h ]]; then
  mkdir -p "$generated/include/mavlink/v2.0"
  (cd "$ardupilot/modules/mavlink" &&
    PYTHONPATH=$PWD python3 -m pymavlink.tools.mavgen --lang C --wire-protocol 2.0 \
      -o "$generated/include/mavlink/v2.0" message_definitions/v1.0/all.xml >/dev/null)
fi

# Flags of ArduPilot's own build (Tools/ardupilotwaf/boards.py), without
# warnings. Ground station link, logging and scripting are compiled out.
ardupilot_flags=(
  -std=gnu++11 -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit
  -fsigned-char -w
  -ffunction-sections -fdata-sections -Wno-trigraphs
  "-I$bench_root/common/shim" "-I$ardupilot/libraries" "-I$ardupilot/libraries/AP_Common/missing"
  "-I$generated" "-I$harness_dir/include"
  "-I$bench_root/common"
  -DCONFIG_HAL_BOARD=HAL_BOARD_EMPTY
  -D__AP_LINE__=__LINE__ -DARDUPILOT_BUILD
  -DHAL_GCS_ENABLED=0 -DAP_SCRIPTING_ENABLED=0 -DHAL_LOGGING_ENABLED=0
  -DHAL_WITH_POSTYPE_DOUBLE=0
  -DHAVE_CMATH_ISFINITE -DHAVE_CMATH_ISINF -DHAVE_CMATH_ISNAN
  -DNEED_CMATH_ISFINITE_STD_NAMESPACE -DNEED_CMATH_ISINF_STD_NAMESPACE
  -DNEED_CMATH_ISNAN_STD_NAMESPACE
)

# Sets build_type, bench_flags, libraries and files for one benchmark.
configure() {
  local bench=$1
  # ArduPilot sources every benchmark needs: maths, parameters, HAL helpers.
  libraries=(AP_Math AP_Common AP_InternalError AP_Param)
  bench_flags=()
  files=("$ardupilot"/libraries/AP_HAL/{HAL,Util,Semaphores,Scheduler}.cpp
    "$ardupilot"/libraries/AP_HAL/utility/{RingBuffer,BetterStream,print_vprintf,ftoa_engine,utoa_invert}.cpp
    "$ardupilot/libraries/StorageManager/StorageManager.cpp")
  case $bench in
    ekf3)
      # Replay build: EKF3 is fed through the data abstraction layer, with
      # Copter parameter defaults (the set of AP_DAL's standalone example).
      build_type=APM_BUILD_Replay
      libraries+=(AP_NavEKF3 AP_NavEKF AP_DAL AP_Declination AP_RTC)
      ;;
    control)
      build_type=APM_BUILD_ArduCopter
      libraries+=(AC_AttitudeControl AC_PID AP_Motors SRV_Channel Filter)
      files+=("$ardupilot"/libraries/AP_AHRS/{AP_AHRS,AP_AHRS_Backend,AP_AHRS_View}.cpp
        "$ardupilot/libraries/AP_Scheduler/PerfInfo.cpp")
      # Serial ESC and S.Bus output drivers, off as on boards without them.
      bench_flags=(-DAP_SBUSOUTPUT_ENABLED=0 -DAP_FETTEC_ONEWIRE_ENABLED=0)
      ;;
    imu)
      build_type=APM_BUILD_ArduCopter
      libraries+=(AP_InertialSensor Filter)
      files+=("$ardupilot/libraries/AP_HAL/Device.cpp"
        "$ardupilot/libraries/AP_AccelCal/AccelCalibrator.cpp")
      # Gyro FFT and user-defined sensor rotations: optional features, off.
      bench_flags=(-DHAL_GYROFFT_ENABLED=0 -DAP_CUSTOMROTATIONS_ENABLED=0)
      ;;
    *)
      echo "error: unknown benchmark '$bench' (ekf3, control, imu)" >&2
      exit 64
      ;;
  esac
  for library in "${libraries[@]}"; do
    files+=("$ardupilot/libraries/$library"/*.cpp)
  done
}

# compile <object-dir> <sources...> -- <compiler and flags...>: every source
# to an object, in parallel.
compile() {
  local objects=$1
  shift
  local sources=()
  while [[ $1 != -- ]]; do
    sources+=("$1")
    shift
  done
  shift
  mkdir -p "$objects"
  # shellcheck disable=SC2016 # the inner script expands its own arguments
  printf '%s\n' "${sources[@]}" |
    xargs -P "$(getconf _NPROCESSORS_ONLN)" -I{} bash -c '
      src=$1; objects=$2; shift 2
      name=$(basename "$(dirname "$src")")_$(basename "$src" .cpp)
      "$@" -c "$src" -o "$objects/$name.o"
    ' _ {} "$objects" "$@"
}

rv32_target=(-march=rv32imac_zicsr -mabi=ilp32 -O2 -g)

# Compiles the ArduPilot sources of the configured benchmark and the
# benchmark's own sources into <objects>.
compile_bench() { # <bench> <objects> <ekf_double>
  local bench=$1 objects=$2 ekf_double=$3
  local flags=("${rv32_target[@]}" "${ardupilot_flags[@]}" "-DAPM_BUILD_DIRECTORY=$build_type"
    "-DHAL_WITH_EKF_DOUBLE=$ekf_double" "${bench_flags[@]}")
  # ArduPilot is written for single-precision literals; the benchmark's own
  # sources (scenario generator) need real doubles.
  compile "$objects" "${files[@]}" -- riscv32-none-elf-g++ "${flags[@]}" \
    -fsingle-precision-constant
  compile "$objects" "$bench_root/common"/*.cpp "$bench_root/$bench"/*.cpp -- \
    riscv32-none-elf-g++ "${flags[@]}" -Wall -Wextra
}
