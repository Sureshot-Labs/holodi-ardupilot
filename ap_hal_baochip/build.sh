#!/usr/bin/env bash
# Build one AP_HAL_Baochip test as a blob for a Dabao, plus its QEMU twin, and
# run the twin as a functional check.
#   build.sh <selftest|loop|rate|drivers|rate-dshot>
#   build.sh copter[-full|-tuned|-nodcm|-ramcode|-ramwide|-ramwide-auto][-fastrate][-prof]
#   build.sh copter-ramwide[-auto|-gcs][-nodcm][-fxcov|-fxmag|-magr1|-fxp][-fastsf][-fastm]
#                        [-micro][-fastrate][-prof]
# Run inside the pinned toolchain shell: nix develop -c ap_hal_baochip/build.sh selftest
#
#   selftest    the HAL's scheduler, clock and locks (tests/selftest.cpp)
#   loop        ArduCopter's 400 Hz loop in HAL threads, EKF3 in the main loop
#   rate        the same with the rate controller in its own thread
#   drivers     the SPI bus and the DShot motor outputs (tests/drivers.cpp)
#   rate-dshot  `rate` with the motor outputs on the DShot driver and the pins
#   copter      the whole ArduCopter vehicle with simulated sensors and ground
#               station (copter/), feature set of a 1 MiB board
#   copter-full the same with ArduPilot's default feature set
#   copter-tuned what research/ahrs-cost.md applies: `copter-ramcode` with the
#               parameters of copter/tuned.parm on top of copter/defaults.parm
#   copter-nodcm `copter` compiled without the DCM estimator that runs beside
#               EKF3 as its fallback (AP_AHRS_DCM_ENABLED=0): an option that
#               research/ahrs-cost.md measures and does not recommend
#   copter-ramcode `copter` with the code of the estimator, the maths library,
#               soft float and libm copied to RAM at start-up and run from
#               there instead of from RRAM
#   copter-ramwide the same with the rest of the main loop's code in RAM too:
#               the recommended baseline (ap_hal_baochip/README.md)
#   copter-ramwide-auto `copter-ramwide` whose simulated ground station
#               uploads a waypoint mission on the ground and switches to Auto
#               instead of Loiter (the stress test's mission)
#   copter-ramwide-gcs `copter-ramwide` for a real ground station: serial0's
#               MAVLink is on UART2 (PB13/PB14, 115200 baud), nothing is
#               scripted, and the simulated world is a closed loop, a
#               quadcopter model driven by the motor outputs (copter/live/,
#               copter/DEMO.md). The run lasts LIVE_SECONDS (default 600) or
#               until the ground station holds RC channel 8 high. The twin's
#               UART is QEMU's serial port: this build runs it for 20 s with
#               nobody on it; copter/live/twin_gcs.py flies twin-live.elf
#
# Options of a copter case, appended to its name in this order
# (research/cpu-optimisations.md measures them on copter-ramwide):
#   -nodcm  compiled with AP_AHRS_DCM_ENABLED=0, as copter-nodcm
#   -fxcov  EKF3's covariance prediction in fixed point: a patched copy of
#           AP_NavEKF3_core.cpp is compiled in place of ArduPilot's file and
#           calls the kernel of experiments/fixedpoint (copter/fxp/)
#   -fxmag  3-axis magnetometer fusion in fixed point, the same way with a
#           copy of AP_NavEKF3_MagFusion.cpp
#   -magr1  3-axis magnetometer fusion as a rank-one update in float
#   -fxp    -fxcov and -fxmag together
#   -fastsf RVfplib's __divsf3 and newlib's sqrtf replaced at link time by the
#           bit-identical, faster routines of experiments/softfloat-fast
#   -fastm  newlib's sinf, cosf, tanf, asinf, acosf, atanf, atan2f and fmodf
#           replaced at link time by the integer routines of
#           experiments/libm-fast (within 0.51 ulp; not bit-identical)
#   -micro  four small items with unchanged results (copter/micro/): AP_Scheduler
#           remembers each task's interval in ticks (a patched copy of
#           AP_Scheduler.cpp), constrain_float compares bit patterns and
#           calc_lowpass_alpha_dt remembers its last results per thread (both
#           wrapped at link time), and the HAL's millis() comes from the count
#           of tick periods
#   -long   the flight goes on in its last mode until 620 s instead of ending
#           at 110 s: ten minutes of flight load for the watchdog's monitor
#           thread (AP_HAL_Baochip/Scheduler.cpp). The twin runs 16,000
#           frames of it unless COPTER_TWIN_FRAMES says otherwise
#   -hang   30 s after the start the main loop and the IO thread deadlock on
#           two locks (copter/SimHang.cpp). The monitor thread must end the
#           run with a system reset: the twin's ends with "MONITOR stuck=main"
#           and "TWIN system_reset", a board's with the board back in boot1
#           and no "HALTEST end"
#   -spin   30 s after the start the main loop suspends the scheduler and
#           spins with interrupts on, so the monitor thread does not run
#           either. The watchdog's first expiry must end the run with a
#           system reset: "TWIN system_reset" without a MONITOR line
#
# A copter case with `-fastrate` appended (copter-fastrate,
# copter-tuned-fastrate) is the same image with the parameters of
# copter/fastrate.parm on top: Copter's own rate thread (FSTRATE_ENABLE) runs
# the rate controller and the motor output once per gyro sample, at 1 kHz.
#
# A copter case with `-prof` appended (copter-prof, copter-tuned-prof) is the
# same vehicle with the port's profiler (port/profile.h): the AHRS and EKF
# libraries are compiled with -finstrument-functions and the tick interrupt
# samples the program counter. Its report has the profile; its CPU figures
# contain the profiler's cost.
#
# COPTER_TWIN_FRAMES=<n> shortens the copter run in the twin to n frames of
# 2.5 ms (default: the whole 110 s flight, about ten minutes).
#
# Like the ArduPilot blobs, the result is flashed at the start of the Xous
# kernel region and run by the bare-metal image (`fcbench rt`).
# Output in dabao/out/ap-hal/<test>/: blob.uf2, twin.log, twin-report.md,
# size.txt; for the copter builds also blob.elf, blob.map and size.md. The
# build fails when the twin does not finish or its report has a failed check.
set -euo pipefail

[[ $# -eq 1 ]] || {
  echo "usage: $0 <selftest|loop|rate|drivers|rate-dshot>" >&2
  echo "       $0 copter[-full|-tuned|-nodcm|-ramcode|-ramwide|-ramwide-auto|-ramwide-gcs][-fastrate][-prof]" >&2
  exit 64
}
test_name=$1
# The case without the suffixes that only copter cases have: the profiler's
# and, before it, the rate thread's.
base_name=${test_name%-prof}
profile=0
[[ $test_name == copter*-prof ]] && profile=1
fast_rate=0
if [[ $base_name == copter*-fastrate ]]; then
  fast_rate=1
  base_name=${base_name%-fastrate}
fi
# The options of a copter case (see above), stripped from the right.
no_dcm=0
fxp_cov=0
fxp_mag=0
fast_softfloat=0
fast_libm=0
micro=0
hang=0
long_run=0
while [[ $base_name == copter-?*-* ]]; do
  case $base_name in
    *-hang) hang=1 ;;
    *-spin) hang=2 ;;
    *-long) long_run=1 ;;
    *-nodcm) no_dcm=1 ;;
    *-fastsf) fast_softfloat=1 ;;
    *-fastm) fast_libm=1 ;;
    *-micro) micro=1 ;;
    *-fxcov) fxp_cov=1 ;;
    *-fxmag) fxp_mag=3 ;;
    *-magr1) fxp_mag=2 ;;
    *-fxp)
      fxp_cov=1
      fxp_mag=3
      ;;
    *) break ;;
  esac
  base_name=${base_name%-*}
done
fixedpoint=$(cd "$(dirname "$0")/../experiments/fixedpoint" && pwd)
# Libraries whose functions the profiler times.
profile_libraries=" AP_AHRS AP_NavEKF3 AP_NavEKF AP_DAL "
# Functions defined in headers (the vector and matrix classes) stay inline
# and untimed: their time counts for the function that uses them.
profile_flags="-finstrument-functions -finstrument-functions-exclude-file-list=.h,cmath"
# Small functions (getters, selectors, checks): timing them would cost more
# than they do. Their time counts for the function that calls them. The
# names are matched as substrings of "Class::function".
profile_exclude=(isnan isinf AP::ahrs AP::dal WriteLogMessage ekf_imu_buffer ekf_ring_buffer
  AP_DAL_ ::get ::_get ::have_ ::set ::use ::healthy ::readyToUse ::readDelta ::correctDelta
  _selection _active_EKF_type configured_ekf_type assume_zero_sideslip airspeed groundspeed
  renorm update_cd_values checkGyroCalStatus updateStateIndexLim fill_scratch_variables
  end_frame backup_attitude checkAttitudeAlignmentStatus update_flags _should_use
  align_inactive_sources detectFlight updateMovementCheck learnInactiveBiases check_matrix
  update_notify update_orientation update_trim update_AOA drift_correction_yaw)
profile_flags+=" -finstrument-functions-exclude-function-list=$(
  IFS=,
  echo "${profile_exclude[*]}"
)"
hal_dir=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$hal_dir/.." && pwd)

# Removes build directories: to the trash where the `trash` command exists.
discard() {
  if command -v trash >/dev/null; then
    trash "$@" 2>/dev/null || true
  else
    rm -rf -- "$@"
  fi
}
dabao_dir=$root/dabao
kernel=$root/third_party/freertos-kernel
kernel_commit=89592801dd8b73329a7583719b7e3567b50910e5 # tag V11.3.3
out_dir=$dabao_dir/out/ap-hal/$test_name
work=$dabao_dir/build/ap-hal/$test_name
# `fcbench rt` only starts blobs whose name begins with "freertos". The blob's
# header holds the first 32 characters of the name.
name=freertos-aphal-$test_name

[[ $(git -C "$kernel" rev-parse HEAD 2>/dev/null) == "$kernel_commit" ]] || {
  echo "error: $kernel is not FreeRTOS-Kernel at $kernel_commit (tag V11.3.3)" >&2
  exit 66
}

# shellcheck source=harness/benches/ardupilot/common/build-lib.sh
source "$root/harness/benches/ardupilot/common/build-lib.sh"
# __FILE__ in assertions: no checkout path in the blob.
rv32_target+=("-ffile-prefix-map=$root=.")

# Same placement as dabao/ardupilot.sh; must match EXTERNAL_BLOB in xous/fcbench.rs.
code_origin=0x600A0000
code_length=0x80000
data_origin=0x61100000
data_length=0x70000
twin_shift=0x20000000
linker=riscv32-none-elf-g++
# shellcheck source=dabao/blob/build-lib.sh
source "$dabao_dir/blob/build-lib.sh"

# The emulated processor runs this many instructions per second of its own
# time: about twice a Baochip, so the twin keeps up with the 400 Hz loop.
twin_ticks_per_second=400000000
twin_samples=2000

mkdir -p "$out_dir" "$work/obj" "$work/rtos"
discard "$work/obj" "$work/rtos"
mkdir -p "$work/obj" "$work/rtos" "$work/gen"

# Extra compiler flags for the libraries named in library_flag_libraries
# (space-separated, with a space at either end), for compile_vehicle.
library_flag_libraries=""
library_flags=""
# Patched copies of ArduPilot sources that a case compiles in place of the
# originals: the kept objects are stale when one of them changes.
patched_sources=()
if ((profile)); then
  library_flag_libraries=$profile_libraries
  library_flags=$profile_flags
fi

# compile_vehicle <object-dir> <sources...> -- <compiler and flags...>: like
# compile, for the 860 files of the whole vehicle. Objects go to
# <object-dir>/<library>/<file>.o, which is what the size report groups by,
# and are kept from one build to the next as long as the compiler's flags and
# the board's headers are the same (ArduPilot's own sources do not change).
compile_vehicle() {
  local objects=$1
  shift
  local sources=()
  while [[ $1 != -- ]]; do
    sources+=("$1")
    shift
  done
  shift
  local stamp
  stamp=$({
    printf '%s\n' "$@" "$library_flag_libraries" "$library_flags"
    cat "$hal_dir"/copter/hwdef.h "$hal_dir"/shim/AP_HAL/board/empty.h "$work"/gen/*.h \
      "$hal_dir"/AP_HAL_Baochip/Semaphores.h "${patched_sources[@]}"
  } | shasum -a 256 | cut -d' ' -f1)
  if [[ ! -f $objects/stamp || $(<"$objects/stamp") != "$stamp" ]]; then
    discard "$objects"
    mkdir -p "$objects"
  fi
  export objects library_flag_libraries library_flags
  # shellcheck disable=SC2016 # the inner script expands its own arguments
  printf '%s\n' "${sources[@]}" |
    xargs -P "$(getconf _NPROCESSORS_ONLN)" -I{} bash -c '
      src=$1; shift
      library=$(basename "$(dirname "$src")")
      object=$objects/$library/$(basename "$src" .cpp).o
      [[ -f $object ]] && exit 0
      mkdir -p "$(dirname "$object")"
      extra=()
      [[ $library_flag_libraries == *" $library "* ]] && read -ra extra <<<"$library_flags"
      "$@" "${extra[@]}" -c "$src" -o "$object.tmp" && mv "$object.tmp" "$object"
    ' _ {} "$@"
  echo "$stamp" >"$objects/stamp"
}

# This board's header shadows the benchmarks' and ArduPilot's.
hal_includes=("-I$hal_dir/shim" "-I$hal_dir" "-I$hal_dir/port" "-I$dabao_dir/freertos"
  "-I$dabao_dir/blob" "-I$kernel/include" "-I$kernel/portable/GCC/RISC-V"
  "-I$kernel/portable/GCC/RISC-V/chip_specific_extensions/RISCV_no_extensions")
# Optional features that the benchmarks switch off, here for every file.
feature_flags=(-DAP_SBUSOUTPUT_ENABLED=0 -DAP_FETTEC_ONEWIRE_ENABLED=0 -DHAL_GYROFFT_ENABLED=0
  -DAP_CUSTOMROTATIONS_ENABLED=0 -DHAL_WITH_EKF_DOUBLE=0)
vehicle_flags=()
link_defines=()
# Linker options of a case, and defines for the port's C file.
link_options=()
port_defines=()
# Switches of the simulated world, ground station and bench (copter/*.cpp):
# they go to our own sources only, so ArduPilot's objects are shared.
sim_defines=()
# Switches of the twin's host model (port/twin_io_host.c).
twin_defines=()
live=0
if [[ $test_name == copter* ]]; then
  # The vehicle's features come from copter/hwdef.h, not from the command
  # line: drop the benchmarks' switches.
  feature_flags=()
  kept=()
  for flag in "${ardupilot_flags[@]}"; do
    case $flag in
      -DHAL_GCS_ENABLED=0 | -DAP_SCRIPTING_ENABLED=0 | -DHAL_LOGGING_ENABLED=0 | \
        -DHAL_WITH_POSTYPE_DOUBLE=0) ;;
      *) kept+=("$flag") ;;
    esac
  done
  ardupilot_flags=("${kept[@]}")
  minimize=1
  live=0
  case_defines=()
  case_parameters=()
  # Input files whose code runs from RAM (blob.ld.in puts it into .data):
  # everything Copter::read_AHRS executes, and the rest of the main loop.
  estimator_code=("*libAP_NavEKF3.a:*" "*libAP_NavEKF.a:*" "*libAP_AHRS.a:*" "*libAP_DAL.a:*"
    "*libAP_Math.a:*" "*softfloat_*.o" "*libm.a:*" "*libgcc.a:*")
  # (The patterns go through the C preprocessor: none may contain "/*".)
  loop_code=("*ap-obj/ArduCopter/?*.o" "*libAC_AttitudeControl.a:*" "*libAC_PID.a:*"
    "*libAP_Motors.a:*" "*libAP_InertialSensor.a:*" "*libFilter.a:*" "*libAC_WPNav.a:*"
    "*libAP_Scheduler.a:*" "*libSRV_Channel.a:*" "*AP_HAL_Baochip_*.o" "*rtos/?*.o" "*libc.a:*")
  ram_code=()
  case $base_name in
    copter) ;;
    copter-full) minimize=0 ;;
    copter-nodcm) case_defines=(-DAP_AHRS_DCM_ENABLED=0) ;;
    copter-ramcode) ram_code=("${estimator_code[@]}") ;;
    copter-ramwide) ram_code=("${estimator_code[@]}" "${loop_code[@]}") ;;
    copter-ramwide-auto)
      ram_code=("${estimator_code[@]}" "${loop_code[@]}")
      sim_defines=(-DBAOCHIP_SIM_AUTO=1)
      ;;
    copter-ramwide-gcs)
      live=1
      # The world model runs in the timer thread: its code is in RAM too.
      ram_code=("${estimator_code[@]}" "${loop_code[@]}" "*live_QuadModel.o" "*live_LiveWorld.o")
      [[ ${LIVE_SECONDS:-600} =~ ^[1-9][0-9]*$ ]] || {
        echo "error: LIVE_SECONDS must be a positive number of seconds" >&2
        exit 64
      }
      sim_defines=("-DBAOCHIP_LIVE_SECONDS=${LIVE_SECONDS:-600}")
      twin_defines=(-DTWIN_UART_STDIO)
      ;;
    copter-tuned)
      ram_code=("${estimator_code[@]}")
      case_parameters=("$hal_dir/copter/tuned.parm")
      ;;
    *)
      echo "error: unknown test '$test_name'" >&2
      exit 64
      ;;
  esac
  if ((fast_rate)); then
    case_parameters+=("$hal_dir/copter/fastrate.parm")
  fi
  if ((no_dcm)); then
    case_defines+=(-DAP_AHRS_DCM_ENABLED=0)
  fi
  if ((fxp_cov || fxp_mag)); then
    # The patched copies include ArduPilot's headers of their own directory
    # and the experiment's hook headers.
    case_defines+=("-iquote$ardupilot/libraries/AP_NavEKF3" "-I$fixedpoint/src")
    sim_defines+=(-DBAOCHIP_FXP=1 "-DBAOCHIP_FXP_COV=$fxp_cov" "-DBAOCHIP_FXP_MAG=$fxp_mag")
    if [[ ${#ram_code[@]} -gt 0 ]]; then
      ram_code+=("*fxpk_*.o" "*fxp_fxp_vehicle.o")
    fi
  fi
  ((hang)) && sim_defines+=("-DBAOCHIP_SIM_HANG=$hang")
  ((long_run)) && sim_defines+=(-DBAOCHIP_SIM_LONG_S=620)
  if ((micro)); then
    # The patched copy of AP_Scheduler.cpp includes the headers of ArduPilot's
    # directory; the HAL's clock (system.cpp, baochip_port.c) gets its switch.
    case_defines+=("-iquote$ardupilot/libraries/AP_Scheduler")
    sim_defines+=(-DPORT_MILLIS_FROM_TICKS=1)
    port_defines+=(-DPORT_MILLIS_FROM_TICKS=1)
    # Calls of the two AP_Math functions go to copter/micro/micro_math.cpp,
    # which reaches ArduPilot's own under __real_<name>.
    link_options+=("-Wl,--wrap=_Z20constrain_value_lineIfET_S0_S0_S0_m"
      "-Wl,--wrap=_Z21calc_lowpass_alpha_dtff")
    if [[ ${#ram_code[@]} -gt 0 ]]; then
      ram_code+=("*micro_micro_math.o")
    fi
  fi
  # What waf passes for a vehicle build, and the board's switches:
  # FORCE_APJ_DEFAULT_PARAMETERS reserves the embedded parameter defaults,
  # _GNU_SOURCE makes newlib declare memmem (u-blox driver).
  vehicle_flags=("-I$work/gen" "-I$ardupilot/ArduCopter" "-I$hal_dir/copter" "-I$hal_dir/tests"
    -DBAOCHIP_COPTER=1 "-DBAOCHIP_COPTER_MINIMIZE=$minimize"
    "-DAP_BUILD_TARGET_NAME=\"ArduCopter\"" -DFRAME_CONFIG=MULTICOPTER_FRAME
    -DFORCE_APJ_DEFAULT_PARAMETERS=1 -D_GNU_SOURCE "${case_defines[@]}")
  if [[ ${#ram_code[@]} -gt 0 ]]; then
    link_defines=("-DRAM_CODE=${ram_code[*]}")
  fi
fi
ap_flags=("${rv32_target[@]}" "${hal_includes[@]}" "${ardupilot_flags[@]}" "${feature_flags[@]}"
  "${vehicle_flags[@]}")
# Our own sources: ArduPilot's flags without its "no warnings" switch.
# ArduPilot's headers are not warning-free, so they count as system headers.
own_flags=()
for flag in "${ap_flags[@]}"; do
  case $flag in
    -w) ;;
    "-I$ardupilot/"* | "-I$generated") own_flags+=(-isystem "${flag#-I}") ;;
    *) own_flags+=("$flag") ;;
  esac
done
own_flags+=(-Wall -Wextra -Werror "${sim_defines[@]}")
profile_defines=()
if ((profile)); then
  profile_defines=(-DPORT_PROFILE=1)
  own_flags+=(-DPORT_PROFILE=1)
fi

# ArduPilot libraries, as the benchmarks select them. EKF3 and the data
# abstraction layer that feeds it are built as a Replay build, everything else
# as ArduCopter.
copter_files=()
replay_files=()
own_files=("$hal_dir"/AP_HAL_Baochip/*.cpp)
own_replay_files=()
# The benchmarks' flight generator (scenario.cpp) is part of the test.
with_scenario=0
configure imu
base_files=("${files[@]}")
# Device classes that are still AP_HAL_Empty's, and the generic front ends.
empty_hal=("$ardupilot"/libraries/AP_HAL_Empty/{AnalogIn,GPIO,RCInput,Storage,Semaphores}.cpp
  "$ardupilot"/libraries/AP_HAL/{UARTDriver,Storage,Device,Util}.cpp)
case $test_name in
  selftest)
    own_files+=("$hal_dir/tests/selftest.cpp")
    # Only what every benchmark needs: maths, parameters, HAL helpers.
    for file in "${base_files[@]}"; do
      case $file in
        */AP_InertialSensor/* | */Filter/* | */AP_AccelCal/* | */AP_HAL/Device.cpp) ;;
        *) copter_files+=("$file") ;;
      esac
    done
    ;;
  loop | rate | rate-dshot | drivers)
    copter_files=("${base_files[@]}")
    configure control
    copter_files+=("${files[@]}")
    configure ekf3
    for file in "${files[@]}"; do
      case $file in
        */AP_NavEKF3/* | */AP_NavEKF/* | */AP_DAL/* | */AP_Declination/* | */AP_RTC/*)
          replay_files+=("$file")
          ;;
      esac
    done
    own_files+=("$hal_dir/tests/stubs.cpp")
    own_replay_files=("$hal_dir/tests/ekf.cpp")
    with_scenario=1
    case $test_name in
      drivers) own_files+=("$hal_dir/tests/drivers.cpp") ;;
      *)
        own_files+=("$hal_dir/tests/vehicle.cpp")
        # the whole flight, as on the board
        twin_samples=100000
        ;;
    esac
    [[ $test_name == rate* ]] && own_flags+=(-DRATE_THREAD=1)
    [[ $test_name == rate-dshot ]] && own_flags+=(-DREAL_RCOUT=1)
    ;;
  copter*)
    # Everything waf builds for ArduCopter: the vehicle, the libraries common
    # to all vehicles and Copter's own (ArduCopter/wscript), minus the HAL
    # stand-in that copter_files gets below.
    mapfile -t libraries < <(sed -n "/^COMMON_VEHICLE_DEPENDENT_LIBRARIES/,/^]/p" \
      "$ardupilot/Tools/ardupilotwaf/ardupilotwaf.py" | sed -n "s/^ *'\(.*\)',*/\1/p")
    libraries+=(AC_AttitudeControl AC_InputManager AC_PrecLand AC_Sprayer AC_Autorotation
      AC_WPNav AP_Camera AP_IRLock AP_Motors AP_Avoidance AP_AdvancedFailsafe AP_SmartRTL
      AP_WheelEncoder AP_Winch AP_LTM_Telem AP_Devo_Telem AC_AutoTune AP_KDECAN
      AP_SurfaceDistance AP_CANManager AP_PiccoloCAN)
    copter_files=("$ardupilot"/ArduCopter/*.cpp "$ardupilot"/libraries/AP_HAL/utility/*.cpp)
    for library in "${libraries[@]}"; do
      [[ $library == AP_HAL_Empty ]] && continue
      for file in "$ardupilot/libraries/$library"/*.cpp; do
        [[ -f $file ]] && copter_files+=("$file")
      done
    done
    own_files+=("$hal_dir"/copter/*.cpp)
    if ((live)); then
      # No script: the live thread, world and ports stand in for the bench,
      # the simulated ground station and its ports.
      kept=()
      for file in "${own_files[@]}"; do
        case $file in
          */copter/Bench.cpp | */copter/SimGCS.cpp | */copter/SimPorts.cpp) ;;
          *) kept+=("$file") ;;
        esac
      done
      own_files=("${kept[@]}" "$hal_dir"/copter/live/*.cpp)
    fi
    if ((fxp_cov || fxp_mag)); then
      # Patched copies of the two EKF3 files, generated from ArduPilot's
      # sources (which stay as they are) and compiled in their place.
      ekf3_dir=$ardupilot/libraries/AP_NavEKF3
      patched=$work/gen-fxp/AP_NavEKF3
      mkdir -p "$patched"
      python3 "$fixedpoint/tools/gen_kernel.py" "$ekf3_dir/AP_NavEKF3_core.cpp" "$work/gen-fxp"
      python3 "$fixedpoint/tools/gen_magfusion.py" "$ekf3_dir/AP_NavEKF3_MagFusion.cpp" \
        "$ekf3_dir/AP_NavEKF3_core.cpp" "$work/gen-fxp"
      replaced=()
      ((fxp_cov)) && replaced+=(AP_NavEKF3_core.cpp)
      ((fxp_mag)) && replaced+=(AP_NavEKF3_MagFusion.cpp)
      cp "$work/gen-fxp/AP_NavEKF3_core.cpp" "$patched/AP_NavEKF3_core.cpp"
      cp "$work/gen-fxp/MagFusion_hooked.cpp" "$patched/AP_NavEKF3_MagFusion.cpp"
      kept=()
      for file in "${copter_files[@]}"; do
        [[ " ${replaced[*]} " == *" ${file#"$ekf3_dir/"} "* ]] || kept+=("$file")
      done
      copter_files=("${kept[@]}")
      for file in "${replaced[@]}"; do
        copter_files+=("$patched/$file")
        patched_sources+=("$patched/$file")
      done
      own_files+=("$hal_dir/copter/fxp/fxp_vehicle.cpp")
    fi
    if ((micro)); then
      # A patched copy of AP_Scheduler.cpp, generated from ArduPilot's source
      # (which stays as it is) and compiled in its place.
      scheduler_source=$ardupilot/libraries/AP_Scheduler/AP_Scheduler.cpp
      micro_scheduler=$work/gen-micro/AP_Scheduler/AP_Scheduler.cpp
      python3 "$hal_dir/copter/micro/gen_micro.py" scheduler "$scheduler_source" \
        "$micro_scheduler"
      kept=()
      for file in "${copter_files[@]}"; do
        [[ $file == "$scheduler_source" ]] || kept+=("$file")
      done
      copter_files=("${kept[@]}" "$micro_scheduler")
      patched_sources+=("$micro_scheduler")
      own_files+=("$hal_dir/copter/micro/micro_math.cpp")
    fi
    with_scenario=1
    # The image no longer fits the slot of the small tests: code up to the
    # end of RRAM storage (0x603DA000), data up to 128 KiB below the top of
    # RAM, where the host's stack is.
    code_length=0x33A000
    data_length=0xE0000
    twin_samples=${COPTER_TWIN_FRAMES:-100000}
    ((long_run)) && twin_samples=${COPTER_TWIN_FRAMES:-16000}
    ((live)) && twin_samples=${COPTER_TWIN_FRAMES:-8000}
    # ArduPilot's hwdef include files, as preprocessor lines.
    for include in minimize_common minimize_fpv_osd; do
      sed -E -n -e 's/[[:space:]]+#.*$//' -e 's/^define[[:space:]]+/#define /p' \
        -e 's/^undef[[:space:]]+/#undef /p' \
        "$ardupilot/libraries/AP_HAL_ChibiOS/hwdef/include/$include.inc"
    done >"$work/gen/hwdef_minimize.h"
    # waf generates the MAVLink headers below libraries/GCS_MAVLink; three
    # gimbal drivers include them by that path.
    mkdir -p "$work/gen/GCS_MAVLink"
    ln -sfn "$generated/include" "$work/gen/GCS_MAVLink/include"
    # waf writes this from git; ArduCopter/version.h includes it.
    ardupilot_commit=$(git -C "$ardupilot" rev-parse --short=8 HEAD)
    cat >"$work/gen/ap_version.h" <<VERSION
#define GIT_VERSION "$ardupilot_commit"
#define GIT_VERSION_EXTENDED "$ardupilot_commit"
#define GIT_VERSION_INT 0x$ardupilot_commit
#define AP_BUILD_ROOT "third_party/ardupilot"
VERSION
    ;;
  *)
    echo "error: unknown test '$test_name'" >&2
    exit 64
    ;;
esac
mapfile -t copter_files < <(printf '%s\n' "${copter_files[@]}" "${empty_hal[@]}" | sort -u)

if [[ $test_name == copter* ]]; then
  compile_vehicle "$work/ap-obj" "${copter_files[@]}" -- riscv32-none-elf-g++ "${ap_flags[@]}" \
    -DAPM_BUILD_DIRECTORY=APM_BUILD_ArduCopter -fsingle-precision-constant
else
  compile "$work/obj" "${copter_files[@]}" -- riscv32-none-elf-g++ "${ap_flags[@]}" \
    -DAPM_BUILD_DIRECTORY=APM_BUILD_ArduCopter -fsingle-precision-constant
fi
if [[ ${#replay_files[@]} -gt 0 ]]; then
  compile "$work/obj" "${replay_files[@]}" -- riscv32-none-elf-g++ "${ap_flags[@]}" \
    -DAPM_BUILD_DIRECTORY=APM_BUILD_Replay -fsingle-precision-constant
fi
compile "$work/obj" "${own_files[@]}" -- riscv32-none-elf-g++ "${own_flags[@]}" \
  -DAPM_BUILD_DIRECTORY=APM_BUILD_ArduCopter
if [[ ${#own_replay_files[@]} -gt 0 ]]; then
  compile "$work/obj" "${own_replay_files[@]}" -- riscv32-none-elf-g++ "${own_flags[@]}" \
    -DAPM_BUILD_DIRECTORY=APM_BUILD_Replay
fi
if ((fxp_cov || fxp_mag)); then
  # The kernels, with the flags of experiments/fixedpoint/run.sh; the
  # extracted original (the fixed-point kernel's fallback, and what -magr1 and
  # -fxmag leave to it) with ArduPilot's.
  kernel_flags=("${rv32_target[@]}" -fno-exceptions -fno-rtti -fno-threadsafe-statics
    -ffunction-sections -fdata-sections -Wall -Wextra -Werror "-I$fixedpoint/src")
  for fxp_source in kernel_fixed mag_fixed mag_restruct; do
    riscv32-none-elf-g++ "${kernel_flags[@]}" -std=gnu++17 "-I$harness_dir/include" \
      -c "$fixedpoint/src/$fxp_source.cpp" -o "$work/obj/fxpk_$fxp_source.o"
  done
  riscv32-none-elf-g++ "${kernel_flags[@]}" -std=gnu++11 -fsingle-precision-constant \
    "-I$work/gen-fxp" -c "$fixedpoint/src/mag_orig.cpp" -o "$work/obj/fxpk_mag_orig.o"
fi
if ((with_scenario)); then
  # The benchmarks' flight generator, built as the benchmarks build it: real
  # doubles, and with warnings off (it has some under -Wall).
  compile "$work/obj" "$bench_root/common/scenario.cpp" -- riscv32-none-elf-g++ "${ap_flags[@]}" \
    -DAPM_BUILD_DIRECTORY=APM_BUILD_Replay
fi

c_flags=("${rv32_target[@]}" -std=gnu11 -Wall -Wextra -Werror -ffunction-sections -fdata-sections)
# The platform leaves its entry point and exit() to baochip_port.c.
riscv32-none-elf-gcc "${c_flags[@]}" -I "$harness_dir/include" -I "$dabao_dir/blob" \
  "-DBLOB_NAME=\"${name:0:32}\"" -DBLOB_INTERRUPTIBLE -Dblob_main=platform_blob_main \
  -Dexit=platform_exit -c "$dabao_dir/blob/platform_blob.c" -o "$work/obj/blob_platform_blob.o"
# PERFORMANCE=1 selects RVfplib's fast variants, as in the harness builds.
for source in "${RVFPLIB_SRC:?run inside nix develop}"/src/asm/ieee754/*.S; do
  ((fast_softfloat)) && [[ $(basename "$source") == __divsf3.S ]] && continue
  riscv32-none-elf-gcc "${rv32_target[@]}" -DPERFORMANCE=1 -c "$source" \
    -o "$work/obj/softfloat_$(basename "$source" .S).o"
done
if ((fast_softfloat)); then
  fast_dir=$root/experiments/softfloat-fast/src
  for routine in divsf3 sqrtf; do
    riscv32-none-elf-gcc "${rv32_target[@]}" -ffunction-sections -fdata-sections -fno-builtin \
      -Wall -Wextra -Werror "-I$fast_dir" -c "$fast_dir/${routine}_fast.c" \
      -o "$work/obj/softfloat_fast_$routine.o"
  done
fi
if ((fast_libm)); then
  fast_dir=$root/experiments/libm-fast/src
  for routine in trig asin atan fmod; do
    riscv32-none-elf-gcc "${rv32_target[@]}" -ffunction-sections -fdata-sections -fno-builtin \
      -Wall -Wextra -Werror "-I$fast_dir" -c "$fast_dir/lf_$routine.c" \
      -o "$work/obj/softfloat_libm_$routine.o"
  done
fi
for source in "$kernel"/{tasks,list,queue}.c "$kernel/portable/GCC/RISC-V/port.c" \
  "$kernel/portable/GCC/RISC-V/portASM.S" "$kernel/portable/MemMang/heap_3.c"; do
  riscv32-none-elf-gcc "${c_flags[@]}" "${hal_includes[@]}" "${profile_defines[@]}" -c "$source" \
    -o "$work/rtos/kernel_$(basename "${source%.*}").o"
done
riscv32-none-elf-gcc "${c_flags[@]}" "${hal_includes[@]}" "${profile_defines[@]}" \
  "${port_defines[@]}" -c "$hal_dir/port/baochip_port.c" -o "$work/rtos/baochip_port.o"
if ((profile)); then
  riscv32-none-elf-gcc "${c_flags[@]}" "${hal_includes[@]}" "${profile_defines[@]}" \
    -c "$hal_dir/port/profile.c" -o "$work/rtos/profile.o"
fi
objects=("$work"/obj/*.o "$work"/rtos/*.o "$dabao_dir/blob/blob_crt.S")
if [[ $test_name == copter* ]]; then
  # As waf links a vehicle: its own objects, and each library as a static
  # library from which the linker takes what is referenced.
  discard "$work/lib"
  mkdir -p "$work/lib"
  objects+=("$work"/ap-obj/ArduCopter/*.o "-Wl,--start-group")
  for library in "$work"/ap-obj/*/; do
    library=$(basename "$library")
    [[ $library == ArduCopter ]] && continue
    riscv32-none-elf-ar rcs "$work/lib/lib$library.a" "$work/ap-obj/$library"/*.o
    objects+=("$work/lib/lib$library.a")
  done
  objects+=("-Wl,--end-group")
fi

# build_twin_io_host <frames of the run> <object>
build_twin_io_host() {
  riscv32-none-elf-gcc -march=rv32imac_zicsr -mabi=ilp32 -O2 -ffreestanding -Wall -Wextra \
    -Werror -I "$dabao_dir/blob" -I "$dabao_dir/freertos" -I "$hal_dir/port" -DTWIN_EKF_PASSES=1 \
    "-DTICKS_PER_SECOND=${twin_ticks_per_second}u" "-DSAMPLES_PER_RUN=${1}u" \
    "${twin_defines[@]}" -c "$hal_dir/port/twin_io_host.c" -o "$2"
  riscv32-none-elf-objcopy --prefix-alloc-sections=.twin "$2"
}
build_twin_io_host "$twin_samples" "$work/twin_rt_host.o"
riscv32-none-elf-gcc -march=rv32imac_zicsr -mabi=ilp32 -c "$dabao_dir/twin/twin_crt.S" \
  -o "$work/twin_crt.o"

board=$work/blob.elf
twin=$work/twin.elf
link_blob "$board" "$code_origin" "$data_origin" blob_entry "${link_defines[@]}" \
  "${link_options[@]}"
link_blob "$twin" "$(printf '0x%X' $((code_origin + twin_shift)))" \
  "$(printf '0x%X' $((data_origin + twin_shift)))" _start \
  -DTWIN "${link_defines[@]}" "${link_options[@]}" "$work/twin_crt.o" "$work/twin_rt_host.o"
cmp <(mnemonics "$board") <(mnemonics "$twin") || {
  echo "error: board blob and twin differ in their instructions" >&2
  exit 1
}
twins=("$twin")
if ((live)); then
  # A second twin that runs as long as a board does (the host passes 100,000
  # samples), for a ground station on QEMU's serial port.
  build_twin_io_host 100000 "$work/twin_live_host.o"
  link_blob "$work/twin-live.elf" "$(printf '0x%X' $((code_origin + twin_shift)))" \
    "$(printf '0x%X' $((data_origin + twin_shift)))" _start \
    -DTWIN "${link_defines[@]}" "${link_options[@]}" "$work/twin_crt.o" "$work/twin_live_host.o"
  twins+=("$work/twin-live.elf")
fi
if [[ $test_name == copter* ]]; then
  parameters=$work/defaults.parm
  cat "$hal_dir/copter/defaults.parm" "${case_parameters[@]}" >"$parameters"
  python3 "$hal_dir/copter/embed_defaults.py" "$parameters" "$board" "${twins[@]}"
fi
riscv32-none-elf-objcopy -O binary "$board" "$work/blob.bin"
python3 "$dabao_dir/host/uf2.py" "$work/blob.bin" "$code_origin" "$out_dir/blob.uf2"
{
  echo "# riscv32-none-elf-size, in bytes: the HAL, FreeRTOS and its port"
  riscv32-none-elf-size "$work"/obj/AP_HAL_Baochip_*.o "$work"/rtos/*.o
  echo "# the whole blob"
  riscv32-none-elf-size "$board"
} >"$out_dir/size.txt"
if [[ $test_name == copter* ]]; then
  cp "$board" "$out_dir/blob.elf"
  cp "$work/blob.map" "$out_dir/blob.map"
  cp "$work/blob.bin" "$out_dir/blob.bin"
  cp "$parameters" "$out_dir/defaults.parm"
  ((live)) && cp "$work/twin-live.elf" "$out_dir/twin-live.elf"
  # For the reports, which run outside the toolchain shell: every function's
  # address and size.
  riscv32-none-elf-nm -n -S -C --defined-only "$board" >"$out_dir/symbols.txt"
  python3 "$hal_dir/copter/size_report.py" "$out_dir/blob.map" "$work/blob.bin" \
    --title "$name" >"$out_dir/size.md"
  python3 "$hal_dir/copter/features.py" "$ardupilot" "$hal_dir/copter/hwdef.h" \
    "$work/gen/hwdef_minimize.h" "$minimize" >"$out_dir/features.md"
fi

if ((hang)); then
  # A system reset must end this run (status 8, twin_io_host.c): the monitor
  # thread's for the deadlock, the watchdog interrupt's for the spin.
  twin_status=0
  run_twin "$twin" "$out_dir/twin.log" || twin_status=$?
  monitor_lines=$(grep -c '^MONITOR stuck=main .* system_reset$' "$out_dir/twin.log" || true)
  if ((twin_status != 8)) || ! grep -q '^TWIN system_reset$' "$out_dir/twin.log" ||
    ((monitor_lines != (hang == 1 ? 1 : 0))); then
    echo "error: the twin's hang did not end in the expected system reset; see $out_dir/twin.log" >&2
    tail -5 "$out_dir/twin.log" >&2
    exit 1
  fi
  echo "$name: $(wc -c <"$work/blob.bin" | tr -d ' ') bytes, twin ended by a system reset"
  echo "blob: $out_dir/blob.uf2"
  exit 0
fi
run_twin "$twin" "$out_dir/twin.log"
grep -q '^HALTEST end$' "$out_dir/twin.log" || {
  echo "error: the twin did not finish; see $out_dir/twin.log" >&2
  tail -5 "$out_dir/twin.log" >&2
  exit 1
}
if ((live)); then
  # Nobody is on the twin's serial port in this run: the vehicle must start,
  # stay disarmed and send MAVLink (its heartbeat) on UART2.
  grep -q '^~U ' "$out_dir/twin.log" || {
    echo "error: the twin sent nothing on UART2; see $out_dir/twin.log" >&2
    exit 1
  }
  python3 "$hal_dir/copter/live/live_report.py" "$out_dir" --log twin.log \
    >"$out_dir/twin-report.md"
elif [[ $test_name == copter* ]]; then
  python3 "$hal_dir/copter/copter_report.py" "$out_dir" --log twin.log >"$out_dir/twin-report.md"
else
  python3 "$hal_dir/tests/report.py" "$out_dir" --log twin.log >"$out_dir/twin-report.md"
fi
# The checks of the report hold in the twin too (its times mean nothing).
if grep -E '^(- FAIL|PROBLEM)' "$out_dir/twin-report.md" >&2; then
  echo "error: the twin's run fails checks; see $out_dir/twin-report.md" >&2
  exit 1
fi
echo "$name: $(wc -c <"$work/blob.bin" | tr -d ' ') bytes, twin finished"
echo "blob: $out_dir/blob.uf2"
