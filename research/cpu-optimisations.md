# CPU optimisations for ArduCopter on the Baochip-1x: towards 30% idle in Loiter

Date: 2026-11-26. Software: ArduCopter 4.7.2 on `ap_hal_baochip`, the whole vehicle against
simulated sensors (`ap_hal_baochip/README.md`). Baseline: `copter-ramwide`, measured on a
Dabao on 2026-11-13: idle 40.5 / 30.1 / 19.0% (ground / Stabilize / Loiter), main loop
400 / 376 / 371 Hz, attitude within 0.6 degrees of the true flight. Goal: more than 30% idle
in Loiter with the main loop at 400 Hz and no loss of attitude accuracy.

Every number says where it comes from:

- **board**: measured on one Dabao on 2026-11-26, one run per case, all thirteen in one
  session (`ap_hal_baochip/copter/cpu_series.sh`). The flight is the scripted 110 s flight
  with simulated sensors on the real chip (`ap_hal_baochip/copter/what_is_simulated.md`).
  Two runs of one image differ by 0.1 point of idle (the baseline of 2026-11-13 against
  today's).
- **twin, exact**: instruction counts from the QEMU twin, which executes the same machine
  code as the board. They say nothing about time.
- **estimate**: derived from the two above. Marked.

## Decision (2026-11-26)

The integer libm (`-fastm`) was accepted after its acceptance checks passed (section 9).
The recommended configuration is **`copter-ramwide-fxp-fastsf-fastm-micro`**: board,
58.5 / 53.6 / 44.9% idle (ground / Stabilize / Loiter), main loop 400 / 398 / 398 Hz.
Conditions that go with the decision:

- `-fastm` stays a build option, so a flight with real sensors can be compared with and
  without it.
- The sources in `experiments/libm-fast/src` are frozen; any change to them must pass
  `run.sh exhaustive`, `pairs.sh` and the on-chip hash (`board/`) again.
- Not covered by anything measured so far: closed-loop flight and real sensors.

## 1. Summary

1. **The target is met on the board.** With three optimisations that remove no function of
   the vehicle (`copter-ramwide-fxp-fastsf-fastm`), idle is **54.6 / 49.9 / 40.6%** (ground /
   Stabilize / Loiter) against 40.4 / 30.1 / 19.1% for the baseline, the main loop runs at
   400 / 398 / 398 Hz against 400 / 376 / 370, and the 99th percentile of the loop period in
   Loiter falls from 8.1 to 3.6 ms. Attitude and position are as close to the true flight as
   the baseline's: over every telemetry message of the flight, roll and pitch within
   0.2 degrees, yaw within 0.9 degrees (RMS 0.4), position within 0.3 m (board, section 9;
   the smaller figures of section 2 come from ten samples per flight and understate the
   yaw maximum for every build, the baseline included).
   With the small items of section 8 on top (`-micro`): 58.5 / 53.6 / 44.9% (board).
2. The three, each measured alone on the board (idle in Loiter, baseline 19.1%):
   - both fixed-point EKF3 kernels (`-fxp`): 22.1%, and the loop goes from 370 to 394 Hz;
   - bit-identical faster `__divsf3` and `sqrtf` (`-fastsf`): 26.1%;
   - integer `sinf`, `cosf`, `tanf`, `asinf`, `acosf`, `atanf`, `atan2f`, `fmodf` within
     0.51 ulp (`-fastm`): 29.6%.
   Under the stress test's full load (second IMU, notch, fast logging, full telemetry,
   10 Hz GPS) the same build keeps 15.9% idle in Loiter at 384 Hz, where the baseline had
   2.5% at 275 Hz; with a second IMU alone, 26.6% at 394 Hz (baseline 7.5% at 306 Hz).
3. DCM compiled out adds 2.8 points on top (43.4% in Loiter) and the GSF yaw estimator off
   another 1.6 (45.0%), at the price of the functions they remove. Neither is needed for
   the target.
4. Lower telemetry and logging rates: +0.5 point. Not worth it.
5. Profile-guided optimisation: -0.5% of the EKF bench's instructions, -1.0% of the control
   bench's (twin, exact), an estimated 1 point of idle. Not integrated, not run on the board.
6. The estimate made from instruction counts before the board runs was 45 to 48% in Loiter
   for the combination; the board gives 40.6%. The new integer code costs more cycles per
   instruction than the soft-float assembly it replaces (section 3).
7. The profile of the whole loop, which did not exist before, is what found the two
   largest items: 20% of the main loop's instructions in Loiter were eight libm functions
   called about 130 times per loop, and 7% were float divisions.

## 2. Results

### Measured on the board

Idle is the idle thread's share of the processor. Errors are the largest difference
between the vehicle's reported state and the true flight from 65 s on, in the report's
five-second samples (ten samples per run, so the yaw figure moves between runs of the same
image: the baseline gave 0.56 degrees on 2026-11-13 and 0.79 today). EKF flags are 0x033f
(all good) from GPS use on in every run. Case names are `copter-ramwide` plus the suffix.

| Case | Idle ground / Stabilize / Loiter | Main loop (Hz) | Loop period p99 in Loiter (ms) | Roll or pitch / yaw error (deg) | Position error (m) |
|---|---|---|---:|---|---:|
| baseline | 40.4 / 30.1 / 19.1% | 400 / 376 / 370 | 8.12 | 0.19 / 0.79 | 0.25 |
| `-fxcov` | 42.1 / 32.2 / 20.5% | 400 / 378 / 376 | 7.79 | 0.10 / 0.34 | 0.24 |
| `-fxmag` | 40.3 / 31.7 / 20.2% | 400 / 394 / 386 | 4.72 | 0.13 / 0.64 | 0.25 |
| `-fxp` | 42.3 / 34.3 / 22.1% | 400 / 397 / 394 | 4.32 | 0.15 / 0.63 | 0.25 |
| `-fastsf` | 44.7 / 35.5 / 26.1% | 400 / 377 / 375 | 7.85 | 0.10 / 0.40 | 0.24 |
| `-fastm` | 48.8 / 39.9 / 29.6% | 400 / 378 / 377 | 7.68 | 0.13 / 0.62 | 0.25 |
| `-x-no_gsf` | 41.8 / 32.4 / 20.7% | 400 / 378 / 376 | 7.77 | 0.16 / 1.55 | 0.22 |
| `-nodcm` | 44.0 / 33.4 / 22.1% | 400 / 376 / 373 | 8.04 | 0.05 / 0.36 | 0.20 |
| `-x-lowrate` | 40.9 / 30.6 / 19.6% | 399 / 376 / 371 | 8.13 | 0.12 / 0.68 | 0.21 |
| `-fxp-fastsf` | 46.4 / 39.6 / 29.2% | 400 / 397 / 396 | 4.02 | 0.15 / 0.55 | 0.22 |
| **`-fxp-fastsf-fastm`** | **54.6 / 49.9 / 40.6%** | 400 / 398 / 398 | 3.55 | 0.09 / 0.31 | 0.22 |
| `-nodcm-fxp-fastsf-fastm` | 57.3 / 52.7 / 43.4% | 400 / 398 / 398 | 3.48 | 0.11 / 0.60 | 0.22 |
| `-nodcm-fxp-fastsf-fastm-x-no_gsf` | 58.5 / 54.3 / 45.0% | 400 / 400 / 399 | 3.06 | 0.12 / 0.55 | 0.24 |

- **The fixed-point kernels buy loop rate before idle.** The 3-axis magnetometer step was
  the 7.4 ms call that made the loop slip; with `-fxmag` the longest `read_AHRS` is 4.0 ms,
  with `-fxp` 3.6 ms, and the loop runs 394 Hz in Loiter instead of 370. Those 24 more
  loops a second run every other task more often, so idle rises by only 3.0 points. With
  the loop held at the baseline's rate the same saving would be about 7 points (estimate:
  the main thread's share scaled by 370/394).
- **`-fastsf` and `-fastm` buy idle** (+7.0 and +10.5 points in Loiter) but leave the long
  filter step, so alone they do not restore the loop rate.
- **Together** the loop holds 398 Hz and idle is 40.6%: `read_AHRS` takes 506 us per loop
  instead of 899 (longest call 3.2 ms instead of 7.4), the main thread 50.7% of the
  processor instead of 73.2%.
- Loop periods over 3 ms: 1.3% in flight with the combination (6.2% in the baseline's
  Loiter). What is left is the filter step with GPS fusion, 5 times a second.
- The fixed-point kernels' range counters are 0 in every board run: no input clipped, no
  result overflowed, no call refused and left to the float code.
- `-x-no_gsf` alone shows 1.55 degrees of yaw error in one sample (80 s); the same
  parameter with all the other options shows 0.55. One run each: not enough to say whether
  it is the option or the sampling. It is one more reason not to take that option.
- RAM: the combination uses 748 KiB of the blob's 896 KiB region (baseline 728).
- Image of the combination: `blob.uf2` SHA-256 `d3659c1daa675cb8...`.

### Stress test with the optimisations (board)

The load items of `research/ardupilot-runtime.md`, "Stress test", on the baseline
(board, 2026-11-13) and on `copter-ramwide-fxp-fastsf-fastm` (board, 2026-11-26, one run
each): a second simulated IMU with its own EKF3 core alone; and everything together (second
IMU, harmonic notch, fast logging, full telemetry on two links, 10 Hz GPS), flown in Loiter
and as an Auto mission.

| Load | Build | Idle ground / Stabilize / Loiter or Auto | Main loop (Hz) | Loop period p99, last phase (ms) | Roll or pitch / yaw error (deg) |
|---|---|---|---|---:|---|
| second IMU | baseline | 25.2 / 13.4 / 7.5% | 394 / 334 / 306 | 8.83 | 0.07 / 0.50 |
| second IMU | optimised | 41.8 / 35.5 / 26.6% | 400 / 395 / 394 | 3.98 | 0.21 / 0.80 |
| everything, Loiter | baseline | 21.9 / 6.7 / 2.5% | 391 / 294 / 275 | 9.46 | 0.13 / 1.12 |
| everything, Loiter | optimised | 37.7 / 23.8 / 15.9% | 400 / 388 / 384 | 4.42 | 0.15 / 0.96 |
| everything, Auto | baseline | 21.3 / 6.6 / 3.6% | 390 / 294 / 280 | 9.36 | 0.18 / 0.95 |
| everything, Auto | optimised | 37.7 / 24.0 / 17.2% | 400 / 388 / 385 | 4.38 | 0.09 / 0.65 |

- Under the full load the optimised build keeps 15.9% idle in Loiter and the loop at
  384 Hz, where the baseline had 2.5% and 275 Hz. That is below the 30% target: the target
  is met for the plain flight, not for the full load with two IMUs.
- With two IMUs alone: 26.6% in Loiter at 394 Hz. The second EKF3 core costs 14.0 points
  of idle on the optimised build (40.6 to 26.6), against 11.6 on the baseline, where the
  loop gave way instead (370 to 306 Hz).
- Loop periods over 3 ms under the full load: 5.2% (baseline 55 to 58%).
- EKF flags 0x033f throughout, range counters of the fixed-point kernels 0 in all three
  runs. RAM: 760 KiB of the 896 KiB region.
- Not in any of these: the drivers that need hardware (IMU reads over SPI above all),
  estimated at another 11 to 20 points in `research/ardupilot-runtime.md`.

### Instructions per main loop (twin, exact), and the estimate made before the board runs

Main thread, instructions per loop in the phases of the flight, with the change against
`copter-ramwide`; the "idle (est.)" columns are what section 3's model predicted from them
before any board run, kept here to show how far such an estimate is off.

| Case | ground: instructions | idle (est.) | Stabilize: instructions | idle (est.) | Loiter: instructions | idle (est.) |
|---|---:|---:|---:|---:|---:|---:|
| baseline (board: 40.5 / 30.1 / 19.0%) | 256,284 | | 342,808 | | 411,723 | |
| `-fxcov` | 244,086 (-4.8%) | 43% | 324,257 (-5.4%) | 30–33% | 393,471 (-4.4%) | 17–22% |
| `-fxmag` | 256,334 (+0.0%) | 40% | 313,341 (-8.6%) | 32–35% | 382,446 (-7.1%) | 19–24% |
| `-fxp` | 244,084 (-4.8%) | 43% | 295,411 (-13.8%) | 35–39% | 364,431 (-11.5%) | 22–27% |
| `-fastsf` | 235,288 (-8.2%) | 45% | 313,716 (-8.5%) | 32–35% | 371,127 (-9.9%) | 21–26% |
| `-fastm` | 204,887 (-20.1%) | 51% | 274,119 (-20.0%) | 39–42% | 330,610 (-19.7%) | 29–33% |
| `-x-no_gsf` | 250,764 (-2.2%) | 42% | 325,700 (-5.0%) | 29–33% | 394,710 (-4.1%) | 17–22% |
| `-nodcm` | 238,645 (-6.9%) | 44% | 323,135 (-5.7%) | 30–34% | 392,313 (-4.7%) | 17–22% |
| `-x-lowrate` | 255,247 (-0.4%) | 41% | 341,004 (-0.5%) | 26–30% | 409,811 (-0.5%) | 14–19% |
| `-fxp-fastsf` | 223,017 (-13.0%) | 47% | 266,257 (-22.3%) | 41–44% | 323,849 (-21.3%) | 30–35% |
| `-fxp-fastsf-fastm` | 173,505 (-32.3%) | 57% | 201,609 (-41.2%) | 53–55% | 248,207 (-39.7%) | 45–48% |
| `-nodcm-fxp-fastsf-fastm` | 160,503 (-37.4%) | 60% | 188,347 (-45.1%) | 56–58% | 234,924 (-42.9%) | 47–50% |
| `-nodcm-fxp-fastsf-fastm-x-no_gsf` | 155,086 (-39.5%) | 61% | 178,205 (-48.0%) | 58–60% | 224,544 (-45.5%) | 49–52% |

`Copter::read_AHRS` goes from 177,232 to 92,010 instructions per loop in Loiter with
`-fxp-fastsf-fastm` and to 69,118 with DCM and GSF off as well; `update_flight_mode` from
158,329 to 88,682 (the fixed-point kernels do not touch it; `-fastsf` and `-fastm` do). The
timer thread's 32,700 instructions per main loop change by less than 1%.

## 3. Instruction counts against board time

The estimate: the baseline's main-thread share on the board times the case's instructions
per loop over the baseline's (times 400 Hz over the baseline's loop rate for the lower
end), other threads unchanged. Against the board, Loiter:

| Case | main thread, estimated | main thread, board | cycles per instruction (board time over twin instructions) |
|---|---:|---:|---:|
| baseline | | 73.2% at 370 Hz | 1.68 |
| `-fxp` | 64.7–69.9% | 69.8% at 394 Hz | 1.70 |
| `-fastsf` | 65.9–71.2% | 66.1% at 375 Hz | 1.66 |
| `-fastm` | 58.7–63.4% | 62.0% at 377 Hz | 1.74 |
| `-fxp-fastsf-fastm` | 44.1–47.6% | 50.7% at 398 Hz | 1.80 |

- The single optimisations land inside their ranges. The combination is 3 to 7 points of
  main thread above its range: what is left after removing 40% of the instructions runs
  at 1.80 cycles per instruction instead of 1.68, because the instructions removed were
  the cheap ones (RVfplib's assembly, 1.5 cycles each) and integer code with multiplies
  and table loads replaced part of them. An estimate from instruction counts alone is
  optimistic by that much.
- The twin loops at 391 Hz in Loiter where the baseline's board run loops at 370, so work
  at a fixed rate is a slightly smaller share of a twin loop.
- The tables of `-fastsf` and `-fastm` (0.8 and about 4 KiB) are read-only data and stay
  in RRAM while the code runs from RAM; moving them to RAM was not tried.

The earlier estimate for the two fixed-point kernels alone (6.0 to 8.0 points, from the EKF
bench) is about what the board shows once the loop rate is accounted for: 3.0 points of
idle plus 24 more loops a second.

## 4. The optimisations

### Fixed-point EKF3 kernels in the vehicle (`-fxcov`, `-fxmag`, `-fxp`)

`build.sh` generates the patched copies of `AP_NavEKF3_core.cpp` and
`AP_NavEKF3_MagFusion.cpp` with the tools of `experiments/fixedpoint`, compiles them in
place of ArduPilot's files (which stay as they are) and links the kernels and
`copter/fxp/fxp_vehicle.cpp`, the vehicle's side of the hooks. Kernels and hooks run from
RAM with the rest of the estimator. A kernel that refuses its inputs leaves the call to
ArduPilot's float code; the report prints the range counters (`COPTER fxp`). `-magr1` is
the rank-one float variant of the magnetometer fusion (built, not run on the board).

In the vehicle (twin, exact, Stabilize): covariance prediction -18,626 instructions per
loop, magnetometer fusion -29,601, both -47,596 of `read_AHRS`'s 177,321. The 3-axis fusion
does not run on the ground, so `-fxmag` changes nothing there.

### Faster division and square root (`-fastsf`)

`experiments/softfloat-fast`: `__divsf3` (RVfplib's is a bit-serial loop) and `sqrtf` /
`__ieee754_sqrtf` (newlib's is bit-serial and calls soft-float comparisons) as loop-free
integer routines with a small table and one Newton step. Bit-identical to the routines
they replace: `sqrtf` on all 2^32 inputs, `__divsf3` on 3.4 thousand million pairs
including all edge-value pairs, with the reciprocal's error bound checked for all 2^23
divisors; `errno` and NaN results as before. Per call (twin, exact, typical operands):
`__divsf3` 132.5 to 53 instructions, `sqrtf` 387 to 40. The main loop makes about 350
divisions and 60 square roots per loop in Loiter. Nothing about the vehicle's results
changes.

### Integer libm (`-fastm`)

`experiments/libm-fast`: `sinf`, `cosf`, `tanf`, `asinf`, `acosf`, `atanf`, `atan2f` and
`fmodf` with integer arithmetic inside (fixed-point range reduction with a 96-bit 2/pi,
polynomials, correctly placed rounding), no soft-float call. Per call (twin, exact): 650 to
1,600 instructions down to 50 to 180.

This one is **not bit-identical**: each result is within 0.51 ulp of the exact value
(checked on all 2^32 inputs of the one-argument functions; `atan2f` on 2.2 thousand million
pairs), so it differs from newlib's result by one unit in the last place in 1 to 25% of
calls, depending on the function. Special values, signs of zero, NaN, `errno`, symmetry
and monotonicity match newlib. On the board the vehicle's estimate against the true flight is as good as the
baseline's (section 2). `fmodf` is exact.

### GSF yaw estimator off (`-x-no_gsf`), DCM compiled out (`-nodcm`)

As in `research/ahrs-cost.md`, section 6, now on `copter-ramwide`: `EK3_GSF_RUN_MASK 0`
gives up the yaw reset after a compass fault; `AP_AHRS_DCM_ENABLED=0` gives up the fallback
estimator, the attitude before EKF3 starts and on-board compass calibration. On the board, alone: +1.6 and +3.0 points of idle in Loiter; on top of the three
optimisations above: +1.6 and +2.8. Both remove a function and are not needed for the
target.

### Lower telemetry and logging rates (`-x-lowrate`)

`copter/experiments/lowrate.parm`: streams other than attitude and position at 1 Hz
instead of 4, the log selection without attitude, IMU, control tuning and RC messages,
`EK3_LOG_LEVEL 1`. Telemetry falls from 268 to 115 kB over the flight and the log from 845
to 371 KiB, the main loop's instructions by 0.5% and idle rises by 0.5 point (board): MAVLink and logging were about 1,600
of 411,723 instructions per loop.

### Profile-guided optimisation (not integrated)

`experiments/pgo` (not part of this repository): GCC's freestanding gcov path works on the EKF3 and control benches
(profile dumped through the console after the flight, `gcov-tool merge-stream`). Exact
instructions: EKF3 -0.34 to -0.57% in flight, control -0.96%; results bit-identical. The
compiled C++ gets 5% shorter, but it is 12% (bench) to 25% (vehicle) of the instructions;
the rest is assembly that a compiler does not touch. Estimated gain on the vehicle: about
1 point of idle, for a third (instrumented, twin-only) image, 0.6 to 0.9 MB of counters in
RAM, and a training flight per build. One finding for anyone who tries again: ArduPilot's
`#pragma GCC optimize("O2")` resets the options `-fprofile-use` implies, and `-w` hides
the resulting profile mismatches; the options have to be spelled out. `-flto` alone gave
-1.5% (EKF3) and -4.4% (control) there, but under LTO the linker no longer sees which
library an object came from, which is how `copter-ramwide` selects the code that runs
from RAM; not tried on the vehicle.

## 5. Where the loop's instructions go (twin, exact)

`ap_hal_baochip/copter/twin_count/loop_count.py <case>` counts every instruction of the
main and timer threads per AP_Scheduler task, per function and per library
(`dabao/out/ap-hal/<case>/loop-count-tables.md`; the analysis of the baseline is
`copter-ramwide/loop-count.md`). Baseline, instructions per main loop:

| Part | ground | Stabilize | Loiter |
|---|---:|---:|---:|
| `read_AHRS` | 120,730 | 177,321 | 177,232 |
| `update_flight_mode` | 75,865 | 89,745 | 158,329 |
| `motors_output_main` | 10,548 | 21,925 | 21,440 |
| `run_rate_controller_main` | 14,862 | 15,612 | 15,285 |
| the other 56 tasks | 18,114 | 22,082 | 23,249 |
| AP_Scheduler between tasks | 16,164 | 16,123 | 16,188 |
| main thread | 256,284 | 342,808 | 411,723 |
| timer thread, per main loop | 31,840 | 32,661 | 32,712 |

- Loiter's 12 points over Stabilize are all in `update_flight_mode`: the position
  controller (`AC_PosControl` NE and D controllers, 42,000), a second
  `thrust_vector_rotation_angles` and the lean-angle conversions. Single precision
  throughout; no double arithmetic in the flight mode or the timer thread.
- The attitude target and angle loop cost 73,000 to 76,000 instructions per loop in every
  mode, disarmed included.
- Outside `read_AHRS`, 67.5% of the instructions are RVfplib, 7.8% libm, 6.6% AP_Math.

## 6. What is left

- A second run of each case, and the yaw error from more than ten samples per run.
- `-fastm` and the fixed-point kernels in a flight with real sensors and a closed loop:
  everything here is the scripted flight with simulated sensors.
- The full load with two IMUs is at 20.2% idle in Loiter with `-micro` (15.9% without),
  not 30% (sections 2 and 9). Closing that gap means DCM and GSF off (about 4 points on the plain flight), the smaller items below,
  or the EKF's remaining float arithmetic.
- Smaller items the profile found, none built (estimates, Loiter, each about 1 point):
  AP_Scheduler recomputes every task's interval with a float division every loop;
  `calc_lowpass_alpha_dt` is called 29 times per loop with the same few arguments;
  `SlewLimiter::modifier` does its work although `SMAX` is 0; `AP_HAL::millis()` reads the
  microsecond clock and divides; `constrain_float` could compare bit patterns.
- The position controller every second or fourth loop (an estimated 6 to 9 points in
  Loiter) changes the position loop's rate; not tried, not needed.
- Fixed-point GPS and height fusion: 1.2% of the CPU on the baseline, and the step that
  still overruns the period 5 times a second (3.2 ms). Worth doing for the loop period,
  not for idle.
- The lookup tables in RAM, and `-flto` (which conflicts with how the RAM code is chosen).

## 7. Files

| Path | What |
|---|---|
| `ap_hal_baochip/build.sh` | the case options `-nodcm`, `-fxcov`, `-fxmag`, `-magr1`, `-fxp`, `-fastsf`, `-fastm` |
| `ap_hal_baochip/copter/fxp/fxp_vehicle.cpp` | the vehicle's side of the fixed-point kernels' hooks |
| `ap_hal_baochip/copter/experiments/lowrate.parm` | the low-rate parameters |
| `ap_hal_baochip/copter/cpu_series.sh` | all cases on the board, then the comparison |
| `ap_hal_baochip/copter/compare_runs.py` | now also the largest attitude and position error per run |
| `ap_hal_baochip/copter/twin_count/loop_count.py`, `loop_plugin.c` | exact instructions of the whole loop |
| `experiments/softfloat-fast/` | `__divsf3` and `sqrtf`, their tests and README |
| `experiments/libm-fast/` | the integer libm functions, their tests and README |
| `experiments/pgo/` | the PGO experiment on the benches (not part of this repository) |
| `dabao/out/ap-hal/copter-ramwide-*/` | per case: image, `twin-report.md`, `loop-count-tables.md` |

## 8. Small items (`-micro`)

Added 2026-11-26, after the board series above. **Twin only: nothing in this section was
run on a board.** Instruction counts are twin, exact (`loop_count.py`); the CPU figure at
the end is an estimate.

`build.sh <case>-micro` applies four of the five small items of section 6. Each returns
bit for bit what the code it replaces returns; the argument and the tests are in
`ap_hal_baochip/copter/micro/` (`test/run.sh`).

| Item | How | Loiter, instructions per main loop (`copter-ramwide`) |
|---|---|---:|
| AP_Scheduler: task interval in ticks | patched copy of `AP_Scheduler.cpp` (generated, `gen_micro.py`): the interval is remembered per task and loop rate value, computed by the original expression when either changes | scheduler between tasks 16,188 to 8,593 |
| `constrain_float` | `--wrap` of `constrain_value_line<float>`: integer comparison of the bit patterns; any NaN argument goes to ArduPilot's function | 8,556 to 2,271 (123 calls, 70 to 18 each) |
| `calc_lowpass_alpha_dt` | `--wrap`: the last 12 results per calling thread, keyed by both arguments' bit patterns; arguments with a sign bit go to ArduPilot's function | main thread 8,214 to about 3,100 (24 calls, 2.7 still computed); timer thread 2,255 to about 940 |
| `AP_HAL::millis()` | own HAL (`PORT_MILLIS_FROM_TICKS`): whole tick periods divided by 10, without the timer's count and the 64-bit division | 130 to 43 per call, about 33 calls in the main thread and 8 in the timer thread |
| `SlewLimiter::modifier` early return | **not done**: the work before the `slew_rate_max <= 0` test updates the slew rate that the PID logs (`SRate`) and the state a later `SMAX` would use, so skipping it changes logged values | |

Main thread, instructions per loop (twin, exact), ground / Stabilize / Loiter:

| Case | ground | Stabilize | Loiter | timer thread per main loop, Loiter |
|---|---:|---:|---:|---:|
| `copter-ramwide` | 256,284 | 342,808 | 411,723 | 32,712 |
| `copter-ramwide-micro` | 238,356 (-7.0%) | 323,764 (-5.6%) | 389,586 (-5.4%) | 30,598 |
| `copter-ramwide-fxp-fastsf-fastm` | 173,505 | 201,609 | 248,207 | 31,358 |
| `copter-ramwide-fxp-fastsf-fastm-micro` | 156,660 (-9.7%) | 183,755 (-8.9%) | 227,067 (-8.5%) | 30,582 |

- The `copter-ramwide` image is the one of 2026-11-13; the `-micro` images were built today
  from today's tree. The three other cases are today's.
- `calc_lowpass_alpha_dt` saves less than a table of its callers suggests: the PIDs' `dt`
  is the measured loop time, so a loop's first call with each cut-off is computed. In the
  twin 2.7 of the main thread's 24 calls per loop are; on the board, where the loop time
  differs from loop to loop, it will be about 8 of 24 (estimate, section 5 of
  `copter-ramwide/loop-count.md`).
- Estimate, not measured: 22,100 instructions per main loop and 2,100 per loop in the timer
  thread are about 4 points of CPU in Loiter at the conversion of
  `copter-ramwide/loop-count.md` (5,700 mixed instructions per loop for one point); section 3
  shows how far such an estimate can be off.
- Checks: `copter/micro/test/run.sh` compares `constrain_value_line<float>` with ArduPilot's
  source on all 405,224 triples of 74 edge values and 800 million random triples (host) and
  again with RVfplib in QEMU, runs `calc_lowpass_alpha_dt` through 26 million calls by
  simulated threads taking turns, and the millisecond arithmetic over 480 million cases;
  eight deliberately broken copies fail it. The twin flights pass with EKF flags 0x033f in
  flight; the `-micro` images also compare `millis()` with `micros64() / 1000` during the
  flight (44,000 times with the clock stopped, 686 with it running, 64 with a tick held
  back; no difference).
- The twin's flight is not bit for bit the baseline's: faster code moves every later
  instruction against the 1 kHz sensor samples, so the estimate differs at noise level
  (largest yaw error in the ten five-second samples 0.58 degrees, baseline's twin run 0.50;
  roll or pitch 0.13 in both). That shows no divergence; it cannot show identity. Identity
  rests on the per-function tests.
- RAM: 5 KiB more (the scheduler's table 3 KiB, the caches 1 KiB, code).

The same builds print the error of the estimate for every telemetry message, not only the
ten five-second samples: `COPTER accuracy phase=...` lines (per phase: message count, largest
and RMS error of roll, pitch, yaw and of the position per axis), a table in the report, and
`compare_runs.py` uses them when a log has them. `copter-ramwide-micro` in the twin, flight
phases together (170 messages): roll or pitch 0.18 degrees at most and 0.057 RMS, yaw 0.84
and 0.449, position 0.28 m and 0.095. The largest yaw error over all messages is larger
than any of the ten samples caught (0.58): figures from the two methods are not comparable.

## 9. Second pass, small items on the board, accuracy from every message, checks of `-fastm`

All board, 2026-11-26, one Dabao.

### Repeatability

All sixteen images (the thirteen of section 2 and the three stress cases) ran a second
time. Idle agrees with the first run to 0.1 point in every phase of every case, loop rate
to 1 Hz, the 99th percentile of the loop period to 0.03 ms. The largest yaw error of the
ten five-second samples does not repeat: baseline 0.79 then 0.32 degrees, `-x-no_gsf` 1.55
then 0.62, the combination 0.31 then 0.34, the full stress in Loiter 0.96 then 0.44. Ten
samples are too few for a maximum; the 1.55 of the first `-x-no_gsf` run was the sampling.

Two runs of the second pass did not complete at first and were repeated:

- `copter-ramwide-x-lowrate` ended with `PORT error=interrupt_in_world_pause` (an
  interrupt arrived while the test held the vehicle's clock, source bit 1) 85 s into the
  flight; the repeat ran through. The image is the baseline's code with other parameters,
  so this is the test harness, not an optimisation. Seen once in 35 vehicle runs of the
  day; not explained. The log is kept as `board-run2-failed.log`.
- One run was not started: macOS's Spotlight held the BAOCHIP volume and the eject failed.

### `-micro` on the board

| Case | Idle ground / Stabilize / Loiter | Main loop (Hz) | Loop period p99 in Loiter (ms) |
|---|---|---|---:|
| `copter-ramwide` | 40.4 / 30.1 / 19.1% | 400 / 376 / 370 | 8.12 |
| `copter-ramwide-micro` | 44.5 / 33.4 / 22.6% | 400 / 376 / 373 | 7.99 |
| `copter-ramwide-fxp-fastsf-fastm` | 54.6 / 49.9 / 40.6% | 400 / 398 / 398 | 3.55 |
| `copter-ramwide-fxp-fastsf-fastm-micro` | 58.5 / 53.6 / 44.9% | 400 / 398 / 398 | 3.42 |

The four small items give 3.5 points of idle in Loiter on the baseline and 4.3 on the
combination (one run each), with results that are bit-identical by construction and by
test (section 8). The millisecond-clock check built into the `-micro` images reported no
failure on the board.

### `-micro` under the stress test's load

The three load cases of section 2 on `copter-ramwide[-auto]-fxp-fastsf-fastm-micro` (one
run each), against the same cases without `-micro`:

| Load | Idle ground / Stabilize / Loiter or Auto, without `-micro` | with `-micro` | Main loop with `-micro` (Hz) | Yaw error with `-micro`, largest / RMS over all messages (deg) |
|---|---|---|---|---|
| second IMU | 41.8 / 35.5 / 26.6% | 45.5 / 39.4 / 30.8% | 400 / 395 / 394 | 1.72 / 0.50 |
| everything, Loiter | 37.7 / 23.8 / 15.9% | 42.0 / 27.8 / 20.2% | 400 / 389 / 386 | 1.69 / 0.39 |
| everything, Auto | 37.7 / 24.0 / 17.2% | 41.9 / 27.5 / 20.8% | 400 / 389 / 387 | 1.25 / 0.44 |

With two IMUs the build is at 30.8% idle in Loiter; under the full load at 20.2%, with
5.2% of the loop periods over 3 ms. Roll and pitch stay within 0.18 degrees, position
within 0.31 m, EKF flags good. There is no all-message yaw figure for the same loads
without the optimisations, so the 1.2 to 1.7 degree peaks cannot be compared with a
baseline here.

### Accuracy from every telemetry message

The `-micro` images are the first with the `COPTER accuracy` lines: every ATTITUDE and
GLOBAL_POSITION_INT message (4 Hz) against the truth at its own time stamp. Largest /
RMS error per phase, board:

| Case | Phase | Messages | Roll (deg) | Pitch (deg) | Yaw (deg) | Position, worst axis (m) |
|---|---|---:|---|---|---|---|
| `copter-ramwide-micro` | Stabilize, circling | 64 | 0.17 / 0.08 | 0.19 / 0.08 | 1.40 / 0.40 | 0.21 / 0.08 |
| `copter-ramwide-micro` | Loiter | 78 | 0.09 / 0.04 | 0.09 / 0.04 | 0.36 / 0.21 | 0.17 / 0.09 |
| `copter-ramwide-fxp-fastsf-fastm-micro` | Stabilize, circling | 64 | 0.20 / 0.10 | 0.13 / 0.06 | 0.94 / 0.50 | 0.30 / 0.12 |
| `copter-ramwide-fxp-fastsf-fastm-micro` | Loiter | 78 | 0.09 / 0.04 | 0.09 / 0.03 | 0.42 / 0.26 | 0.20 / 0.10 |

- The yaw error in the Stabilize turns reaches 0.9 to 1.4 degrees for a moment in both
  builds, with an RMS of 0.4 to 0.5. The "within 0.6 degrees" quoted so far came from the
  five-second samples and holds for the RMS, not for the maximum. This is the estimator's
  behaviour with or without the optimisations: the build without the fixed-point kernels
  and library replacements shows the larger maximum here (one run each; the two are not
  distinguishable on this evidence).
- A pure baseline image with these lines has not been built; `copter-ramwide-micro` is the
  baseline plus bit-identical changes.

### Acceptance checks of `-fastm` (`experiments/libm-fast/README.md`, "Acceptance checks")

- **Reference arithmetic**: now a step of `run.sh`, checked against the host's double
  libm, an independent big-integer sine and cosine, and identities. Passes.
- **`atan2f` and `fmodf`**: 4.1e10 and 3.8e10 pairs including sweeps of every code path;
  `atan2f` at most 0.502 ulp, `fmodf` bit-identical. Still not all 2^64 pairs.
- **ArduPilot's use of the functions** (255 call lines in the linked image): no exact
  comparison of a result, no unbounded index, `acosf`/`asinf` arguments clamped. Threshold
  tests can flip only for inputs within one unit in the last place of the threshold.
- **Differential run** of the EKF3 and control benches with newlib and with `-fastm`
  (twin, deterministic): the filters differ by at most 2.7e-5 degrees and 5.7e-6 m, same
  flags, no rejection in either; motor outputs differ by at most 2 us. When a motor is at
  its limit, the mixer's limit flags are decided between values equal up to rounding, and
  one unit in the last place flipped a flag in 260 of 16,000 frames, moving a rate
  integrator by one step until the saturation ended. Either branch is valid; the bench is
  open loop, which keeps the difference from being corrected.
- **Exhaustive hash on the chip** (board): the functions as the vehicle links them, run from
  RAM on the Dabao over all 2^32 inputs of each one-argument function and 2^31 pairs plus
  an edge grid for `atan2f` and `fmodf`, results and `errno` folded into a position-dependent
  hash that is compared part by part (64 parts per function) with the host's. All eight
  pass, every part: the chip computes the same bits as the host build that the accuracy
  tests ran on. Cycles per call with the test loop and hash around it: `atanf` 89,
  `asinf` 107, `acosf` 109, `sinf` 111, `cosf` 109, `tanf` 166, `atan2f` 260, `fmodf` 239;
  18 to 34 minutes per function (`dabao/out/libm-hash/<function>/board.log`,
  `experiments/libm-fast/board/`).


## 10. Highest main loop rate (2026-11-28)

Question: how far above 400 Hz can `SCHED_LOOP_RATE` go with the recommended build
`copter-ramwide-fxp-fastsf-fastm-micro`. Same scripted flight and simulated sensors as
everywhere in this note; only `SCHED_LOOP_RATE` changes
(`ap_hal_baochip/copter/experiments/loop_<rate>hz.parm`, embedded with `variant.sh` into the
image measured in section 9, nothing recompiled). All numbers below are measured on the
board, on 2026-11-28. The 400 Hz row was re-run the same day because the host image changed
since section 9 (one more test per interrupt in the trap handler); it repeats the earlier
figures to 0.1 point.

| Set rate (Hz) | Achieved, ground / Stabilize / Loiter (Hz) | Loiter shortfall | CPU free, ground / Stabilize / Loiter | Loop period in Loiter, p50 / p99 / max (ms) | Largest error in flight: tilt / yaw / position | Yaw RMS, Stabilize / Loiter |
|---:|---|---:|---|---|---|---|
| 400 | 399.9 / 398.4 / 397.8 | 0.6% | 58.5 / 53.7 / 45.0% | 2.51 / 3.42 / 3.79 | 0.20 deg / 0.95 deg / 0.30 m | 0.53 / 0.26 deg |
| 500 | 499.9 / 496.7 / 495.8 | 0.8% | 51.1 / 45.8 / 35.5% | 2.01 / 3.39 / 3.81 | 0.21 deg / 3.15 deg / 0.33 m | 0.74 / 0.50 deg |
| 500, second run | 499.9 / 496.6 / 495.9 | 0.8% | 51.4 / 45.8 / 35.5% | 2.01 / 3.38 / 3.83 | 0.14 deg / 2.55 deg / 0.34 m | 0.59 / 0.52 deg |
| 550 | 549.2 / 545.7 / 543.1 | 1.3% | 48.1 / 42.6 / 30.9% | 1.81 / 2.25 / 3.80 | 0.17 deg / 2.49 deg / 0.28 m | 0.66 / 0.39 deg |
| 600 | 598.1 / 593.5 / 589.6 | 1.7% | 44.8 / 38.8 / 26.2% | 1.70 / 2.16 / 3.83 | 0.16 deg / 2.39 deg / 0.28 m | 0.56 / 0.36 deg |
| 700 | 694.8 / 688.1 / 677.2 | 3.3% | 38.0 / 31.5 / 17.5% | 1.41 / 2.15 / 3.82 | 0.15 deg / 2.40 deg / 0.30 m | 0.58 / 0.36 deg |
| 800 | 791.6 / 779.6 / 756.8 | 5.4% | 32.5 / 25.4 / 10.4% | 1.30 / 2.17 / 3.83 | 0.15 deg / 2.41 deg / 0.35 m | 0.56 / 0.48 deg |
| 1000 | 970.4 / 949.1 / 812.6 | 18.7% | 20.7 / 13.1 / 5.4% | 1.17 / 2.24 / 3.91 | 0.15 deg / 2.22 deg / 0.26 m | 0.69 / 0.20 deg |

Errors are estimate against the simulator's truth on every telemetry message (170 per
flight), as in section 9. EKF flags are 0x033f from 65 s in every run; no gyro sample was
dropped in any run.

**Result.** With "held" meaning the achieved rate is within 1% of the set rate in every
phase and some CPU is free in Loiter: **500 Hz is held** (495.8 Hz in Loiter, 35.5% free,
two runs agree to 0.1 point) and **550 Hz is the first rate that is not** (543.1 Hz in
Loiter, 1.3% short, 30.9% free). CPU does not run out first: at 800 Hz 10% is still free in
Loiter. What is lost is whole loops.

**Why the rate falls short before the CPU is used up.**

- The longest loops do not shrink with the period. The EKF fusion step keeps the loop at
  3.1 to 3.9 ms a few times per second at every rate (maximum 3.8 to 3.9 ms in every row).
  At 400 Hz that is one and a half periods; at 800 Hz three. The scheduler does not catch
  the lost periods up, so each such loop costs more of the set rate as the period shortens.
- The HAL rounds waits up to the 100 us tick. A period that is not a multiple of 100 us is
  stretched: 600 Hz (1667 us) runs at a median of 1.70 ms, 700 Hz (1429 us) at 1.41 ms,
  800 Hz (1250 us) at 1.30 ms, which alone caps 800 Hz at 769 Hz. 400 and 500 Hz have exact
  periods (2.5 and 2.0 ms).
- The simulated IMU delivers 1 kHz. It does not cap any rate held here; it would cap a loop
  rate above 1000 Hz, which this board does not reach anyway (812.6 Hz in Loiter at 1000 Hz
  set, 5.4% free).

**Accuracy.** Roll/pitch (at most 0.21 deg) and position (at most 0.35 m) stay within the
bounds of section 9 at every rate. The largest yaw error does not: 2.2 to 3.2 deg at every
rate above 400 Hz, against 0.95 deg at 400 Hz the same day and 0.9 to 1.4 deg for every
build in section 9. The cause, found in the twin (next paragraphs), is that **400 Hz is the
special case, not the higher rates**: the larger figure is what this flight gives at any
loop rate that is not exactly 400 Hz, below 400 Hz as well.

**Where the yaw error comes from (twin, host only).** The twin reproduces the board (0.83
deg at 400 Hz, 1.9 to 2.1 deg at 500 to 800 Hz), so the bench now keeps the yaw error of
every ATTITUDE message and prints it per phase (`COPTER yaw_trace`, `copter/Bench.cpp`; in
images built from now on). Largest yaw error in Stabilize, same image, only
`SCHED_LOOP_RATE` changed:

| Loop rate (Hz) | 200 | 300 | 350 | 399 | 400 | 401 | 450 | 500 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Largest yaw error (deg) | 2.51 | 1.87 | 2.11 | 2.00 | 0.83 | 1.93 | 2.21 | 2.08 |

- The error is one transient, not a lag that grows with rate: it appears at 72.0 to 72.8 s,
  when the first manoeuvre starts (first tilt and first yaw rotation after the hover), and
  is back to about 0.5 deg within 1.5 s. Outside it, all rates agree with 400 Hz. The traces
  of 300, 350, 450 and 500 Hz are nearly the same curve.
- 399 and 401 Hz, which configure the vehicle practically as 400 Hz does, give the 2 deg
  transient; only exactly 400 Hz gives 0.8 deg. 200 Hz, also below, gives 2.5 deg. So the
  loop rate as such, the CPU load and "above 400 Hz" are not the cause.
- What is particular to exactly 400 Hz is the bench: the simulated world advances in 400 Hz
  frames (`Sim::FRAME_HZ`), so a 400 Hz main loop runs in a fixed phase with the world's
  frames and with the sensor samples derived from them. The 400 Hz run already differs
  before the manoeuvre: at EKF3's in-flight yaw alignment (64.5 s, a yaw reset from one
  magnetometer sample) every other rate shows the same 0.2 to 0.35 deg step in reported
  yaw and 400 Hz shows none.
- Ruled out, with measurements: the fixed-point kernels (no saturation or fallback at any
  rate); EKF3 running fewer prediction steps because of its "low time remaining" rule
  (exact count at 500 Hz: 100 steps per second, at 400 Hz about 96); the comparison itself
  (each message is compared with the truth at its own time stamp, and the transient is a
  2 deg change within 250 ms while the true yaw moves 1 deg).
- Not established: which sample alignment inside EKF3 makes the locked case better (that
  needs the world's frame rate changed, a rebuild of bench and scenario), and why the
  estimator makes this transient at all; magnetic field states still converging after the
  in-flight reset is the likely reason, not shown.

Consequences: 500 Hz does not lose yaw accuracy against 400 Hz in any way this bench can
show; and the yaw figures of sections 2 and 9 (0.9 to 1.4 deg largest in Stabilize) hold
for the phase-locked 400 Hz bench case only. On a real IMU the loop is not locked to
anything, so about 2 to 3 deg for this manoeuvre start is the more representative figure,
at 400 Hz too.

**ArduPilot's own limit with this IMU.** From 600 Hz up the vehicle reports
`Arm: Gyro 0 rate 999Hz < loop rate*1.8` (board logs of 600, 700, 800 and 1000 Hz; the
bench arms by force, so the flight still runs). With the simulated 1 kHz IMU the arming
check passes up to 555 Hz; a higher loop rate would need a faster gyro stream as well.

**Limits.** Simulated sensors on the real chip; open loop (motor outputs do not feed back
into the simulated motion); one run per rate except 500 Hz (two); one board; base load only
(one IMU, default telemetry and log rates, not the stress cases of section 2); the "held"
threshold of 1% is our own. 400 Hz remains the recommended and decided rate; nothing here
changes the build.

Per-rate board reports: `dabao/out/ap-hal/copter-ramwide-fxp-fastsf-fastm-micro-x-loop_<rate>hz/report.md`
(the 500 Hz folder holds the second run). Twin runs with the yaw trace:
`dabao/out/ap-hal/copter-ramwide-fxp-fastsf-micro-fastm[-x-loop_<rate>hz]/twin.log` (the same
options under another name, so that the measured image stays as it was). Re-run:
`ap_hal_baochip/copter/cpu_series.sh <port> <case>...`.
