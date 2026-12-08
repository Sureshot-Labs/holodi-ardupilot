# What `Copter::read_AHRS` costs on a Baochip-1x, and what lowers it

Date: 2026-11-12. Board: one Dabao, 350 MHz, no FPU, soft float through RVfplib.
Software: ArduCopter 4.7.2 unmodified on `ap_hal_baochip`, the whole vehicle against
simulated sensors (`ap_hal_baochip/README.md`, "The whole vehicle").

Every number says where it comes from:

- **board**: measured on the Dabao. Two runs of the same image differ by 0.1 point of CPU or
  less (table in section 7); the clock calibration of a run is good to about 0.5%.
- **twin, exact**: instruction counts from the QEMU twin of the same image. They say nothing
  about time.
- **estimate**: derived, not measured. Marked.

Shares are of the processor (one core), not of the loop. For AP_Scheduler tasks, "wall" is
time on the clock inside the task and contains the preemption by the 1 kHz timer thread
and the interrupts; "CPU (est.)" is that scaled so that all tasks add up to the main
thread's FreeRTOS run time (`dabao/out/ap-hal/copter/report.md` explains the scaling).
Figures from the profiler are "cpu": time the main thread ran inside the function.

## Summary

1. **Where it goes** (board, Stabilize, 35.6% CPU): EKF3 22.6% (the 80 Hz filter step 14.9%,
   its per-loop part 7.7%), the DCM estimator that runs beside it 5.7%, AP_AHRS's own
   bookkeeping 7.3%. Loiter is the same within 0.5 point.
2. **The 14 points between EKF3 alone (21.9%) and `read_AHRS` (37.7% wall)**: EKF3 itself
   costs the same in the vehicle (22.6%). The rest is DCM (5.7), AP_AHRS copying and
   recomputing results every loop (7.3), and 2.0 points of preemption that the wall figure
   contains.
3. **The 7.7 ms peaks** are the 3-axis magnetometer fusion: one call of
   `NavEKF3_core::FuseMagnetometer`, 5.0 ms, 87% of it soft float, 8.9 times a second, on
   top of an EKF step of 2 ms. ArduPilot's load levelling does what it is written to do; it never
   splits one EKF step, and here one step is three loop periods.
4. **76% of the instructions of `read_AHRS` are RVfplib** (twin, exact), 61% of its time
   (board). Compiler flags reach the other quarter: `-O3`, LTO and the safe floating-point
   flags change the EKF's instruction count by 0.1 to 1.5%.
5. **Applied in `copter-tuned`**, both without touching ArduPilot: the estimator's code runs
   from RAM instead of RRAM (no change of behaviour, 239 KB of RAM), and `EK3_MAG_CAL 2`
   (heading fusion instead of 3-axis fusion; gives up in-flight learning of the magnetic
   field). `read_AHRS` goes from 35.7 to 28.0% CPU in Stabilize and from 34.7 to 27.6% in
   Loiter, its longest call from 7.8 to 3.8 ms, idle from 22.9 to 28.7% and from 12.0 to
   16.4%, the loop from 370 to 395 Hz and from 352 to 385 Hz (section 7).
6. **Measured and not applied**: the rest of the main loop's code in RAM too (idle another
   4.4 to 4.6 points above `copter-tuned`, 496 KB of RAM in all), GSF yaw estimator off
   (2.3 to 2.6 points), DCM compiled out (4.1 points), main loop at 200 Hz (idle +21 to +25
   points). The last three remove a function; section 6 says which.

## 1. Method, and what it costs

Three instruments, all outside `third_party/ardupilot`:

| Instrument | Gives | Where |
|---|---|---|
| Function timer: `-finstrument-functions` on AP_AHRS, AP_NavEKF3, AP_NavEKF, AP_DAL; hooks time every call inside `AP_AHRS::update` on the clock and against the main thread's run time | per function: calls, own time, time with callees, longest call; per call of `read_AHRS`: which functions did the work, length | board and twin, `build.sh copter-prof`, `port/profile.c` |
| PC sampler in the 10 kHz tick: interrupted `mepc` plus the timed function the main thread was in | time by library and routine inside each timed function (soft float, libm, vector code) | same build |
| TCG plugin on the twin of the unprofiled image: counts every instruction between the entry of `AP_AHRS::update` and the entry of the next task, per function, without the work of the two threads that preempt it | exact instructions and calls per function | twin, `copter/twin_count/twin_count.py` |

The before/after figures (idle, loop rate, `read_AHRS` wall and CPU) come from unprofiled
images only: FreeRTOS's run-time counters and AP_Scheduler's per-task timing, as in the
existing report.

What the profiler costs, and whether its numbers can be trusted:

| | ground | Stabilize | Loiter |
|---|---:|---:|---:|
| Idle, `copter` → `copter-prof` (board) | 32.9 → 28.7% | 22.9 → 19.9% | 12.0 → 8.3% |
| Loop rate (Hz) | 397.0 → 395.0 | 370.2 → 357.2 | 352.5 → 341.7 |
| `read_AHRS` wall as AP_Scheduler sees it | 29.7 → 34.0% | 37.7 → 41.9% | 36.8 → 41.5% |
| `read_AHRS` cpu from the profiler, after its own correction | 28.7% | 35.6% | 35.4% |
| `read_AHRS` CPU (est.) of the unprofiled image | 27.9% | 35.7% | 34.7% |

- One timed call costs 1.6 us on the board (299 instructions in the twin), of which 0.6 us
  fall into the timed function's own time. The profiler measures this at the start of every
  run with an empty instrumented function and the report subtracts it from every figure.
  About 35 calls per loop are timed; getters and other small functions are excluded by name
  (`profile_exclude` in `build.sh`) and count for their caller.
- The profiled image is 3.0 to 4.2 points of CPU slower. After the correction its
  `read_AHRS` figure is within 0.8 point of the unprofiled image's CPU (est.), which is
  itself an estimate; the two images also run different numbers of loops per second.
- Two profiled runs of the same image gave the same idle figures to 0.1 point.
- Twin: the profiler's corrected figure is 180,108 instructions per call of `read_AHRS` in
  Stabilize; the plugin counts exactly 177,966 in the unprofiled image (+1.2%).
- The sampler looks at tick boundaries and the main loop starts on one. In the twin, where
  timing is deterministic, short functions are hit always or never: the samples say
  `AP_DAL::start_frame` is 2.4% of the processor, the timer says 1.1%. On the board the
  shares of the long functions and of the soft-float routines inside them are usable; the
  shares of short functions and of threads are not, and nothing below relies on them.

## 2. Decomposition

Board, `copter-prof`, profiler's cpu. Mean is per call of the part; max is the longest
single call on the clock. Ground is the disarmed vehicle with EKF3 using GPS.

| Part of `read_AHRS` | ground: calls/s | mean (us) | max (us) | CPU | Stabilize: calls/s | mean (us) | max (us) | CPU | Loiter: calls/s | mean (us) | max (us) | CPU |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **EKF3, once per filter step (12 ms)** | | | | | | | | | | | | |
| state prediction (strapdown) | 81 | 62 | 169 | 0.50% | 82 | 65 | 173 | 0.53% | 89 | 66 | 175 | 0.58% |
| covariance prediction | 81 | 486 | 610 | 3.95% | 82 | 633 | 756 | 5.18% | 89 | 634 | 747 | 5.61% |
| magnetometer / yaw fusion | 81 | 83 | 727 | 0.67% | 82 | 574 | 5743 | 4.70% | 89 | 503 | 5676 | 4.45% |
| GPS velocity and position, barometer height | 81 | 90 | 1351 | 0.74% | 82 | 146 | 2288 | 1.20% | 89 | 135 | 2304 | 1.20% |
| GSF yaw estimator: prediction | 81 | 165 | 317 | 1.34% | 82 | 372 | 550 | 3.04% | 89 | 370 | 556 | 3.27% |
| GSF yaw estimator: correction (with each GPS fix) | 81 | 1.1 | 109 | 0.01% | 82 | 20 | 421 | 0.17% | 89 | 17.8 | 412 | 0.16% |
| airspeed, sideslip and drag fusion (nothing to fuse) | 163 | 1.4 | 110 | 0.02% | 164 | 1.2 | 111 | 0.02% | 177 | 1.2 | 92 | 0.02% |
| filter status, 1 Hz tasks | 83 | 6.9 | 126 | 0.06% | 84 | 6.4 | 127 | 0.05% | 90 | 6.4 | 115 | 0.06% |
| **EKF3, every loop** | | | | | | | | | | | | |
| read IMU, downsample, pick the delayed sample | 395 | 47 | 179 | 1.87% | 357 | 49 | 181 | 1.77% | 342 | 50 | 182 | 1.72% |
| output predictor | 395 | 63 | 235 | 2.47% | 357 | 64 | 225 | 2.27% | 342 | 66 | 227 | 2.26% |
| mode control, sensor selection | 395 | 8.1 | 93 | 0.32% | 357 | 9.8 | 115 | 0.35% | 342 | 10.1 | 116 | 0.35% |
| `UpdateFilter` itself, front end (core selection, error scores) | 395 | 13.7 |  | 0.54% | 357 | 21 |  | 0.74% | 342 | 21 |  | 0.72% |
| AP_DAL: copy of the sensors' state for EKF3 | 395 | 63 | 178 | 2.48% | 357 | 71 | 192 | 2.55% | 342 | 72 | 190 | 2.47% |
| **all of `NavEKF3::UpdateFilter`** | 395 | 379 | 3195 | **15.0%** | 357 | 632 | 7679 | **22.6%** | 342 | 669 | 7557 | **22.9%** |
| **DCM** (`AP_AHRS::update_DCM`: the fallback estimator, its results, their trigonometry) | 395 | 152 | 333 | 5.99% | 357 | 160 | 363 | 5.73% | 342 | 161 | 326 | 5.49% |
| **AP_AHRS bookkeeping** | | | | | | | | | | | | |
| results out of EKF3: rotation matrix, Euler angles, biases, earth-frame acceleration | 395 | 62 |  | 2.46% | 357 | 67 |  | 2.38% | 342 | 67 |  | 2.29% |
| sines and cosines of the EKF3 attitude (`calc_trig`) | 395 | 13.9 |  | 0.55% | 357 | 14.4 |  | 0.51% | 342 | 14.5 |  | 0.50% |
| `update_state`: published copies (quaternion, velocity, location, wind, airspeed) | 395 | 70 | 179 | 2.76% | 357 | 71 | 182 | 2.55% | 342 | 71 | 180 | 2.43% |
| attitude view for the controllers | 395 | 31 | 138 | 1.21% | 357 | 34 | 148 | 1.22% | 342 | 34 | 147 | 1.17% |
| rest of `AP_AHRS::update` (flags, trim, AOA/SSA) | 395 | 18.4 |  | 0.73% | 357 | 18.0 |  | 0.64% | 342 | 18.0 |  | 0.62% |
| **all of `AP_AHRS::update`** | 395 | 725 | 3566 | **28.7%** | 357 | 997 | 8144 | **35.6%** | 342 | 1035 | 7953 | **35.4%** |

Notes on the table:

- A mean is the part's cpu time over its own calls, except in the "`UpdateFilter` itself"
  row, where it is per loop. Rows without a maximum are a function's own code, for which
  the profiler keeps no longest call.
- The maxima are from the profiled image and contain its overhead (56 us per call of
  `read_AHRS` and more); the unprofiled image's longest `read_AHRS` is 3.3, 7.8 and 7.7 ms.
- A loop without a filter step costs 0.58 ms (the sum of the per-loop rows: EKF3 0.21,
  DCM 0.16, AP_AHRS 0.20).
- Not in `read_AHRS` at all: the wait for the IMU sample (AP_Scheduler sleeps before the
  first task; no processor time) and `AP_InertialSensor::update` (its own fast task, 0.5%).
- Logging inside `read_AHRS`: none that writes. AP_DAL compares each of its 16 sensor
  records with the previous one every loop (`memcmp`, for replay logging, which is off) and
  calls `AP_Logger::WriteReplayBlock` three times: 1,700 of 177,966 instructions per call
  (twin, exact), inside the "AP_DAL" row.
- Airspeed, sideslip, drag and wind: the selection functions run and find nothing to do
  (0.02%). Drag fusion is compiled out by the 1 MiB feature set; a Copter has no airspeed
  sensor and wind states are inhibited.
- The filter runs 82 steps a second in Stabilize and 89 in Loiter although the loop is
  slower there (342 against 357 Hz in the profiled image): a step starts when the
  accumulated IMU time reaches 12 ms less half an IMU period, and with longer loops four
  loops are sometimes enough. A slipping loop does not relieve the filter.

By what did the work in each call (board, `copter-prof`, Stabilize, 5716 calls in 16 s;
lengths on the clock in the profiled image, about 0.06 ms longer than unprofiled). The
profiler classifies a call by the functions that ran 200 us or more of their own code in
it; that the short velocity/position fusion is the barometer's and the long one the GPS's
is inferred from their rates (the GPS delivers 5 fixes a second) and lengths.

| Call of `read_AHRS` | per second | share of calls | mean length | longest | CPU |
|---|---:|---:|---:|---:|---:|
| no filter step | 275 | 77.1% | 0.67 ms | 0.78 ms | 16.4% |
| filter step, nothing fused | 60 | 16.7% | 2.06 ms | 2.20 ms | 11.2% |
| filter step with barometer height | 8.1 | 2.3% | 2.45 ms | 2.54 ms | 1.8% |
| filter step with GPS velocity and position | 5.0 | 1.4% | 4.29 ms | 4.72 ms | 2.0% |
| filter step with 3-axis magnetometer fusion | 8.9 | 2.5% | 7.70 ms | 8.14 ms | 6.3% |

By library and routine (Stabilize):

| | instructions per call of `read_AHRS` (twin, exact) | share | share of `read_AHRS` time (board, PC samples without the profiler's own) |
|---|---:|---:|---:|
| RVfplib | 136,217 | 76.5% | 61.3% |
| of that `__addsf3` (add and subtract): 1,609 calls of 40 | 63,601 | 35.7% | 28.9% |
| `__mulsf3`: 1,615 calls of 36 | 57,954 | 32.6% | 24.2% |
| `__divsf3`: 80 calls of 129 | 10,332 | 5.8% | 5.7% |
| comparisons (`__ltsf2`, `__gtsf2`, `__lesf2`, `__gesf2`): 271 calls of 12 to 13 | 3,393 | 1.9% | 1.7% |
| newlib libm | 10,241 | 5.8% | 7.3% |
| of that `sqrtf`: 26 calls of 253 | 6,594 | 3.7% | 4.1% |
| AP_NavEKF3's own instructions | 9,517 | 5.3% | 12.3% |
| AP_Math (vector, matrix, quaternion) | 8,187 | 4.6% | 7.4% |
| AP_AHRS, AP_DAL, AP_NavEKF | 5,440 | 3.1% | 7.4% |
| libgcc (`__unordsf2` for `isnan`, 64-bit division) | 1,975 | 1.1% | 1.1% |
| kernel, port, C library, host | 4,414 | 2.5% | 3.2% |
| **all** | **177,966** | | |

- Cost per call on the board (estimate: the board's samples over the twin's call counts,
  two different runs): add 58 cycles (0.17 us), multiply 49 cycles (0.14 us), divide
  235 cycles (0.67 us), `sqrtf` 550 cycles (1.6 us).
- Cycles per instruction (estimate, same two runs): RVfplib 1.5; libm 2.5; AP_Math 3;
  AP_NavEKF3's own code 4; AP_AHRS's own code 7; `read_AHRS` as a whole 1.95. The
  soft-float routines are a few hundred bytes each and run all the time; ArduPilot's own
  code is large and mostly straight-line (`CovariancePrediction` is 34 KB that runs once
  per step), and it executes in place from RRAM. Section 6, "code in RAM", follows from
  this.
- Double precision in the hot path: none that matters. Per call of `read_AHRS`, 1.2 calls
  of `__truncdfsf2`, 0.2 of `__extendsfdf2` and 0.013 each of `__adddf3`, `__muldf3`,
  `__floatsidf`: 29 of 177,966 instructions (twin, exact). The objects of AP_NavEKF3 and
  AP_AHRS do refer to double routines (`AP_NavEKF3_Measurements.o`, `_PosVelFusion.o`,
  `_Control.o`, `_Outputs.o`, `_VehicleStatus.o`, `AP_AHRS.o`, `AP_AHRS_DCM.o`); the
  calls counted above are all of them that run.

## 3. The 14 points between EKF3 alone and `read_AHRS`

| | CPU, Stabilize | Source |
|---|---:|---|
| EKF3 alone, isolated benchmark, flight | 21.9% | board, `dabao/out/ekf3-rvfplib/report.md`: 49.5 M instructions/s at 1.54 cycles each |
| `NavEKF3::UpdateFilter` in the vehicle | 22.6% | board, profiler; about 46 M instructions/s (estimate from the twin of the profiled image) at about 1.7 cycles each |
| DCM | + 5.7 | board, profiler |
| AP_AHRS: results out of EKF3 and their trigonometry | + 2.9 | board, profiler |
| AP_AHRS: `update_state` | + 2.5 | board, profiler |
| AP_AHRS: attitude view, flags, trim | + 1.9 | board, profiler |
| `read_AHRS`, cpu | = 35.6% | board, profiler (unprofiled image, CPU est.: 35.7%) |
| preemption inside it: timer thread at 1 kHz, tick interrupts | + 2.0 | board: wall 37.73% less CPU (est.) 35.69% |
| `read_AHRS`, wall | = 37.7% | board, AP_Scheduler |

- EKF3 itself is not more expensive in the vehicle. It executes somewhat fewer instructions
  a second than the benchmark, at about 10% more cycles per instruction. The difference in
  instructions was not broken down: the two builds differ in compiled-in features (the
  benchmark is a Replay build with everything on), in the GPS lag and in the loop rate.
- The gap is what `AP_AHRS::update` does around the filter, every loop, 357 to 400 times a
  second: it runs a second estimator (DCM), computes the sines and cosines of the attitude
  three times (`calc_trig`: for DCM's result, for EKF3's, for the controllers' view), and
  in `update_state` asks the active estimator again for quaternion, velocity, position,
  wind and airspeed through its getters.
- In a loop without a filter step (77% of them) `read_AHRS` takes 0.58 ms, and 0.36 ms of
  that is not EKF3.

## 4. The peaks

Board, unprofiled `copter`: the longest `read_AHRS` is 7.76 ms in Stabilize and 7.71 ms in
Loiter (two runs each: 7.75 and 7.76, 7.71 and 7.66); 6.1% and 23.8% of the loop periods
are longer than 3 ms.

What is in the longest call (board, `copter-prof`, own code of each function, corrected):

| Function | time |
|---|---:|
| `FuseMagnetometer` (all three axes, one call) | 4.97 ms |
| `CovariancePrediction` | 0.60 ms |
| GSF yaw estimator (prediction and correction of its five filters) | 0.53 ms |
| `ForceSymmetry` (three calls) | 0.22 ms |
| output predictor | 0.12 ms |
| everything else in `read_AHRS` | 1.0 ms |
| the call, cpu | 7.4 ms |

- **Which step:** the 3-axis magnetometer fusion. 87% of its time is RVfplib. It runs in
  flight only: on the ground Copter fuses a heading angle instead (`EK3_MAG_CAL 3`), and the
  longest call there is 3.3 ms (an EKF step with GPS fusion).
- **How often:** 8.9 times a second (every 40th loop), measured over 16 s. The other long
  calls are the GPS fusion steps, 5 a second at 4.3 ms.
- **With `EK3_MAG_CAL 2`** (`copter-tuned-prof`): the longest call is 4.2 ms in the profiled
  image (3.8 ms unprofiled), a filter step with GPS fusion (0.78 ms) and heading fusion
  (0.54 ms) in one call; a step with heading fusion alone takes 2.6 ms, 9 times a second.
- **Effect on the loop:** each 7.7 ms call puts the loop two to three periods behind, 8.9
  times a second (the baseline's 99th percentile of the loop period is 8.3 ms); a GPS step
  costs about one period, 5 times a second. Together that is about the slip from 400 to
  370 Hz in Stabilize.
- **Is ArduPilot's load levelling working?** Yes, as written:
  - A prediction starts every `EKF_TARGET_DT` (12 ms) of accumulated IMU time, not every
    loop: 82 steps a second, 77% of the loops run no step. Measured.
  - GPS and barometer fusion is put off to the next step when the magnetometer was fused
    in this one (`posVelFusionDelayed`, for `dtIMUavg` below 5 ms). In 5716 calls the two
    never ran in the same call. Measured. (Heading fusion does not set the flag that this
    logic reads, which is why the tuned image's longest call has both.)
  - The front end holds back a core's prediction when more than a third of the loop has
    passed since the IMU sample (`AP_DAL::ekf_low_time_remaining`), unless the core is three
    frames overdue (`getFramesSincePredict`). This spreads several cores over the loops; with
    one core it has nothing to spread. `read_AHRS` starts about 0.25 ms after the sample
    (rate controller and motor output run first), below the 0.83 ms threshold. From the
    code and the task times; the function itself costs 3 us per loop.
- **Why it does not help here:** the unit that the levelling moves is a whole filter step.
  A step with 3-axis fusion takes 7.7 ms here; on the processors ArduPilot is written for,
  with a hardware FPU, a step fits into a loop period (not measured here). Nothing in EKF3
  splits a step, or the three axes of one magnetometer sample, over several loops; that
  would be a source change.

## 5. Soft float: what dominates and what could be cheaper

Section 2 has the shares. In short: of every 100 instructions of `read_AHRS`, 68 are
single-precision add, subtract and multiply in RVfplib, 6 are divide, 4 are `sqrtf`.

| Idea | What was found | Saving | Needs |
|---|---|---|---|
| Multiply with the M extension | RVfplib's `__mulsf3` already does (`mul`, `mulhu`); 36 instructions a call, of which 2 are the multiplication. The rest is unpacking, special cases, normalising, rounding, packing | none left | - |
| Faster divide | `__divsf3` is a bit-serial loop: 129 instructions, 235 cycles. A version on `divu` would be about 50 instructions; the core's divider is itself iterative | estimate: 0.5 to 1 point | replacing one RVfplib routine at link time; no ArduPilot change; not done |
| Faster `sqrtf` | newlib's `__ieee754_sqrtf` is bit-serial: 253 instructions, 550 cycles, 26 calls per `read_AHRS` | estimate: 0.5 to 1 point for `read_AHRS`, more for the controllers | overriding `sqrtf` at link time with a correctly rounded integer version; not done, needs an exhaustive check against newlib |
| Fused multiply-add | the covariance code is sums of products; each product is a call of `__mulsf3` (round, pack) followed by `__addsf3` (unpack, align, round, pack) | rough estimate: a combined routine saves a third of the pair, about 20% of `read_AHRS`'s instructions | the compiler does not emit calls to one; a source change in the generated EKF code or a compiler change |
| `sinf`, `cosf`, `atan2f` in libm | 2.1% of `read_AHRS`'s instructions together | small | - |
| Double precision | none in the hot path (section 2) | none | - |

## 6. Candidates

Savings are differences of `read_AHRS` CPU (est.) between unprofiled images on the board,
in points of the processor, unless the row says otherwise. In Loiter the loop is short of
time, so a saving shows as a higher loop rate before it shows as idle time. Every row
with a case name is one command to build (`build.sh <case>`, or `copter/variant.sh copter
copter-x-<name> copter/experiments/<name>.parm`) and one to run (`cycle.sh ap-hal/<case>`).

| Candidate | `read_AHRS` CPU (est.), Stabilize / Loiter | saving, points | Idle, Stabilize / Loiter | Loop rate (Hz) | Longest `read_AHRS` (ms) | What it costs | ArduPilot source patch | Applied |
|---|---:|---:|---:|---:|---:|---|---|---|
| baseline, `copter` (two runs) | 35.7 / 34.7 | | 22.9 / 12.0 | 370 / 352 | 7.8 / 7.7 | | | |
| Estimator code in RAM, `copter-ramcode` | 32.5 / 31.8 | 3.2 / 3.0 | 26.3 / 15.5 | 374 / 360 | 7.5 / 7.5 | 239 KB of RAM, 37 KB of flash | no (link option) | **yes** |
| `EK3_MAG_CAL 2`, `copter-x-mag_heading` (two runs) | 31.3 / 30.3 | 4.4 / 4.4 | 25.3 / 13.4 | 393 / 376 | 4.0 / 3.9 | no in-flight learning of the magnetic field; compass faults detected later | no (parameter) | **yes** |
| both, `copter-tuned` (two runs) | 28.0 / 27.6 | 7.7 / 7.2 | 28.7 / 16.4 | 395 / 385 | 3.8 / 3.8 | both of the above | no | **yes** |
| GSF yaw estimator off (`EK3_GSF_RUN_MASK 0`), `copter-x-no_gsf` | 33.1 / 32.4 | 2.6 / 2.3 | 24.8 / 12.0 | 376 / 369 | 7.2 / 7.1 | no yaw reset after a compass fault | no (parameter) | no |
| `EK3_MAG_CAL 2` and GSF off, `copter-x-mag_heading_no_gsf` | 28.6 / 28.4 | 7.1 / 6.4 | 27.3 / 13.1 | 396 / 393 | 3.4 / 3.4 | both | no | no |
| DCM compiled out, `copter-nodcm` | 31.6 / 30.7 | 4.1 / 4.1 | 27.1 / 15.9 | 373 / 357 | 7.7 / 7.5 | no fallback estimator, no attitude before EKF3 starts, no on-board compass calibration | no (board define) | no |
| `AHRS_OPTIONS 3` (no DCM fallback) | unchanged | 0 | | | | | no | no: saves nothing (twin, see notes) |
| Main loop at 200 Hz, `copter-x-loop_200hz` | 28.2 / 28.0 | 7.5 / 6.8 | 44.4 / 37.4 | 193 / 192 of 200 | 9.4 / 9.5 | attitude and rate control at half the rate; yaw error up to 1.6 degrees here | no (parameter) | no |
| Code of the whole main loop in RAM, `copter-ramwide` | 31.9 / 31.6 | 3.8 / 3.2 | 30.3 / 19.2 | 376 / 371 | 7.4 / 7.4 | 496 KB of RAM | no (link option) | no (see notes) |
| the same with `EK3_MAG_CAL 2`, `copter-ramwide-tuned` | 27.4 / 27.3 | 8.3 / 7.5 | 33.1 / 21.0 | 396 / 393 | 3.7 / 3.7 | both | no | no (see notes) |
| `-O3`, LTO, floating-point flags | | 0.0 to 0.3 (estimate from exact instruction counts, see notes) | | | | `-ffast-math` removes NaN checks | no for flags; `-O3` on the EKF needs its pragma removed | no |
| Faster `sqrtf` and `__divsf3` | | 1 to 2 (estimate) | | | | must be bit-exact | no (link-time replacement) | no: not built |
| Filter step split over loops; EKF3 in its own thread; AP_AHRS without recomputation | | peaks; up to 13 (the per-loop work around the filter) | | | | | yes | no |

Notes:

- **Which runs.** One board run per row unless it says two. The two `copter-x-mag_heading`
  runs were made with an image that differs from the one now in
  `dabao/out/ap-hal/copter-x-mag_heading/` in six bytes, its name in the blob header (it
  was built as an earlier `copter-tuned`); code and parameters are identical.
- **Estimate against truth, EKF flags.** In every board run of the table the EKF flags are
  0x033f from GPS use on (attitude, velocities, relative and absolute position good), roll
  and pitch are within 0.3 degrees of the true attitude and the position within 0.4 m. Yaw
  in the turns: baseline within 1.0 degree, `EK3_MAG_CAL 2` and `copter-tuned` within 0.5,
  GSF off within 0.7, no DCM within 0.8, code in RAM within 0.8, 200 Hz within 1.6. The
  simulated compass has no error, so this shows that the filter still works, not what
  each option costs in robustness.
- **`EK3_MAG_CAL 2`.** EKF3 fuses the compass as a heading angle at all times and keeps no
  magnetic field states: 16 states are active instead of 22, so the covariance prediction
  and the GPS fusion get cheaper too, not only the magnetometer step. In flight
  `read_AHRS` executes 21% fewer instructions (twin, exact, section 7). What it
  gives up, from the parameter's own description: the filter no longer learns the earth
  field and the compass offsets in flight, a miscalibrated or disturbed compass is harder
  for it to detect, and the EKF failsafe is less sensitive to compass errors. It is
  ArduPilot's default for Rover and its recommendation where the field varies.
- **GSF off.** `EK3_GSF_RUN_MASK 0` stops the five small filters that estimate yaw from IMU
  and GPS velocity alone. Copter uses their result to reset the yaw when the compass turns
  out wrong after take-off (`EK3_GSF_USE_MASK`). With heading-only fusion the vehicle
  depends more on the compass, not less, so the two savings should not be taken together
  without a decision on compass redundancy. Not applied.
- **No DCM.** `-DAP_AHRS_DCM_ENABLED=0` (a board define; `build.sh copter-nodcm`). The
  vehicle then has no attitude until EKF3 starts (6 s after boot here), no estimator to
  fall back to if EKF3 fails, and no on-board compass calibration (`COMPASS_CAL_ENABLED`
  follows the define). `AHRS_OPTIONS` bits 0 and 1 only stop AP_AHRS from *using* DCM;
  `update_DCM()` runs regardless, and the twin of the profiled image executes the same
  instructions inside `read_AHRS` with `AHRS_OPTIONS 3` (70.59 against 70.55 million a
  second in Stabilize; `copter-prof-x-ahrs_no_dcm_fallback`).
- **200 Hz.** `SCHED_LOOP_RATE 200` halves everything that runs per loop: the per-loop
  half of `read_AHRS` and all controllers. It is the largest lever and it is not an
  estimator change: the attitude and rate loops run at half the rate. The longest
  `read_AHRS` call grows to 9.4 ms, so the 5 ms loop period is still overrun. The likely
  reason, not verified: at 200 Hz `dtIMUavg` is 5 ms and no longer below the 5 ms limit of
  `posVelFusionDelayed`, so GPS fusion can fall into a step with magnetometer fusion.
- **Code in RAM.** The image runs in place from RRAM. `build.sh copter-ramcode` links the
  code of AP_NavEKF3, AP_NavEKF, AP_AHRS, AP_DAL, AP_Math, RVfplib, libm and libgcc into
  the section that the start-up code copies to RAM (239 KB; `dabao/blob/blob.ld.in`,
  `RAM_CODE`). The instructions are the same and nothing functional changes; it costs RAM
  (the run uses 448 KiB instead of 216) and 37 KB of flash, for the longer call sequences
  between the two regions. `read_AHRS` gets 9 to 11% shorter in every phase (749 → 666 us
  on the ground, 1026 → 929 us in Stabilize, 1053 → 942 us in Loiter): the code that gains is ArduPilot's own, large
  and executed once through, which section 2 found at 4 to 7 cycles per instruction.
- **The rest of the loop in RAM.** `copter-ramwide` adds ArduCopter, the attitude and
  position controllers, AP_Motors, AP_InertialSensor, the filters, AP_Scheduler, the HAL,
  FreeRTOS and the C library (496 KB of code in RAM in all; the run uses 700 KiB). It does
  little more for `read_AHRS` and gives another 4.0 points of idle time in Stabilize and
  3.7 in Loiter: 7.4 and 7.2 in all, without a functional change. It is not in
  `copter-tuned` for two reasons that are this test's and not the chip's: the study is
  about `read_AHRS`, and the blob's 896 KiB data region then has no room left for the
  profiler's tables. A stand-alone image has the whole 2 MiB of SRAM; for it this is the
  cheapest gain found, and `copter-ramwide-tuned` is what it gives together with
  `EK3_MAG_CAL 2`: idle 33.1% in Stabilize and 21.0% in Loiter, loop 396 and 393 Hz.
- **Compiler flags** were compared on the isolated EKF3 benchmark, where the instruction
  count of `NavEKF3::UpdateFilter` in flight is exact (baseline 123,778 per call):

  | Build | instructions per call | change |
  |---|---:|---:|
  | `-O2` (what `build.sh` and the benchmarks use for every file) | 123,778 | |
  | `-O3` on the command line | 123,642 | -0.1% |
  | `-O3`, with ArduPilot's `#pragma GCC optimize("O2")` lines removed from a copy of the sources | 123,618 | -0.1% |
  | `-Os`, pragmas removed | 142,412 | +15.1% |
  | `-flto` | 121,912 | -1.5% |
  | `-fno-math-errno -fno-trapping-math -fno-signed-zeros` | 122,503 | -1.0% |
  | the same with `-freciprocal-math` | 121,872 | -1.5% |
  | `-ffast-math` | 118,336 | -4.4% |

  `AP_NavEKF3_core.h`, `EKFGSF_yaw.h` and six AP_Math files force `-O2` with a pragma; at
  `-O2` the pragma changes nothing (identical count with it removed). `-ffast-math` contains
  `-ffinite-math-only`, which lets the compiler delete the `isnan`/`isinf` checks that
  EKF3 uses to detect a diverged filter, and reassociation, which changes results; the
  filter's reported state was the same to the printed millidegree in this run, which does
  not make it safe. None of these is applied: the largest safe one is 1.5% of the EKF's
  22.6%, 0.3 point.
- **Not a saving:** `EK3_IMU_MASK` (one IMU, one core already), `AHRS_EKF_TYPE` (Loiter needs
  EKF3), `EK3_DRAG_*`, `EK3_BETA_MASK` and wind estimation (inactive: 0.02%), `INS_*` rates
  (the simulated IMU delivers 1 kHz; the front end's cost is in the timer thread, 7.8%, not
  in `read_AHRS`), `EK3_LOG_LEVEL` (the EKF's log messages are written by the logging
  tasks, not inside `read_AHRS`; not measured here), `HAL_WITH_EKF_DOUBLE` (already 0).
- **Structural, out of scope, for scale** (board, Stabilize, baseline): covariance
  prediction 5.2% of the processor, magnetometer fusion 4.7%, GPS and barometer fusion
  1.2%, GSF 3.2%: 14.3% is matrix arithmetic in soft float, the prize for a fixed-point or
  reduced-state filter (in `copter-tuned` these are 3.8, 0.7, 0.8 and 3.0: 8.3%). The other
  large block needs no new algorithm: 13 points are spent every loop around the filter
  (DCM 5.7, AP_AHRS bookkeeping 7.3; 12.4 in `copter-tuned`), much of it recomputing values
  that did not change since the last filter step. Both are source changes.

## 7. Applied: `copter` against `copter-tuned`

`copter-tuned` is `copter` with the estimator's code in RAM (a link option in `build.sh`)
and `copter/tuned.parm` (`EK3_MAG_CAL 2`). `third_party/ardupilot` is untouched; the
baseline is still `build.sh copter`.

```bash
nix develop -c ap_hal_baochip/build.sh copter         # and copter-tuned
dabao/host/cycle.sh ap-hal/copter /dev/cu.usbmodem<serial>1
dabao/host/cycle.sh ap-hal/copter-tuned /dev/cu.usbmodem<serial>1
python3 ap_hal_baochip/copter/compare_runs.py copter copter-tuned
```

| Phase | Run | Idle | Loop rate (Hz) | Period p99 / max (ms) | Periods over 3 ms | `read_AHRS` wall | CPU (est.) | mean / max (us) | Main thread |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| ground | `copter` | 32.9% | 397.0 | 3.12 / 3.99 | 1.3% | 29.69% | 27.90% | 749 / 3316 | 57.4% |
| ground | `copter-tuned` | 36.4% | 398.6 | 2.94 / 3.73 | 0.3% | 26.25% | 24.86% | 663 / 3008 | 53.8% |
| Stabilize | `copter` | 22.9% | 370.2 | 8.27 / 8.66 | 6.1% | 37.73% | 35.69% | 1026 / 7760 | 68.1% |
| Stabilize | `copter-tuned` | 28.7% | 394.7 | 3.72 / 4.70 | 3.4% | 29.71% | 27.98% | 758 / 3810 | 61.7% |
| Loiter | `copter` | 12.0% | 352.5 | 8.60 / 9.02 | 23.8% | 36.84% | 34.74% | 1053 / 7662 | 79.0% |
| Loiter | `copter-tuned` | 16.4% | 385.3 | 4.11 / 4.83 | 4.8% | 29.21% | 27.58% | 763 / 3810 | 74.3% |

Board, same session, the last run of each image (`dabao/out/ap-hal/copter/` and
`copter-tuned/`). Each image ran twice; the first runs gave idle 33.0 / 22.9 / 11.9% for
`copter` and 36.4 / 28.7 / 16.4% for `copter-tuned`, loop rates within 0.4 Hz and
`read_AHRS` CPU (est.) within 0.1 point of the table.

| | ground | Stabilize | Loiter |
|---|---:|---:|---:|
| Idle | 32.9 → 36.4% | 22.9 → 28.7% | 12.0 → 16.4% |
| Loop rate (Hz, nominal 400) | 397.0 → 398.6 | 370.2 → 394.7 | 352.5 → 385.3 |
| Loop period, 99th percentile (ms) | 3.12 → 2.94 | 8.27 → 3.72 | 8.60 → 4.11 |
| Loop period, longest (ms) | 3.99 → 3.73 | 8.66 → 4.70 | 9.02 → 4.83 |
| Periods over 3 ms | 1.3 → 0.3% | 6.1 → 3.4% | 23.8 → 4.8% |
| `read_AHRS` wall | 29.7 → 26.3% | 37.7 → 29.7% | 36.8 → 29.2% |
| `read_AHRS` CPU (est.) | 27.9 → 24.9% | 35.7 → 28.0% | 34.7 → 27.6% |
| `read_AHRS` mean (us) | 749 → 663 | 1026 → 758 | 1053 → 763 |
| `read_AHRS` longest (ms) | 3.3 → 3.0 | 7.8 → 3.8 | 7.7 → 3.8 |

- Twin, exact: `read_AHRS` executes 177,966 instructions per call in Stabilize in `copter`
  and 140,122 in `copter-tuned` (-21%); on the ground 121,148 and 121,372 (the parameter
  changes nothing there; the gain on the ground is the code in RAM, which the twin cannot
  see).
- The idle gain in flight is smaller than the `read_AHRS` gain because the loop no longer
  slips: 25 to 33 more loops a second run all the other tasks more often.
- The tuned image still overruns its period 3 to 5% of the time. What is left is the
  filter step itself: 1.8 ms without fusion, 2.6 ms with heading fusion, 3.3 to 3.8 ms with
  GPS fusion (`copter-tuned-prof`, profiled image), on top of the other tasks' 0.9 ms in
  Stabilize and 1.3 ms in Loiter (means per loop).
- Where the tuned image spends `read_AHRS` (board, `copter-tuned-prof`, Stabilize, 28.3%):
  EKF3 15.9% (filter steps 8.7%, per loop 7.2%), DCM 5.4%, AP_AHRS bookkeeping 7.0%. More
  than two thirds of it is now work done every loop, not the filter step.

## 8. Not determined, not done

- The sizes of the core's instruction and data caches, and how much of the 4 to 7 cycles
  per instruction of ArduPilot's own code is instruction fetch from RRAM and how much is
  data access. The RAM experiment answers it only in sum.
- What `EK3_MAG_CAL 2`, GSF off and no DCM cost in a flight with a real compass, vibration
  and GPS glitches. The simulated sensors are consistent with the trajectory and the loop
  is open (`ap_hal_baochip/copter/what_is_simulated.md`).
- Faster `sqrtf` and `__divsf3`, a combined multiply-add: estimated, not built.
- A filter step split over loops, or EKF3 in its own thread: source changes, not tried.
- The profiler does not time AP_Math, soft float or libm calls individually (they are
  attributed by sampling), and it times only the main thread inside `AP_AHRS::update`.
- The twin's instruction counts for the profiled image carry the timer's 100-instruction
  resolution per reading; the plugin's counts do not.
- `copter-full` was not measured again; everything here is the 1 MiB feature set.

## 9. Files

| Path | What |
|---|---|
| `ap_hal_baochip/port/profile.c`, `profile.h` | the profiler; `ap_hal_baochip/README.md` has the how-to |
| `ap_hal_baochip/copter/profile_report.py` | its report, part of `report.md` of every `-prof` run |
| `ap_hal_baochip/copter/twin_count/` | the QEMU plugin and its driver |
| `ap_hal_baochip/copter/variant.sh`, `experiments/*.parm` | parameter variants of a built image |
| `ap_hal_baochip/copter/compare_runs.py` | the tables of sections 6 and 7 from `board.log` files |
| `ap_hal_baochip/copter/tuned.parm` | the tuned parameters |
| `dabao/out/ap-hal/copter/`, `copter-tuned/` | baseline and tuned: `report.md`, `board.log`, `twin-count.md` |
| `dabao/out/ap-hal/copter-prof/`, `copter-tuned-prof/` | the profiles (section "Profile of `Copter::read_AHRS`" of `report.md`) |
| `dabao/out/ap-hal/copter-ramcode/`, `copter-ramwide/`, `copter-ramwide-tuned/`, `copter-nodcm/`, `copter-x-*/` | the other candidates' runs (`report.md`, `board.log`) |
| `dabao/out/ap-hal/copter-prof-x-ahrs_no_dcm_fallback/` | twin only: `AHRS_OPTIONS 3` |
| `dabao/blob/blob.ld.in` (`RAM_CODE`) | the linker script's option for code that runs from RAM |
