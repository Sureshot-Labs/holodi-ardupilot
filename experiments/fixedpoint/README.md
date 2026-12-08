# Fixed-point covariance prediction for ArduPilot's EKF3 on the Baochip-1x

Two parts: covariance prediction (this part, 2026-11-13) and 3-axis magnetometer
fusion (part 2 below, 2026-11-16).

Question: does rewriting a couple of EKF3 inner loops in fixed
point make them about 5x faster? This experiment measures it for the largest
regular one, the covariance prediction (`NavEKF3_core::CovariancePrediction`,
5.2% of the CPU in Stabilize, `research/ahrs-cost.md`), without changing
ArduPilot in the baseline.

Emulator only: exact instruction counts from the QEMU twin. Nothing here ran on
a board; every time or CPU figure is an estimate and says so.

## Answer

- **Speed-up: 3.8x fewer instructions, not 5x.** The fixed-point kernel takes
  31,856 instructions per call in flight against 121,278 for ArduPilot's float
  code (exact, same inputs). The whole `CovariancePrediction` call, which keeps
  its float preamble and epilogue, goes from 129,680 to 40,343 (3.2x). In time
  that is an estimated 1.8x to 3.4x, depending on the cycles per instruction of
  integer code on the board, which nobody has measured for this code.
- **Accuracy holds.** Per call, the error of the fixed-point result is of the
  same size as the float code's own rounding error (largest error relative to
  the pair's scale `sqrt(P_ii P_jj)`: 3.0e-7 against 2.3e-7 for the original,
  both against a double-precision reference). In closed loop over the whole
  110 s flight the fixed-point filter stays within 0.0002 degrees, 2e-5 m/s
  and 1.1e-5 m of the float filter, without drift, and its error against the true trajectory is
  the same to three decimals. No element saturated and no sum overflowed. One
  weakness: small covariances that come out of a cancellation lose relative
  precision (up to 1.8e-4 relative error against 1.8e-6 for float, and one
  variance, `P[0][0]`, was off by 7.8% for a moment while it was tiny).
- **Fewer operations do not help.** The same algebra in float, written as the
  sparse product `F P F^T`, takes 5% *more* instructions than ArduPilot's
  generated code (SymPy's common subexpressions are already as lean as the
  sparse product, and the function has no divisions). The whole gain comes
  from replacing soft float by integer arithmetic.
- **Why not 5x:** the multiply-adds themselves become about 20x cheaper (about
  5,000 integer instructions against 114,000 inside RVfplib), but the rest of
  EKF3 keeps P in float, so every call converts 264 floats into fixed point and
  195 results back (about 11,000 to 12,000 instructions: 4,565 measured for
  the way in, an estimated 6,000 to 7,000 for the way out), and builds and
  scales F (5,711). That is about two thirds of the fixed-point kernel. 5x and
  more needs P kept in fixed point between calls, that is the fusion steps in
  fixed point too: a rewrite of the estimator, not of an inner loop (estimate
  for this kernel without the conversions: about 15,000 instructions, about
  7x).

## Results

All instruction counts are exact (QEMU, `-icount shift=0`), RVfplib soft float,
`-O2`. Full generated tables: `build/results.md` after a run.

### Instructions per call

Stand-alone, on 1,089 recorded inputs of the EKF3 bench flight (every 8th call):

| Phase | original float | restructured float | fixed point | speed-up fixed | speed-up restructured |
|---|---:|---:|---:|---:|---:|
| ground (45-60 s) | 85,004 | 89,480 | 23,745 | 3.58x | 0.95x |
| climb (62-70 s) | 112,135 | 115,363 | 30,085 | 3.73x | 0.97x |
| manoeuvre (70-110 s) | 121,278 | 127,312 | 31,856 | 3.81x | 0.95x |

Inside the EKF3 bench, every call, closed loop (manoeuvre):

| | original | restructured float | fixed point |
|---|---:|---:|---:|
| the replaced block (kernel), mean | 121,260 | 127,325 | 31,858 |
| all of `CovariancePrediction`, mean | 129,680 | 135,808 | 40,343 |
| all of EKF3 (`UpdateFilter`), M instructions per second | 49.53 | 50.02 | 42.39 (-14.4%) |

On the ground the bench's EKF3 goes from 23.10 to 18.30 M instructions per
second (-21%), in the climb from 42.41 to 35.85 (-15%).

Inside the original kernel, 114,269 of 121,278 instructions (94%) are RVfplib:
2,730 calls of 42 instructions on average (census build, every soft-float call
wrapped and counted). The fixed-point kernel calls RVfplib 0 times.

Where the fixed-point kernel's 27,000 instructions go (mean over all records,
profile build):

| Stage | instructions |
|---|---:|
| build F from quaternion, delta angle, delta velocity; per-state exponents; scale F | 5,711 |
| convert P (264 floats) to scaled Q1.30 | 4,565 |
| A = F' Q, rows 0..9 (about 1,250 multiply-adds) | 3,921 |
| P' = A F'^T for the 0..9 block (213 multiply-adds), noise, convert 195 results to float | 11,729 |
| write back, process noise on the diagonal of states 10.. | 1,228 |

### Time (estimate)

`CovariancePrediction` takes 633 us per call on the board in Stabilize, 82
calls a second, 5.18% of the CPU (`research/ahrs-cost.md`, board). Board time
over the bench's instruction count gives 1.71 cycles per instruction for the
float function (two different builds, so approximate). The split model of
`ahrs-cost.md` (RVfplib 1.5 cycles per instruction, EKF3's own code 4) gives
570 us for the kernel alone, consistent with that.

| Cycles per instruction assumed for the fixed-point function | time per call | CPU share | saved |
|---|---:|---:|---:|
| 1.71, as the float function | 197 us | 1.6% | 3.6 points |
| 1.6, as the fixed-point Betaflight filters measured on the board | 184 us | 1.5% | 3.7 points |
| 3.0, pessimistic | 346 us | 2.8% | 2.4 points |

So covariance prediction would go from 5.2% to between 1.5% and 2.8% of the
CPU, from 633 us to between about 185 and 345 us per call.

### Accuracy per call

Every call of the run, each kernel on the same input P (the float filter's),
against the same block computed in double precision. "Scaled error" is
`|P_ij - R_ij| / sqrt(R_ii R_jj)`, the largest element per call; "relative" is
`|P_ij - R_ij| / |R_ij|` over elements of at least 1e-3 of their scale.

| Comparison (8,719 calls) | scaled error: max | mean | relative: max | not positive definite |
|---|---:|---:|---:|---:|
| original float vs double | 2.27e-7 | 7.8e-8 | 1.8e-6 | 35 |
| restructured float vs double | 4.61e-7 | 1.5e-7 | 1.5e-6 | 38 |
| fixed point vs double | 3.02e-7 | 1.5e-7 | 1.8e-4 | 56 |
| fixed point vs original float | 3.57e-7 | 1.7e-7 | 1.8e-4 | 56 |

- All results are exactly symmetric (written from one triangle).
- Not positive definite: the predicted P fails a Cholesky factorisation (in
  double, over states with a positive variance). The float original's own
  result fails in 35 calls, all in the climb, where the filter is close to
  singular; the fixed-point result fails in 56. ArduPilot's
  `ConstrainVariances` and the following fusions run after this point in all
  variants.
- Range checks (checked build, all 8,719 calls of the closed-loop run and the
  1,089 records): no input clipped, no 32-bit sum wrapped, no result
  overflowed, no call refused.

### Closed loop over the whole flight

The fixed-point kernel replaces the original in the EKF3 bench for the whole
110 s flight (ground, climb, 40 s of manoeuvres). Largest difference to the
float filter, sampled at 10 Hz:

| Phase | variant | attitude (deg) | velocity (m/s) | position (m) | gyro bias (rad/s) | variances (relative) |
|---|---|---:|---:|---:|---:|---:|
| ground | restructured float | 1.0e-6 | 1.8e-7 | 2.0e-7 | 6.2e-10 | 1.8e-5 |
| ground | fixed point | 6.3e-5 | 1.2e-6 | 1.5e-6 | 6.0e-8 | 6.6e-4 |
| manoeuvre | restructured float | 4.1e-5 | 3.8e-6 | 3.9e-6 | 2.8e-8 | 9.2e-4 |
| manoeuvre | fixed point | 2.0e-4 | 9.8e-6 | 1.1e-5 | 3.5e-7 | 7.8e-2 |

- No drift: per 10 s window the attitude difference stays between 6e-5 and
  2e-4 degrees from 10 s to the end, velocity below 2e-5 m/s, position below
  1.1e-5 m; nothing grows with time. The variances other than `P[0][0]` agree
  to 0.1% or better.
- The 7.8% is `P[0][0]`, the variance of the quaternion's scalar part, while it
  dips from about 1e-5 to 8e-8 during a turn through north (107.6 s). The
  fixed-point error stays near 6e-9 in absolute terms, which becomes 7.8% of
  the dip; it is back below 1% within a second. The restructured float has the
  same, smaller, effect on the same element (0.09%).
- Error against the true trajectory, RMS over the manoeuvres: attitude 0.527
  degrees, velocity 0.049 m/s, position 0.734 m, identical to three decimals
  for original, restructured and fixed point.
- The capture run (stand-alone copy of the original block in place of the
  inline one) is bit-identical to the original: the extraction is exact.

## Verdict on "5x"

Not for this function as a drop-in replacement: 3.8x fewer instructions for
the replaced block, 3.2x for the function, an estimated 1.8x to 3.4x in time.
The expectation is right about the arithmetic (about 20x) and that accuracy can
be kept, but the float boundary costs more than the arithmetic once the
arithmetic is integer. The gain is real: about 3 to 3.7 points of CPU for
covariance prediction, 14% of EKF3's instructions in flight.

## Extrapolation (estimate)

- **Covariance prediction:** 5.2% of the CPU in Stabilize to 1.5-2.8% (table
  above). With the code in RAM (`copter-tuned`) the float baseline is already
  faster; the saving in points would shrink by the same proportion.
- **Magnetometer fusion:** measured since, in part 2 below: 10x fewer
  instructions per fusion, about 4 points of CPU. The analogy that stood here
  (1.8x to 3.4x) was far too low, because most of that function's cost is
  algebra, not soft float.
- **Together:** 6 to 8 points of CPU (estimate, part 2). For comparison, the two
  configuration changes of `copter-tuned` saved 7.7 points without touching
  ArduPilot.

## Risks and maintenance

- **Dynamic range.** P spans 1e-12 to 1e6. Each state gets a power-of-two
  scale from its variance on every call, so the kernel works on a
  correlation-like matrix bounded by 1 for a positive semi-definite P. A P
  that is far from positive definite (|correlation| >= 2) would be clipped
  (counted, never seen). The no-overflow argument for the 32-bit sums assumes
  |correlation| <= 1; the checked build found no wrap, which is evidence for
  this flight, not a proof for others.
- **Precision is absolute, not relative.** Every element has an error of about
  1e-7 of its pair's scale. Elements much smaller than their scale (weak
  correlations, a variance near zero after a cancellation) lose relative
  precision that float keeps. A 64-bit accumulation (about 4 more instructions
  per multiply-add, roughly +6,000 per call) would shrink this, not remove it.
- **Not covered by this flight:** wind states (inhibited throughout, the
  covariance has at most 22 states), the position-variance hold above 1e4 m^2,
  GPS loss, vibration (`badIMUdata`), the quaternion-reset path (always float).
  The kernel refuses unequal per-axis noise or |q| >= 2 and leaves the call to
  the float code; neither happened.
- **Board behaviour unknown:** cycles per instruction of this integer code,
  `mulh` latency on the VexRiscv, RRAM fetches of the new code.
- **Maintenance:** the fixed-point kernel is about 600 lines of hand-written
  C++ that encodes the structure of F (which rows and columns are nonzero, and
  their formulas) taken from ArduPilot's SymPy output. Any upstream change to
  the generated block, the state vector or the noise model means re-deriving F
  and re-validating. ArduPilot targets boards with an FPU and is unlikely to
  take a fixed-point path, so it would be a permanent local patch to the
  estimator, a safety-relevant part. The tooling here makes re-validation
  mechanical: `gen_kernel.py` stops if its anchors in ArduPilot's source move,
  the capture run must stay bit-identical, and the per-call and closed-loop
  comparisons rerun in about five minutes.

## Method

1. **Extraction without editing ArduPilot.** `tools/gen_kernel.py` reads
   `third_party/ardupilot/libraries/AP_NavEKF3/AP_NavEKF3_core.cpp` and writes,
   under `build/gen/`:
   - `kernel_orig.inc`: the generated block of `CovariancePrediction` verbatim,
     from `// intermediate calculations` through the copy of `nextP` into P
     (573 lines, about 2,700 soft-float calls per call in flight), without the
     quaternion-reset branch;
   - a copy of `AP_NavEKF3_core.cpp` with a hook around that block: the hook
     either lets the original block run in place or replaces it, and counts the
     instructions of the block and of the whole function.

   Everything before the block (time step, process noise, state resets) and
   after it (dvel bias handling, `ConstrainVariances`, tilt error variance)
   stays ArduPilot's float code in every variant.
2. **Capture.** The EKF3 bench (`harness/benches/ardupilot`, scenario
   `common/scenario.cpp`: 60 s on the ground, climb to 10 m, 40 s of
   manoeuvres) runs with the copy. Every 8th call writes its inputs and result
   (P before and after, quaternion, delta angle and velocity with their biases,
   dt, noise variances, process noise, state count): 1,089 records,
   `build/records.bin`.
3. **Stand-alone harness** (`src/standalone_main.cpp`): the records are linked
   into an rv32 image; each record runs the original block (must reproduce the
   recorded result bit for bit: it does), the restructured float version, the
   fixed-point version and a double-precision copy of the original block, and
   counts each call's instructions. A census build wraps the RVfplib routines
   to count calls and instructions inside them; a profile build counts the
   fixed-point kernel's stages.
4. **In the EKF** (`src/ekf_main.cpp`, `src/fxp_hook.cpp`), six builds of the
   bench: original block in place, capture, restructured float, fixed point,
   fixed point with overflow checks, and compare (every call: original drives
   the filter, the other kernels and the double reference run on copies of the
   same input). Each prints per-phase counts and a 10 Hz trace of state,
   covariance diagonal and true trajectory.

### Fixed-point formats (`src/kernel_fixed.cpp`)

- **Covariance:** per-state exponent `e_k` with `P_kk / 4^e_k` in [1/4, 1),
  recomputed every call from the diagonal's float exponent;
  `Q = S^-1 P S^-1` with `S = diag(2^e_k)` in Q1.30 (int32, range [-2, 2)).
  For a positive semi-definite P, `|Q_kj| <= 1`.
- **F:** rows 0..9 differ from the identity (quaternion rows: 7 entries,
  velocity rows: 8, position rows: 2). `F' = F S` gets one exponent per row,
  every entry 30 bits plus sign.
- **Products:** `A = F' Q` (rows 0..9) and `P' = A F'^T` (the 0..9 block), each
  a sum of at most 8 `mulh` results (upper 32 bits of a 32x32 product). With
  entries below 2^30 and |Q| <= 1 each product is below 2^28 and a sum of 8
  below 2^31. Row i of A is renormalised to 29 bits before the second product.
  The columns 10.. of P' are A itself.
- **Inputs of F:** quaternion in Q1.30; bias-corrected delta angle and delta
  velocity as 3-vectors with one exponent each, from the floats' bits (30 and
  28 significant bits for the largest component); dt and noise variances as
  24-bit mantissa and exponent. The noise term `G Q G^T` uses F's bias columns
  and is added at the float conversion.
- **Back to float:** round half up, through a byte table for the highest set
  bit (RV32IM has no count-leading-zeros). Integer instructions only: `mul`,
  `mulh`, shifts, adds, loads, stores; no RVfplib call.

### Restructured float (`src/kernel_restruct.cpp`)

The same `F P F^T + G Q G^T` as sparse loops in single precision: F's nonzero
entries are computed once (a few dozen operations), then `A = F P` for rows 0..9 and
`A F^T` for the 0..9 block. 2,964 soft-float calls against 2,730 for the
generated code.

# Part 2: 3-axis magnetometer fusion (2026-11-16)

Question: 3-axis magnetometer fusion (`NavEKF3_core::FuseMagnetometer`) is 4.7% of
the CPU in Stabilize and, at about 5 ms per call (all three axes in one call), the
cause of the 7.7 ms `read_AHRS` peaks (`research/ahrs-cost.md`). Does a fixed-point
rewrite pay, and does it stay accurate where the covariance update subtracts nearly
equal numbers? Emulator only, as part 1; every time and CPU figure is an estimate.
Full generated tables: `build/results-mag.md`.

## Answer

- **Instructions per fusion (exact, QEMU, manoeuvres, mean of 640 fusions):** the
  whole `FuseMagnetometer` call goes from **1,239,500 to 119,126 (10.4x)** with
  everything that is matrix arithmetic in fixed point (variant a), to 142,925
  (8.7x) with the covariance update kept in float (variant b). The worst call:
  1,256,007 to 120,525. The replaced arithmetic alone: 1,216,916 to 96,611
  (12.6x, a) or 120,408 (10.1x, b).
- **Most of it is algebra, not fixed point.** ArduPilot's generated update
  computes `KHP = K H P` with 8 products per element although `K H P` is a rank-one
  matrix (`K_i v_j` with `v = H P`). The same float arithmetic written as a
  rank-one update ("rank-one float") already takes 179,926 per call (6.9x), with
  the float code's own accuracy. Fixed point adds a further 1.5x on top. In CPU,
  rank-one float saves an estimated 3.9 points, fixed point 3.6 to 4.2.
- **Accuracy holds, and is better than float where it matters.** Per axis call
  against a double-precision reference, the fixed-point covariance has the same
  largest error as the float original (6.3e-8 of the pair's scale in the
  manoeuvres for both), the gain K is 3x closer to double than float's (5.8e-6
  against 1.8e-5) and the innovation variances 8x closer (4.7e-8 against 3.9e-7).
  The cancellation in `P -= K H P` happens on 30-bit integers in units of 2^-30 of
  the pair's scale; float rounds both operands to 2^-24 first. No saturation, no
  overflow, no refused call in the checked build.
- **Closed loop with both fixed-point kernels** (covariance prediction of part 1
  and magnetometer fusion, variant a), whole 110 s flight: within 2.2e-4 degrees,
  1.1e-5 m/s and 1.1e-5 m of the float filter; error against the true trajectory
  identical to three decimals; the filter never rejects a GPS, height or
  magnetometer measurement, in float or in any variant (0 rejections; largest
  test-ratio difference 1.8e-5 of the gate).
- **CPU and peaks (estimate):** magnetometer fusion 4.7% to about 0.5-0.9%
  (3.8 to 4.2 points saved); with the fixed-point covariance prediction 6.2 to 8.0
  points together. The 7.7 ms `read_AHRS` peak becomes a 0.5-0.9 ms fusion; the
  longest call would then be a GPS-fusion step, an estimated 3 to 3.5 ms.
- **Against `EK3_MAG_CAL 2`:** the configuration change saved 4.4 points and
  brought the longest call to 3.8-4.0 ms on the board, measured, with no code. The
  fixed-point rewrite saves about the same (3.8 to 4.2 points) and keeps in-flight
  learning of the magnetic field and 3-axis compass fault detection. It does not
  beat the parameter on CPU; it buys back what the parameter gives up.
- **Second IMU / second EKF core at 400 Hz:** plausible but not shown. Per core
  both kernels save an estimated 5.5 to 7 points on the `copter-ramwide`
  baseline of the stress test; the second core cost 11 to 17 points of idle. With
  two cores the saving is roughly what the second core costs, and the 7.7 ms
  steps that pushed the loop to 334 Hz (Stabilize) and 306 Hz (Loiter) are gone.
  Whether the loop then holds 400 Hz needs a board run (details below).

## Results

### Where the original's instructions go

Stand-alone on 2,193 recorded axis calls (731 fusions, profile build), one axis
of the original float code:

| Stage | instructions per axis |
|---|---:|
| H and K = P H^T / S (generated) | 15,770 |
| KHP = K H P (8 products per element, 22 x 22) and the health check | 343,409 |
| P -= KHP | 23,855 |
| ForceSymmetry | 16,143 |
| one axis | 399,609 |
| innovation variances, all three axes (once per fusion) | 18,089 |

96% of the original is RVfplib (9,216 soft-float calls per axis, census build).
Three axes plus the innovation variances: 1,216,916; the rest of
`FuseMagnetometer` (predicted field, R, test ratios, state correction,
`ConstrainVariances` three times, quaternion normalisation) is about 22,500, and
stays ArduPilot's float code in every variant. The divisions are three per
fusion (one `1/S` per axis), not a cost.

### Instructions per fusion

| | original | rank-one float | fixed (a) | fixed (b) |
|---|---:|---:|---:|---:|
| replaced arithmetic, stand-alone, mean (manoeuvre) | 1,216,916 | 157,564 | 96,611 | 120,408 |
| same, largest | 1,233,704 | 159,181 | 97,585 | 121,688 |
| whole `FuseMagnetometer` in the EKF, mean (manoeuvre) | 1,239,500 | 179,926 | 119,126 | 142,925 |
| same, largest | 1,256,007 | 181,633 | 120,525 | 144,540 |
| speed-up, whole call | 1x | 6.9x | 10.4x | 8.7x |
| EKF3 (`UpdateFilter`), manoeuvre, M instructions/s | 49.54 | 32.58 | 31.61 | 31.99 |
| with fixed covariance prediction too, M instructions/s | | | 24.45 | 24.83 |
| longest `UpdateFilter` call (one filter step) | 1,578,891 | 776,392 | 776,779 | 776,441 |
| same, with fixed covariance prediction | | | 686,766 | 686,472 |

The climb gives the same within 1%. After the change the longest filter step is
no longer a magnetometer step (0.78 M instructions against 1.58 M).

Fixed point (a), one axis (29,222 instructions): P to Q1.30, one triangle, 7,830;
`v = H P`, g, K 4,594; health check and `Q -= g g^T` 4,394; back to float 12,134.
Two thirds are the float boundary, as in part 1. Variant (b) converts only the 8
rows of P that `H P` needs (5,230) but then spends 24,240 on the float update, so
it is slower.

### Accuracy per axis call

Every axis call of the run, each kernel on the float filter's input P and S,
against ArduPilot's code in double precision (`ekf-magcompare`; the stand-alone
run on the records gives the same numbers, the capture took every call):

| Kernel (manoeuvre, 1,920 calls) | P: scaled error max | mean | relative max | K: error max | S: error max |
|---|---:|---:|---:|---:|---:|
| original float | 6.34e-8 | 4.70e-8 | 3.8e-6 | 1.78e-5 | 3.9e-7 |
| rank-one float | 6.34e-8 | 4.70e-8 | 4.4e-6 | 1.89e-5 | 1.8e-7 |
| fixed (a) | 6.34e-8 | 4.74e-8 | 5.2e-6 | 5.8e-6 | 4.7e-8 |
| fixed (b) | 6.34e-8 | 4.70e-8 | 2.0e-6 | 5.8e-6 | 4.7e-8 |

- Scaled error: `|P_ij - R_ij| / sqrt(R_ii R_jj)`, largest element per call;
  relative: over elements of at least 1e-3 of their scale. The covariance's
  largest error is the same in all four: it is the float rounding of the *input*
  P, common to all; the arithmetic adds less than that.
- Symmetric: all four write one triangle and mirror it (ArduPilot's
  `ForceSymmetry` does the same for the original).
- Positive definite: 3 calls in the climb fail a Cholesky test for every kernel,
  float original included (the filter is near-singular there, as in part 1);
  none in the manoeuvres.
- Health check (`KHP_ii <= P_ii`): the same decision as double in every call, for
  every kernel; it never failed.
- Range checks (checked build, every call of the run and every record): no input
  clipped, no gain |g| >= 1, no covariance element wrapped, no result
  overflowed, no call refused.

### Closed loop over the whole flight

Largest difference to the float filter, 10 Hz samples, manoeuvre phase (the
ground phase fuses heading, not 3-axis, so the magnetometer kernels do not run
there):

| Variant | attitude (deg) | velocity (m/s) | position (m) | gyro bias (rad/s) | variances (relative) | test ratios |
|---|---:|---:|---:|---:|---:|---:|
| rank-one float | 3.4e-5 | 3.9e-6 | 3.6e-6 | 1.2e-8 | 6.8e-4 | 2.4e-6 |
| magnetometer fixed (a) | 4.1e-5 | 4.1e-6 | 3.9e-6 | 2.5e-8 | 8.6e-4 | 1.6e-6 |
| magnetometer fixed (b) | 4.4e-5 | 3.8e-6 | 3.5e-6 | 3.1e-8 | 7.9e-5 | 2.0e-6 |
| both kernels fixed (a) | 2.2e-4 | 1.1e-5 | 1.1e-5 | 3.4e-7 | 7.6e-2 | 1.8e-5 |
| both kernels fixed (b) | 1.9e-4 | 9.8e-6 | 1.2e-5 | 3.4e-7 | 7.8e-2 | 1.7e-5 |

- The capture run (the extracted original kernels in place of the inline code) is
  bit-identical to the float filter, and the extracted kernels reproduce every
  recorded P, K, health decision and innovation variance bit for bit: the
  extraction is exact. The counted float baseline (`ekf-magorig`) is
  bit-identical to ArduPilot's unchanged file.
- With both kernels the differences are those of part 1's covariance kernel
  (the 7.6% is again `P[0][0]` during its dip at 107.6 s); adding the magnetometer
  kernel does not make them larger.
- Error against the true trajectory, RMS / max over the manoeuvres: attitude
  0.527 / 4.874 degrees, velocity 0.049 / 0.149 m/s, position 0.734 / 0.893 m,
  identical to three decimals for every variant.
- Innovation consistency: per phase, velocity and position were fused 200 times,
  height 640, magnetometer 640 in the manoeuvres; the event counts are identical
  in every variant and no measurement was rejected in any of them (largest test
  ratio 0.15 of the gate). So the fixed-point filter never rejects data the float
  filter accepted, in this flight.

## Extrapolation (estimate)

Board figures from `research/ahrs-cost.md` (unprofiled and profiled `copter`,
Stabilize): one 3-axis fusion takes 5.19 ms (`FuseMagnetometer` 4.97 ms plus its
`ForceSymmetry` calls 0.22 ms), 8.9 times a second. Over the bench's 1,239,500
instructions that is about 1.47 cycles per instruction (two builds: approximate).
The model keeps the unreplaced 22,500 instructions at that rate and runs the
kernels at 1.47 (as the float code), 1.6 (as the fixed-point Betaflight filters
measured on the board) or 3.0 (pessimistic):

| Variant | `FuseMagnetometer` per fusion | magnetometer fusion CPU saved | with fixed covariance prediction | longest `read_AHRS` (model) |
|---|---:|---:|---:|---:|
| rank-one float | 0.75 ms | 3.9 points | (float covariance) | 3.3 ms |
| fixed (a), 1.47 / 1.6 / 3.0 cycles | 0.50 / 0.54 / 0.92 ms | 4.2 / 4.1 / 3.8 | 8.0 / 7.8 / 6.2 points | 2.6 / 2.7 / 3.2 ms |
| fixed (b), 1.47 / 1.6 / 3.0 cycles | 0.60 / 0.64 / 1.13 ms | 4.1 / 4.0 / 3.6 | 7.9 / 7.7 / 6.0 points | 2.7 / 2.8 / 3.4 ms |
| `EK3_MAG_CAL 2` (board, measured) | heading fusion instead | 4.4 | | 3.8-4.0 ms |

- **Longest `read_AHRS`:** the model subtracts the saved time from the measured
  7.76 ms call. That call is then no longer the longest: a GPS-fusion step took
  3.3 to 4.3 ms on the board, a little less with the fixed covariance
  prediction. The twin agrees: the longest filter step drops from 1.58 to 0.69 M
  instructions with both kernels, and is a different step. Realistic new worst
  case: about 3 to 3.5 ms, close to what `EK3_MAG_CAL 2` gives, still above the
  2.5 ms loop period.
- **Second IMU and second EKF core.** The stress test (`research/ardupilot-runtime.md`)
  ran on `copter-ramwide`, whose `read_AHRS` is 31.8% instead of 35.7%; scaled
  by that, both kernels save about 5.5 to 7 points per core, 11 to 14 for two.
  The second core cost 11.5 to 16.7 points of idle (`read_AHRS` +12 to +16). So
  with both kernels, two cores would cost about what one costs today. The loop
  slip with two IMUs (334 Hz Stabilize, 306 Hz Loiter) comes from 7.7 ms steps of
  each core; those become 3 to 3.5 ms steps. One core with `EK3_MAG_CAL 2` ran
  393-396 Hz, which suggests two cores with both kernels could hold close to 400 Hz
  in Stabilize; Loiter (7.5% idle with two IMUs) would get back to about 19-21%.
  The other stress items (notch, logging, telemetry, real drivers) still come on
  top. Not measured; a board run of `stress_imu2` with the kernels is needed.
- **The honest comparison.** On CPU alone, `EK3_MAG_CAL 2` plus the fixed-point
  covariance prediction gives the same total (4.4 + 3.6 points per core) as both
  fixed-point kernels (6.2 to 8.0), without touching the magnetometer code. The
  rewrite is worth it only if 3-axis fusion is wanted: in-flight learning of the
  earth and body field, compass fault detection per axis. If it is wanted, the
  rank-one float rewrite gets 90% of the saving (3.9 of 4.2 points) with a
  60-line float patch and no new numerical format.

## Verdict

Fixed point pays here, but the large win is the algebra: ArduPilot spends 8
products per covariance element on a rank-one update. Rank-one float: 6.9x per
call. Fixed point (a): 10.4x per call, more accurate than float in K and S and
as accurate in P, stable in closed loop together with the covariance kernel.
Variant (b) (float update) is both slower and no more accurate than (a); there
is no reason to keep the update in float. Recommendation if 3-axis fusion is
needed: rank-one float first (small, same numbers as float), fixed point (a) if
the remaining 0.3 to 0.4 points and 0.25 ms per fusion matter. Otherwise
`EK3_MAG_CAL 2` (already in `copter-tuned`) remains the cheaper option.

## Method

1. **Extraction without editing ArduPilot.** `tools/gen_magfusion.py` reads
   `AP_NavEKF3_MagFusion.cpp` (and `ForceSymmetry` from `AP_NavEKF3_core.cpp`)
   and writes under `build/gen/`: the three `varInnovMag` statements, the
   `obsIndex` if-chain (H and K), the KHP loop with the health check, the update
   loop and `ForceSymmetry`'s body, verbatim; a counted copy (ArduPilot's code
   plus an instruction counter, the float baseline); and a hooked copy in which
   those pieces are replaced by `fxm_innov_var()` and `fxm_axis()`. ArduPilot's
   control flow (checks, test ratios, state correction, `ConstrainVariances`
   between the axes, fault handling) stays in place in every variant. Every cut is
   anchored on text that must occur once; the script stops if the source moves.
2. **Capture.** The bench flight with the extracted original kernels prints every
   axis call (inputs, the three variances, P before and after, K, health): 2,193
   records, `build/mag-records.bin`. Note: the stand-alone original keeps
   ArduPilot's gain vector and scratch matrix as file-scope arrays, as the EKF's
   static members are; passed as pointers, the compiler could not hoist
   `Kfusion[i] * H_MAG[k]` and the original became 30% slower.
3. **Stand-alone** (`src/mag_standalone.cpp`): every record through the original
   (bit-exact check), rank-one float, fixed (a), fixed (b) and double; count,
   census (RVfplib wrapped) and profile builds.
4. **In the EKF:** nine further bench builds (`run.sh`, `ekf_variants`): float
   counted, capture, rank-one float, fixed (a), fixed (b), fixed (a) checked,
   compare (float drives, the others and double run on copies of every call), and
   both kernels fixed with (a) and with (b). `src/ekf_main.cpp` now also reads
   EKF3's test ratios after every step (outside the counted region): a changed
   ratio is a fusion event, a ratio at or above 1 a rejection.

### Fixed-point formats (`src/mag_fixed.cpp`)

- With `v = H P` and `K = m v / S` (m: ArduPilot's gain mask), ArduPilot's
  `P - KHP` followed by `ForceSymmetry` is `P_ij - w_ij v_i v_j / S`,
  `w_ij = (m_i + m_j) / 2`. For a rank-one scalar update with the optimal gain
  this is also the Joseph form, so no separate Joseph variant is needed; with a
  masked gain the Joseph form would differ from ArduPilot and was not used.
- Per-state scale as in part 1, recomputed from the diagonal on every axis
  (between axes ArduPilot's `ConstrainVariances` runs on the float P): Q in Q1.30.
- `h~ = H 2^e`, the 8 nonzero entries with one exponent, below 2^30;
  `v~ = h~ Q` accumulated exactly in 64 bits, then all n values to one exponent.
- `g_i = v_i / (2^e_i sqrt(S))`. For a positive semi-definite P and R > 0,
  `g_i^2 < Q_ii < 1` (Cauchy-Schwarz), so g is Q0.31 and the update is
  `Q'_ij = Q_ij - w_ij mulh(g_i, g_j)`: one `mulh` per element, no exponent
  arithmetic, the scales cancel. `K_i = m_i g_i 2^e_i / sqrt(S)`.
- Float: one `sqrtf` and one division per axis (`1/sqrt(S)`), the addition of
  R to each innovation variance, and the 20 or so float operations that build H
  from ArduPilot's `SH_MAG` (22 RVfplib calls per axis in all, census build).
- Refuses (falls back to the original) if fewer than 22 states are active or the
  gain mask reaches beyond them; never happened.

## Risks and maintenance

- **Covered by this flight:** 731 fusions, climb and manoeuvres, wind states
  inhibited (22 states), all gains unmasked (the masked path, `w_ij = 1/2`, is
  implemented but never ran), no compass fault, no `CovarianceInit` from a bad
  innovation variance, no health-check failure. Not covered: compass
  interference, large field errors, masked dvel bias axes, 24 states.
- **No-overflow argument** relies on P being positive semi-definite (|Q| <= 1,
  |g| < 1); a P far from it is clipped and counted, as in part 1. The checked
  build found nothing here: evidence for this flight, not a proof.
- **Board behaviour unknown:** cycles per instruction of the integer code,
  `mulh` and 64-bit multiply latency on the VexRiscv. The CPU figures assume
  1.47 to 3.0.
- **Maintenance:** about 450 lines (fixed point) or 60 lines (rank-one float)
  of hand-written code that encodes H's structure (8 nonzeros per axis, copied
  from ArduPilot's generated formulas in `src/mag_common.h`) and the semantics of
  ArduPilot's update (gain mask, health check, symmetrisation, the variances of
  all three axes taken from the P before fusion). An upstream change to the
  magnetometer derivation or the state vector means re-deriving and
  re-validating; `gen_magfusion.py` stops if its anchors move, the capture must
  stay bit-identical, and the comparisons rerun with `run.sh` (about four minutes
  for both parts). A permanent local patch to a safety-relevant estimator, as in
  part 1; upstream ArduPilot targets FPUs and has no reason to take it, although
  the rank-one form would also save time on an FPU.
- **Fixed-point helpers** (float conversion, highest set bit) are copied from
  `kernel_fixed.cpp`, not shared, so that part 1's published counts stay
  reproducible unchanged; a third user would justify a shared header.
- **Rerun note:** re-running part 1 now gives the same kernel counts, but the
  whole `CovariancePrediction` call differs by up to 0.5% (ground +438
  instructions per call, manoeuvre +54) because the bench binary changed; the
  differences are outside the kernel, most likely data placement (the bench
  driver gained static arrays). The part 1 tables above are from the earlier run;
  `build/results.md` has the current ones.

## Reproduce

Inside the pinned toolchain shell, from the repository root (about four
minutes, 15 QEMU runs in parallel; writes only below
`experiments/fixedpoint/build`). Both parts run together:

```sh
nix develop -c experiments/fixedpoint/run.sh            # build, run, write build/results*.md
nix develop -c experiments/fixedpoint/run.sh summary    # only re-summarise build/logs
```

Lint (from `experiments/fixedpoint`):

```sh
nix develop -c bash -c 'shellcheck -x run.sh && shfmt -i 2 -ci -d run.sh && ruff check tools && ruff format --check tools'
```

## Files

| Path | Purpose |
|---|---|
| `run.sh` | builds every variant, runs them in QEMU, summarises |
| `tools/gen_kernel.py` | extracts the original block and writes the hooked copy of `AP_NavEKF3_core.cpp` |
| `tools/gen_magfusion.py` | cuts the magnetometer-fusion arithmetic out of `AP_NavEKF3_MagFusion.cpp`, writes the counted and the hooked copies |
| `tools/records.py` | packs a capture run's CAP (or MAG) lines into `build/records.bin` (`build/mag-records.bin`) |
| `tools/summarise.py` | `build/results.md` from the logs (part 1) |
| `tools/summarise_mag.py` | `build/results-mag.md` from the logs (part 2) |
| `src/cov_kernel.h` | kernel inputs and the four kernels' interface |
| `src/kernel_orig.cpp` | the extracted original block, single and double precision |
| `src/kernel_restruct.cpp` | restructured float |
| `src/kernel_fixed.cpp` | fixed point |
| `src/fxp_hook.h`, `src/fxp_hook.cpp` | the hook in the EKF copy: modes, counts, capture, per-call comparison |
| `src/mag_kernel.h` | magnetometer kernels' inputs and interface |
| `src/mag_orig.cpp` | the extracted original arithmetic, single and double precision |
| `src/mag_common.h` | H and the gain mask for the rewritten kernels |
| `src/mag_restruct.cpp` | rank-one update in float |
| `src/mag_fixed.cpp` | fixed point, variants (a) and (b) |
| `src/fxm_hook.h`, `src/fxm_hook.cpp` | the hook in the `FuseMagnetometer` copies: modes, counts, capture, per-call comparison |
| `src/mag_standalone.cpp` | stand-alone harness on the magnetometer records |
| `src/ekf_main.cpp` | EKF3 bench driver with the 10 Hz trace and the innovation-consistency count |
| `src/standalone_main.cpp`, `src/records.S` | stand-alone harness on the records |
| `src/cov_stats.h`, `src/cov_stats.cpp` | error metrics and the Cholesky test |
| `build/logs/` | logs of every run (generated) |
