# libm-fast: `sinf`, `cosf`, `tanf`, `asinf`, `acosf`, `atanf`, `atan2f`, `fmodf` in integers

Link-time replacements for the single-precision libm functions that the flight loop of
ArduCopter on the Baochip-1x (VexRiscv RV32IMAC, no FPU, no count-leading-zeros) spends
its time in (`dabao/out/ap-hal/copter-ramwide/loop-count.md`, section 3). newlib computes
them in soft float, where every addition and multiplication unpacks and repacks its
operands. Here every function unpacks its argument once, works in 32- and 64-bit fixed
point with `mul`, `mulhu`, `mulh` and `mulhsu`, and rounds once. No floating-point
operation, no soft-float or libgcc call, no `divu`, plain C.

Status: host-tested (all 2^32 inputs of every one-argument function), QEMU-tested, and
since 2026-11-26 linked into the vehicle (`ap_hal_baochip/build.sh`, option `-fastm`), run
on a Dabao and accepted for the recommended build after the acceptance checks at the end
of this file (`research/cpu-optimisations.md` has the board measurements and the decision).
Sources in `src/` are frozen: a change must pass `run.sh exhaustive`, `pairs.sh` and the
on-chip hash again. Where sections below say "not run on a board", they describe the state
before that date.

## Result

Instructions per call, exact, in QEMU (`minstret`, from the function's first instruction
through its `ret`; newlib's count includes the soft float it calls). Mean over 100,000
random arguments of the class; all classes are in `build/results-exhaustive.md`.

| function | arguments | newlib min / mean / max | replacement min / mean / max |
|---|---|---|---|
| `sinf` | uniform in (-0.35, 0.35) | 531 / 654.8 / 690 | 10 / 55.0 / 56 |
| `sinf` | uniform in (-pi, pi) | 531 / 1121.8 / 1682 | 10 / 98.8 / 132 |
| `cosf` | uniform in (-0.35, 0.35) | 649 / 810.4 / 917 | 11 / 50.0 / 50 |
| `cosf` | uniform in (-pi, pi) | 654 / 1157.4 / 1667 | 11 / 101.5 / 131 |
| `tanf` | uniform in (-0.35, 0.35) | 1143 / 1369.7 / 1435 | 11 / 156.4 / 159 |
| `tanf` | uniform in (-pi, pi) | 1167 / 2040.6 / 2879 | 11 / 183.8 / 200 |
| `asinf` | uniform in (-0.35, 0.35) | 874 / 1181.4 / 1235 | 15 / 64.0 / 64 |
| `asinf` | uniform in (-1, 1) | 867 / 1657.7 / 2231 | 15 / 99.8 / 142 |
| `acosf` | uniform in (-0.35, 0.35) | 968 / 1275.7 / 1336 | 79 / 80.0 / 81 |
| `acosf` | uniform in (-1, 1) | 974 / 1547.4 / 2014 | 79 / 103.1 / 139 |
| `atanf` | uniform in (-1, 1) | 894 / 1291.9 / 1529 | 6 / 92.0 / 95 |
| `atanf` | uniform in (-pi, pi) | 916 / 1385.9 / 1551 | 6 / 102.9 / 108 |
| `atan2f` | y in (-0.1, 0.1), x in (0.5, 1.5) | 1080 / 1265.4 / 1340 | 104 / 135.9 / 142 |
| `atan2f` | both uniform in (-1, 1) | 1108 / 1584.2 / 1832 | 121 / 130.8 / 142 |
| `fmodf` | (-10, 10) modulo 2 pi | 69 / 85.4 / 148 | 14 / 29.4 / 58 |

The minimum of 6 to 15 is an argument below 2^-12, returned as it is. Worst case over
everything tested (edge values, uniform bit patterns, arguments up to 2^127): `sinf` 132
(newlib 21,289), `cosf` 131 (21,295), `tanf` 200 (22,306), `asinf` 142 (2,231), `acosf`
139 (2,014), `atanf` 109 (1,938), `atan2f` 192 (2,225). None of the seven has a loop:
`sinf(1e30)` costs what `sinf(3.0)` costs. `fmodf` keeps newlib's one-bit-per-step
remainder loop (1,616 against 1,815 for the largest quotient); what it saves is the
wrapper's three soft-float calls.

Accuracy against the exact result (largest error in units of the last place; a correctly
rounded function has at most 0.5):

| function | inputs | largest error, ulp | not the nearest float | in the working range |
|---|---:|---:|---:|---:|
| `sinf` | all 2^32 | 0.5025 | 1,186,456 (0.028%) | 0.069% |
| `cosf` | all 2^32 | 0.5026 | 1,067,470 (0.025%) | 0.017% |
| `tanf` | all 2^32 | 0.5079 | 3,232,712 (0.075%) | 0.133% |
| `asinf` | all 2^32 | 0.5017 | 127,372 (0.0030%) | 0.063% |
| `acosf` | all 2^32 | 0.5014 | 11,403 (0.0003%) | 0.0057% |
| `atanf` | all 2^32 | 0.5012 | 6,942 (0.0002%) | 0.0026% |
| `atan2f` | 2,200,464,225 pairs | 0.5020 | 68,744 (0.0031%) | |
| `fmodf` | 1,000,464,225 pairs | exact | 0 (bit-identical to the host's) | |

The working range is 2^-12 <= |x| < pi (`asinf`, `acosf`: < 1): below it the functions
return x, 1 or pi/2, and half of all bit patterns are that small.

So none is correctly rounded for every input, and all are within 0.508 ulp: a result that
is not the nearest float is the neighbour on the other side of a near-tie. newlib's own
results differ from these in 0.5% to 25% of the calls, always by one float (last table of
`build/results-exhaustive.md`); newlib's error against the exact result was not measured.

### Per main loop (estimate)

`loop-count-tables.md` (Loiter, whole main thread, twin, shared out) has these eight
functions at 82,651 instructions per loop of 411,723: `atan2f` 15.7 calls of 1,300,
`cosf` 24.5 of 807, `acosf` 7.6 of 1,655, `sinf` 17.4 of 696, `tanf` 5.0 of 1,340,
`asinf` 5.0 of 1,073, `atanf` 4.0 of 1,134, `fmodf` 17.6 of 70. Taking for each the
replacement's mean in the class whose newlib mean is closest to that cost per call
(`atan2f` 136, `cosf` 50, `acosf` 103, `sinf` 55, `tanf` 156, `asinf` 64, `atanf` 90,
`fmodf` 14) gives about 6,800 instructions per loop: **about 75,000 instructions per loop
less, 18% of the main thread's**. This multiplies call counts of one run by per-call
costs of another argument distribution; it is not a measurement of the vehicle image.
`sqrtf` (22.7 k per loop) is not part of this; `experiments/softfloat-fast` replaces it.

Cycles were not measured. The replacement code is multiplications and shifts with one or
two table loads per call (`sinf`/`cosf` above pi/4: three words of 2/pi; `atanf`/`atan2f`:
six words of one table row and one reciprocal entry; `asinf`/`acosf` above 1/2: one
entry); whether a `mulhu` result used by the next instruction stalls this VexRiscv is
unknown (see `experiments/softfloat-fast/README.md`). The tables are `.rodata`.

Code size (rv32, `-O2`, text with tables): `softfloat_libm_trig.o` 3,066 bytes,
`softfloat_libm_asin.o` 2,280, `softfloat_libm_atan.o` 5,362, `softfloat_libm_fmod.o` 654;
11,362 together. The 17 newlib objects that leave the vehicle image (below) are 12,154.

## Files

| file | what |
|---|---|
| `src/lf_trig.c` | `sinf`, `cosf`, `tanf` |
| `src/lf_asin.c` | `asinf`, `acosf` |
| `src/lf_atan.c` | `atanf`, `atan2f` |
| `src/lf_fmod.c` | `fmodf` |
| `src/lf_common.h` | bit access, `mulhu`/`mulh`, leading zeros, reciprocal, quotient, packing |
| `src/lf_gen.h` | every constant and table, generated (`run.sh` checks it is up to date) |
| `tools/hp.py` | reference arithmetic on Python integers (512 fraction bits) |
| `tools/gen_tables.py` | fits the polynomials, writes `lf_gen.h` with the error of each |
| `tools/resolve.py` | decides exactly the roundings the double-precision reference cannot |
| `tools/summarise.py` | logs to `build/results-<mode>.md` |
| `test/host_helpers.c` | host: reciprocal for every divisor, quotient, subnormal rounding |
| `test/host_unary.c` | host: one function over all (or a sample of) float bit patterns |
| `test/host_binary.c` | host: `atan2f` and `fmodf` on edge pairs and random pairs |
| `test/qemu_main.c` | rv32 and host: one function over edge values and random classes |
| `test/cases.h`, `test/reference.h` | shared inputs; judging a result against a double |
| `test/link_main.c` | link check: no object of `libm.a` is left in an image that calls only these |
| `run.sh` | rebuilds and reruns everything, including the mutants |
| `tools/check_hp.py` | checks `hp.py` and `resolve.py`: double libm, independent sin/cos, identities (part of `run.sh`) |
| `test/host_pairs.c`, `pairs.sh` | `atan2f` and `fmodf` on structured sets of pairs (Acceptance checks, 2) |
| `diff/` | EKF3 and control benches with newlib's and with these functions, compared (Acceptance checks, 3b) |
| `board/` | the hash run of every input on a Dabao (Acceptance checks, 4) |

```bash
nix develop -c experiments/libm-fast/run.sh              # a minute on a ten-core machine
nix develop -c experiments/libm-fast/run.sh exhaustive   # 2 minutes: all 2^32 inputs, 2.2e9 pairs
```

Output below `build/` only. The QEMU images use the harness runtime (`harness/rt`,
`harness/scripts/run-rv32.sh`) like the other experiments.

## Algorithms

Common to all: the argument's sign, exponent and 24-bit significand are taken from its bit
pattern. A value below 2^-12 in magnitude is returned as it is by `sinf`, `tanf`, `asinf`
and `atanf` (the next term of the series is below a quarter of an ulp; this also covers
zeros with their sign and subnormals), `cosf` returns 1. Polynomials are evaluated by
Horner's rule on unsigned 32-bit values with `mulhu`, each coefficient scaled as far as 32
bits allow. Their coefficients interpolate the function at Chebyshev nodes (within a small
factor of the best polynomial); `lf_gen.h` records the error of the rounded coefficients.
The result is built as a 64-bit fixed-point value and rounded to 24 bits once.

**`sinf`, `cosf`** (`lf_trig.c`). With z = r^2:
sin r = r (1 - z S(z)) and cos r = 1 - z/2 + z^2 K(z), S and K cubics on [0, (pi/4)^2].

- |x| < pi/4: r = |x| with the significand's own 24 bits. `sinf` computes
  significand * (1 - w) in 58 bits, `cosf` 1 - w with z = x^2 and w in 64 bits.
- |x| >= pi/4: |x| 2/pi = n + f, |f| <= 1/2, from the low 64 bits of
  (significand << s) * W >> 32, where W is a 96-bit window of 2/pi selected by the
  exponent (table of 32-bit words every 8 bits, s = exponent mod 8). The window starts 62
  bits below the binary point of the product, so f has 62 fraction bits whatever the
  exponent, up to 2^128: this is the full-precision reduction, with no separate path for
  large arguments. Then r = |f| pi/2 as the upper 64 bits of a 64 x 64 product, and the
  quadrant n selects the kernel and the sign.

**`tanf`**: the same reduction and both kernels, then sin/cos for even n and -cos/sin for
odd n by the quotient helper.

**Quotient helper** (`lf_div`): a reciprocal from a 128-entry table and two Newton steps
(29 bits, always an underestimate; `host_helpers.c` checks every divisor), a first
quotient, its exact remainder, and a second quotient digit from remainder * reciprocal:
62 bits, at most 2^8 units low. Eight multiply instructions, no `divu`.

**`atanf`, `atan2f`** (`lf_atan.c`). t = min(|y|, |x|) / max(|y|, |x|) in [0, 1] by the
quotient helper (`atanf`: |x| itself, or 1/|x| above 1), kept as a 62-bit significand and
an exponent.

- t < 1/16: atan t = t (1 - z A(z)), z = t^2, A cubic, computed as quotient * (1 - w).
  This is also the path of tiny quotients down to subnormal and zero results.
- otherwise: atan t = p0 + p1 h + p2 h^2 + p3 h^3 + p4 h^4 from the row of t's interval
  of width 1/64 (63 rows of 24 bytes), h = t minus the middle of the interval; p0 has 62
  fraction bits and the last product is kept in 64 bits.

The octant is restored in 2^-61 fixed point: pi/2 - a when |y| > |x|, then pi - a for
x < 0, then y's sign. Zeros, infinities and NaNs are handled before that, as C99 Annex F
says, with the constants newlib returns.

**`asinf`, `acosf`** (`lf_asin.c`). asin u = u (1 + z R(z)), z = u^2 <= 1/4, R of
degree 7.

- |x| < 1/2: u = |x|. asin x = x (1 + w); acos x = pi/2 -+ asin |x| in fixed point
  (|x| < 2^-26: pi/2).
- 1/2 <= |x| < 1: z = (1 - |x|)/2 exactly (an integer), u = sqrt(z) from a 256-entry
  reciprocal square root table, one Goldschmidt step and one correction step (relative
  error below 2^-33). acos |x| = 2 u (1 + w); asin x = +-(pi/2 - acos |x|),
  acos x = acos |x| or pi - acos |x|.
- |x| = 1: constants. |x| > 1: NaN and `errno = EDOM`.

**`fmodf`** (`lf_fmod.c`): newlib's algorithm (the remainder of a bit-by-bit long
division, exact) with the argument checks done on the bit patterns.

## Error analysis

The proof of the error bound is the test: every input of the one-argument functions was
run. The budget below says where the measured errors come from. "2^-k" errors are
relative to the result unless noted; one ulp is between 2^-24 and 2^-23 of the result.

- `sinf`: z is truncated to 2^-32 (it enters with the factor 1/6), and w = z S(z) is
  kept to 2^-34 after three truncating products. Expected below 2^-32; measured 0.0025
  ulp beyond the half (2^-8.6 ulp, 2^-32.3 of the result).
- `cosf`: z^2 K(z) is kept to 2^-36; above pi/4 the square of r lacks its lowest partial
  product. Expected 2^-34 absolute for a result in [0.707, 1]; measured 0.0026 ulp.
- `tanf`: both of the above, the sine cut to 32 bits before the division and the cosine
  kept to 2^-32. Expected 2^-31; measured 0.0079 ulp.
- `asinf`, `acosf`: w = z R(z) is kept to 2^-34 after seven truncating products, the
  square root to 2^-33. Expected 2^-33; measured 0.0017 ulp.
- `atanf`, `atan2f`, table path: p1 is kept to 2^-31 and multiplied by h <= 2^-7, the
  table polynomials are good to 2^-38.9; about 2^-37 absolute for results from 1/32 up.
  Below 1/16: w is kept to 2^-41. Measured 0.0020 ulp.

Reduction of large arguments: the product loses at most 2 units of 2^-62 of f, and r at
most a few of 2^-64, whatever the exponent. How close a float comes to a multiple of pi/2
(how many of r's bits cancel) was not derived; the exhaustive run covers it: the largest
errors of `sinf` and `cosf` are at large arguments (0x6846c9f8, about 3.7e24, and
0x6f49aba8) and are 0.0003 and 0.0006 ulp above the largest for |x| < pi.

A result is the nearest float unless the exact value is within the error above of the
middle between two floats, hence the small shares in the table of results. Larger
tables or 64-bit kernels would shrink them further at a few instructions each; they were
left where the last table load or multiplication would cost more than it gains.

## Verification

`run.sh exhaustive` (2 minutes) does all of this; plain `run.sh` samples step 3.

1. **Tables**: `src/lf_gen.h` must be byte-identical to what `tools/gen_tables.py` writes.
2. **rv32 objects**: compiled with `-march=rv32imac_zicsr -mabi=ilp32 -O2`; the only
   undefined symbol of the four objects is `__errno`. No `__*sf*`, `__*df*`, `__udivdi3`,
   `__clzsi2`, `__lshrdi3`.
3. **Host, the same C source compiled natively**, against the host's double-precision
   libm:
   - every one-argument function on all 2^32 bit patterns; `atan2f` on 2.2e9 pairs (45%
     uniform bit patterns, 30% both in (-1, 1), 10% small angles, 10% |y| within three ulp
     of |x|, 5% subnormal) plus all 4,225 pairs of 65 edge values (signed zeros,
     subnormals, 2^-12, 1/2, pi/4, 1, pi/2, pi, large, infinities, four NaNs) and each
     edge value against 2,000 random partners in both positions; `fmodf` on 1e9 pairs,
     bit for bit against the host's `fmodf`.
   - checked per input: NaN in and out (always `0x7fc00000`), the sign of zero results,
     the error in ulp, `errno`, sin/tan/asin/atan odd and cos even **bit for bit**,
     `atan2f(-y, x) = -atan2f(y, x)` bit for bit, no `atan2f` result above the float
     nearest to pi, and monotonicity against the previous bit pattern on [0, pi/2) for
     sin, cos, tan, on [0, 1] for asin, acos and on all finite arguments for atan.
     Result: no violation of any of these for any input, **including monotonicity**.
   - a double decides the nearest float except within 2^-24 ulp of a tie (22 to 296
     inputs per function, and 8,000 `atan2f` pairs built to be exact halves of
     subnormals). `tools/resolve.py` brackets those with 512-bit integer arithmetic and
     rounds exactly; its counts are included in the table of results.
4. **QEMU rv32**: each function on the edge values and 500,000 (two arguments: 700,000)
   random arguments. A hash of all result bits must equal the hash the host build of the
   same source prints for the same inputs: 52 classes, 4,408,840 inputs, identical, so
   the host tests speak for the rv32 code. The same run calls newlib's functions
   (extracted from `libm.a`, renamed `orig_*`, on RVfplib as in the vehicle build) for the
   instruction counts and the comparison below.
5. **Mutants**: ten deliberately broken copies must make a host test exit 1, and do:

   | mutant | what is broken | caught as |
   |---|---|---|
   | `sin-last-term` | S without its cubic term | `sinf` 5.70 ulp |
   | `cos-last-term` | K without its cubic term | `cosf` 0.908 ulp |
   | `asin-last-term` | R without its degree-7 term | `asinf` 4.25 ulp |
   | `atan-table-last-term` | table polynomial without p4 | `atanf` 0.567 ulp |
   | `atan2-small-term` | A cut to its constant | `atan2f` 48.5 ulp |
   | `tan-short-quotient` | quotient without its second digit | `tanf` 0.5227 ulp (limit 0.509) |
   | `acos-root-half-correction` | square root correction halved | `acosf` 36.0 ulp |
   | `trig-short-window` | 2/pi window cut to 64 bits | `sinf` 412 ulp at 2^21 |
   | `pack-half-up` | subnormal half rounds up | 8,388,607 packing mismatches |
   | `fmod-last-step` | last subtraction misses remainder = divisor | 12,339 mismatches |

   The accepted largest errors (`max_ulp` in `run.sh`: 0.503 for `sinf`, `cosf`, `atan2f`,
   0.509 for `tanf`, 0.502 for the others) sit just above the measured ones, so that a
   change that costs accuracy fails the run.

## Behaviour compared with newlib's functions

Compared in QEMU bit for bit, with `errno`, on the edge values and the random classes:

- **Zeros, infinities, NaNs, signs: no difference found** (0 of 4.4 million results
  differ in a special value or in sign). In particular, as newlib on RVfplib:
  - every NaN result is `0x7fc00000`, whatever the payload or sign of a NaN argument;
  - `sinf`, `cosf`, `tanf` of an infinity: that NaN, `errno` untouched;
  - `asinf`, `acosf` of |x| > 1 (infinities included): that NaN and `errno = EDOM`; of a
    NaN: that NaN, `errno` untouched;
  - `fmodf(x, 0)`: that NaN and `errno = EDOM` unless an argument is a NaN;
    `fmodf(inf, y)`: that NaN, `errno` untouched;
  - `atanf`, `atan2f`: never touch `errno`;
  - `sin(+-0) = +-0`, `tan(+-0) = +-0`, `asin(+-0) = +-0`, `atan(+-0) = +-0`,
    `cos(0) = 1`, `acosf(1) = +0`, `asinf(+-1) = +-0x3fc90fdb`, `acosf(-1) = 0x40490fdb`,
    `acosf(0) = 0x3fc90fdb`, `atanf(+-inf) = +-0x3fc90fdb`;
  - `atan2f`: `(+-0, x >= +0) = +-0`, `(+-0, x <= -0) = +-0x40490fdb`,
    `(y != 0, +-0) = +-0x3fc90fdb`, `(+-inf, finite) = +-0x3fc90fdb`,
    `(+-inf, +inf) = +-0x3f490fdb`, `(+-inf, -inf) = +-0x4016cbe4`,
    `(finite, +inf) = +-0`, `(finite, -inf) = +-0x40490fdb`.
- **Largest magnitudes**: the floats nearest to pi/2 (`0x3fc90fdb`) and pi (`0x40490fdb`)
  are above pi/2 and pi; newlib returns them too. No result exceeds them (`asinf`,
  `atanf`: pi/2; `acosf`, `atan2f`: pi): for the one-argument functions that follows from
  the error bound over all inputs, for `atan2f` it is checked on every tested pair.
- **Finite, non-zero results differ from newlib's by at most one float**, in these shares
  of the tested arguments (newlib's result is then the one further from the exact value,
  or both are within 0.51 ulp):

  | function | small arguments | (-1, 1) or (-pi, pi) | uniform bit patterns |
  |---|---:|---:|---:|
  | `sinf` | 0.47% | 9.4% | 4.7% |
  | `cosf` | 4.6% | 9.9% | 4.9% |
  | `tanf` | 0.90% | 3.7% | 2.0% |
  | `asinf` | 0.55% | 6.2% | 0.06% |
  | `acosf` | 6.7% | 7.7% | 0.13% |
  | `atanf` | 0.93% | 4.1% | 0.17% |
  | `atan2f` | 24.9% | 16.1% | 21.9% |
  | `fmodf` | 0 | 0 | 0 |

- **`atan2f` with a subnormal result**: when y/x is exactly half way between two
  subnormals, the result here is the one nearer zero (the exact atan is below the
  quotient); newlib rounds the quotient to even. One float of difference, in 2.1% of the
  class built for it.
- Monotonicity and exact symmetry hold here for every input (step 3); they were not
  tested for newlib's functions.

## Acceptance checks

Four checks added on 2026-11-26 before the functions are accepted for flight code. 1 to 3
ran on the host and in QEMU; 4 is built and checked in QEMU and waits for a board. The
code under test (`src/`) was not changed by any of them.

| check | result |
|---|---|
| 1. reference arithmetic (`tools/hp.py`) inside `run.sh` | pass; two findings about the references, neither changes a decision |
| 2. `atan2f`, `fmodf`: structured sweeps and more random pairs | pass on 4.1e10 and 3.8e10 pairs |
| 3a. ArduPilot code that could depend on newlib's bits | none found; threshold comparisons only |
| 3b. EKF3 and attitude control, newlib against replacement | differences at rounding level; the mixer's limit flags flip in 260 of 16,000 frames |
| 4. every input on the real chip | blobs built, chain checked in QEMU, **not run on a board** |

### 1. The reference arithmetic

`run.sh` now runs `tools/check_hp.py` before the host tests (25,000 inputs per function,
100,000 with `exhaustive`; 10 s). It checks `hp.py` as `resolve.py` uses it, three ways:

- **Against the host's double libm**: the bracket `resolve.py` computes must contain the
  double result to within a tolerance. Inputs include the hard regions: within three
  floats of multiples of pi/2 up to 2^20 pi/2, the float closest to a multiple among
  2,000 neighbours at large exponents, below 2^-12 and subnormal, 2^24 to 2^127, within
  2^13 floats of +-1 and around 1/2 for `asinf`/`acosf`, `atan2f` pairs of every class.
  Tolerance: 2 ulp of a double, 4 ulp for `tanf`. A correct `hp` differs from the double
  by the libm's own error only; measured on 300,000 inputs per function that is at most
  0.85 ulp for sin, cos, asin, atan, atan2, 1.05 ulp for acos and 2.71 ulp for tan. The
  host tests need far less: a result within 2^-24 float ulp (32 double ulps) of a tie
  goes to `resolve.py` anyway.
- **Against an independent implementation** of sin and cos in the checker (768 bits, pi
  from the Bailey-Borwein-Plouffe series, argument halving and double-angle formulas):
  sin and cos directly, `asin`, `atan`, `atan2` through their inverses, on 7,500 inputs
  per function. Agreement to 10^-12 of `hp`'s claimed bound of 2^-464, and to 1.2% of it
  for sin and cos.
- **Identities inside `hp`**: sin^2 + cos^2 = 1, the addition formulas of sin, cos and
  atan, atan(tan x) = x, asin(sin x) = x (2,000 cases each), and Machin's pi against the
  BBP pi: all within 10^-12 of the bound.

`mpmath` is not in the nix shell; nothing was installed. Two errors injected into `hp.py`
(pi off by 2^-72, the sine series cut at 2^-82), both far below what a double can show,
make the check fail.

Findings:

- **Apple's double libm is not within one ulp** for `tan` (up to 2.71 ulp seen, 2.04 at
  tan(-0.969596863), confirmed by the independent implementation) and marginally for
  `acos` next to pi/2 (1.05 ulp). `test/reference.h` assumes one ulp. No verdict changes:
  the band left to `resolve.py` is 32 double ulps wide.
- **`hp.sin_cos` does not keep its stated bound `EPSILON` for large arguments**: it
  subtracts n pi/2 with a pi good to about 2^-500, so its error grows with n, to about
  2^-379 at 2^127 (3.8e25 times `EPSILON`). `resolve.py`'s bracket is then narrower than
  the truth by that much. It does not matter for rounding a float (a wrong decision
  would need the exact value within 2^-379 of a tie), but the comment in `hp.py` is
  wrong for such arguments. Not changed.

### 2. `atan2f` and `fmodf` on structured sets of pairs

```bash
nix develop -c experiments/libm-fast/pairs.sh          # 11 minutes on ten cores
nix develop -c experiments/libm-fast/pairs.sh quick    # every 251st value: 15 s
```

From `src/lf_atan.c`: apart from zeros, infinities and NaNs (a table of constants), the
result of `atan2f` depends on the sign of y, the sign of x, which magnitude is larger,
the two 24-bit significands and the difference of the exponents (subnormals are
normalised into the same form), not on the exponents themselves. That is 58 bits.
`test/host_pairs.c` runs every pair of:

| sweep | pairs, `atan2f` | pairs, `fmodf` |
|---|---:|---:|
| one significand fixed (6 values), the other all 2^23, at 97 exponent differences (every one of -40..40, and 48, 56, 63, 64, 65, 100, 126, 150 either way), both signs of x; `fmodf`: 45 differences | 19,528,679,424 | 9,059,696,640 |
| every pair of the 277 magnitudes 2^-149 .. 2^127 (254 normal exponents, 23 subnormal positions) x 32 x 32 boundary significands x signs | 157,140,992 | 314,281,984 |
| one argument every subnormal and every float of the lowest normal exponent, the other one of 24 values, both orders and signs | 1,610,612,640 | 1,610,612,640 |
| zeros, infinities, eight NaNs against each other and against 1,662 finite values, judged by C99 Annex F written out in the test | 40,032 | 40,032 |
| all 2^32 dividends for the divisors 2 pi, 360, 36000 and 1 | | 17,179,869,184 |
| random pairs (`test/host_binary.c`, its classes) | 20,000,464,225 | 10,000,464,225 |
| total | 41,296,937,313 | 38,164,964,705 |

With the fixed significand 1.0 the quotient takes every 24-bit significand, so the
kernel sees every quotient a power-of-two divisor can produce at every shift.

Results:

- `atan2f`: largest error **0.50218 ulp** (y = 0x3efffc34, x = 0x40ffffff; before: 0.5020
  on 2.2e9 pairs; limit in `run.sh` 0.503). 35,123 near-ties went to `resolve.py`
  (largest error there 0.50000006 ulp); 13,879 quotients exactly half way between two
  subnormals all round down, as they must. No result above the float nearest to pi, no
  wrong sign of zero, no NaN or infinity mismatch, no Annex F mismatch, `atan2f(-y, x) =
  -atan2f(y, x)` bit for bit everywhere, `errno` never touched.
- `fmodf`: bit-identical to the host's `fmodf` on all of them, `errno` = EDOM exactly for
  a zero divisor without a NaN. In particular **every one of the 2^32 dividends** for the
  divisors `wrap_2PI` (2 pi) and `wrap_360` (360) use.
- Five mutants (`atan2f` small-quotient term, subnormal exponent, the two infinity
  constants swapped; `fmodf` last subtraction, subnormal exponent) fail the sweeps.

About 3% of the random `atan2f` pairs repeat pairs of the earlier 2.2e9 run (same
generator, same seeds). Still not all 2^64 pairs.

### 3a. ArduPilot code that could depend on the exact bits

Audit of the code linked into the vehicle (`dabao/out/ap-hal/copter-ramwide/blob.map`:
360 ArduPilot sources; every `jal` to the eight functions in `blob.elf` attributed to its
caller: 46 `sinf`, 63 `cosf`, 9 `tanf`, 6 `asinf`, 9 `acosf`, 8 `atanf`, 37 `atan2f`, 10
`fmodf` call sites; 255 source lines in 51 files read). Paths relative to
`third_party/ardupilot`.

- **Exact equality on a result, tables or caches keyed on a result, stored hashes,
  loops that iterate until a result converges: none** in linked code.
- **Near-singular tests**: `AC_AttitudeControl.cpp:1334` `is_zero(cos_theta)` before a
  division. `is_zero` is `fabsf(x) < FLT_EPSILON`; cos of the three floats nearest pi/2
  is -4.4e-8, 7.5e-8, 1.9e-7, thousands of ulp from the threshold either way: the same
  branch for any result within 0.51 ulp. Every other division by a sine or cosine is
  clamped first (`AC_AttitudeControl.cpp:1238`, `AC_PosControl.cpp:1203`,
  `AC_AttitudeControl_Multi.cpp:384`, `AP_MotorsTri.cpp:272`, `SCurve.cpp:101`).
- **Arguments of `acosf`/`asinf`**: clamped or range-tested wherever they derive from a
  replaced function (`constrain_float` in `AC_AttitudeControl.cpp:961,1070,1076`,
  `AC_AttitudeControl_Multi.cpp:345`, `AP_NavEKF3_MagFusion.cpp:165`, `quaternion.cpp:832`;
  explicit tests in `vector2.cpp:151`, `vector3.cpp:431`, `safe_asin`).
  `AP_Arming_Copter.cpp:600` and `crash_check.cpp:66` pass `cos_roll * cos_pitch`
  unclamped, a product of two values in [-1, 1]. Two calls are unguarded,
  `matrix3.cpp:83` (`to_euler312`: `asinF(c.y)`) and `AP_NavEKF3_core.cpp:519`, but their
  arguments come from quaternion products and the accelerometer, not from a replaced
  function, and the domain handling is the same as newlib's (NaN and EDOM): nothing
  changes there. `matrix3.cpp:83` can give a NaN at roll near +-90 degrees with either
  library; that is ArduPilot's, not ours.
- **`sqrt(1 - x^2)`**: only through `safe_sqrt` or guarded (`AP_AHRS_Backend.cpp:116`,
  `SCurve.cpp:102`).
- **Indices**: angles become OSD arrow and telemetry sector numbers
  (`AP_OSD_Screen.cpp:1434`, `AP_MSP_Telem_Backend.cpp:323`,
  `AP_Frsky_SPort_Passthrough.cpp:628,772`), all behind a modulo or a mask. No proximity
  or avoidance sector code is linked.
- **Range**: `wrap_PI`, `wrap_2PI` and `constrain_float(atan2f(..), -M_PI, M_PI)`
  (`AP_Compass.cpp:2118`) take the float nearest to pi, the largest result of both
  libraries, as they did.
- **What can change**: comparisons of a result with a threshold in the middle of its
  range flip for inputs within one ulp of the threshold, where either branch is valid:
  ground-effect small-angle test (`baro_ground_effect.cpp:52`), "Leaning" pre-arm check
  and crash check (`AP_Arming_Copter.cpp:600`, `crash_check.cpp:66`), super-simple
  heading refresh (`Copter.cpp:873`), EKF yaw-alignment thresholds
  (`AP_NavEKF3_MagFusion.cpp:161,166,1254`), trim limit
  (`AP_InertialSensor.cpp:1380`), compass consistency (`AP_Compass.cpp:2243`), yaw
  saturation of a tricopter (`AP_MotorsTri.cpp:175`), bearing 0 or 2 pi for a target due
  north (`Location.cpp:571`). 3b shows one such flip at work.
- **Compile-time folding**: ArduPilot is compiled without `-fno-builtin`, so GCC already
  folds calls with constant arguments to correctly rounded values
  (`cosf(radians(7.5f))` in `baro_ground_effect.cpp:52`, `cosf(M_PI/4)` in
  `LowPassFilter2p.cpp:60`, the constants of `CompassCalibrator.cpp:546`). The image
  never had results that agree with newlib's bit for bit throughout, and no linked code
  compares a folded value with a run-time value for equality.

### 3b. EKF3 and attitude control: newlib against the replacements

```bash
nix develop -c experiments/libm-fast/diff/run.sh    # one minute
```

The benches of `harness/benches/ardupilot` (the 110 s simulated flight, frame-driven,
deterministic) with a main that prints every output (`diff/ekf3_main.cpp`,
`diff/control_main.cpp`), each linked three times from the same objects: with newlib's
libm, with the four objects ahead of `-lm` as the vehicle links them, and with wrappers
(`diff/libm_wrap.c`) that call both versions on the same argument and count differing
results. The wrapper run prints the same trace as the plain replacement run.

Calls and results that differ from newlib's on the same argument:

| function | EKF3: calls | differ | control: calls | differ |
|---|---:|---:|---:|---:|
| `sinf` | 162,632 | 4,283 (2.6%) | 216,938 | 1,792 (0.8%) |
| `cosf` | 203,242 | 8,694 (4.3%) | 233,746 | 4,647 (2.0%) |
| `asinf` | 44,596 | 117 (0.3%) | 100,801 | 537 (0.5%) |
| `acosf` | 0 | | 50,196 | 1,645 (3.3%) |
| `atan2f` | 135,846 | 25,549 (18.8%) | 166,535 | 36,024 (21.6%) |
| `fmodf` | 55,375 | 0 | 116,131 | 0 |

Every difference is one float; none involves a zero, an infinity, a NaN or `errno`.
`tanf` and `atanf` are not called by these two benches.

**EKF3** (1,089 samples at 10 Hz; largest difference between the two runs):

| phase | attitude, deg | velocity, m/s | position, m | gyro bias, deg/s | accel bias, m/s^2 | covariance diagonal, relative | innovation test ratios |
|---|---:|---:|---:|---:|---:|---:|---:|
| start-up, 0-45 s | 1.1e-6 | 1.5e-8 | 1.2e-7 | 2.4e-7 | 1.5e-11 | 1.5e-5 | 3.2e-7 |
| ground, 45-62 s | 1.7e-7 | 9.3e-9 | 6.0e-8 | 9.2e-9 | 1.2e-9 | 1.6e-6 | 3.2e-7 |
| climb, 62-70 s | 1.4e-7 | 7.5e-9 | 6.0e-8 | 5.8e-9 | 4.7e-10 | 1.5e-6 | 2.0e-7 |
| manoeuvres, 70-110 s | 2.7e-5 | 1.4e-6 | 5.7e-6 | 4.5e-7 | 2.2e-7 | 2.6e-4 | 2.2e-6 |

For scale: the filter's own error against the true trajectory is up to 4.87 degrees,
0.16 m/s and 1.41 m in this flight, and identical to four decimals in both runs. The
outputs differ in their bits from t = 1.1 s on (the first sample). Filter status, fault
bits and the healthy flag are equal in every sample; no measurement is rejected in either
run; the number of fusion events per phase and kind is the same and the largest test
ratios agree to five decimals (0.1376 velocity, 0.1466 position, 0.0390 height, 0.1016
magnetometer).

**Attitude control and motor mixer** (16,000 measured frames at 400 Hz, attitude
prescribed, no feedback from the motors to the vehicle):

| frames | count | PWM differs | largest PWM difference | motor thrust (0..1): largest, median | rate integrators | limit flags differ |
|---|---:|---:|---:|---:|---:|---:|
| all, 70-110 s | 16,000 | 2,391 | 2 us | 1.1e-3, 3.1e-7 | 1.1e-3 | 260 |
| no roll/pitch/yaw limit flag | 9,521 | 261 | 1 us | 4.7e-4, 2.5e-7 | 7.6e-4 | 0 |
| a limit flag set | 6,479 | 2,130 | 2 us | 1.1e-3, 4.3e-5 | 1.1e-3 | 260 |

Attitude targets differ by at most 8.2e-5 degrees and body rate targets by 0.0125 deg/s.
The thrust differences of up to 0.1% of the range do not come from the trigonometry
directly but from a branch: in 40% of these frames a motor sits at a limit, the mixer
then decides its limit flags by comparing quantities that are equal up to rounding
(`AP_MotorsMatrix.cpp:360` and following), and the flags freeze the rate controllers'
integrators. A one-float difference flips a flag in 260 frames, the integrator of one run
moves one step (1.5e-4) and the other's does not; the difference goes up and down in such
steps and returns to rounding level when the saturation ends (seen at 98.25 s). This is
the "either branch is valid" case of 3a; in the bench nothing feeds the motors back into
the attitude, so the integrators are not pulled together as a flying vehicle's are.

Not covered: these are the isolated benches, not the vehicle image; position control,
navigation and the DCM fallback are not in them.

### 4. Every input on the real chip

`board/` builds blobs for `fcbench x` that run the vehicle's objects on all 2^32 inputs
of the six one-argument functions and on 2^31 pairs and an edge grid of `atan2f` and
`fmodf`, and print a hash per 2^26 inputs (2^25 pairs); `board/expected.txt` holds the
expected hashes from the host build, `board/check.py` compares a captured log. In QEMU
the first part of every function matches, from SRAM and in place, and a blob with a
broken `asinf`/`acosf` is reported as failed. **Not run on a board.** To run it (22 to 45
minutes per function, 3 h 50 min for all), with the board in boot1's UF2 mode:

```bash
nix develop -c experiments/libm-fast/board/build.sh
caffeinate -i experiments/libm-fast/board/run-on-board.sh sinf /dev/cu.usbmodem<serial>
```

and likewise `cosf`, `tanf`, `asinf`, `acosf`, `atanf`, `atan2f`, `fmodf`, or `all`.
`board/README.md` has the details, the expected duration per function and how to read a
failure.

## Symbols and how to link

The vehicle image (`dabao/out/ap-hal/copter-ramwide/blob.elf`) calls the eight functions
from 46 (`sinf`), 63 (`cosf`), 9 (`tanf`), 6 (`asinf`), 9 (`acosf`), 8 (`atanf`), 37
(`atan2f`) and 10 (`fmodf`) call sites.

| object | defines | needs |
|---|---|---|
| `softfloat_libm_trig.o` | `sinf`, `cosf`, `tanf` | nothing |
| `softfloat_libm_asin.o` | `asinf`, `acosf` | `__errno` (newlib libc, already in the image) |
| `softfloat_libm_atan.o` | `atanf`, `atan2f` | nothing |
| `softfloat_libm_fmod.o` | `fmodf` | `__errno` |

To use them in a build:

1. Compile the four `src/lf_*.c` with the project's flags plus `-fno-builtin`:
   `riscv32-none-elf-gcc -march=rv32imac_zicsr -mabi=ilp32 -O2 -ffunction-sections
   -fdata-sections -fno-builtin -Isrc -c src/lf_trig.c -o softfloat_libm_trig.o` (and
   `lf_asin`, `lf_atan`, `lf_fmod` likewise).
2. **Add** the four objects to the link as objects, anywhere before `-lm`. In
   `ap_hal_baochip/build.sh` that means writing them to `$work/obj/` under the names
   above: they match the `*softfloat_*.o` pattern of `estimator_code`, so the RAM-code
   builds copy their code to RAM with the rest of the soft float (their tables are
   `.rodata` and stay where libm's tables are).
3. Nothing to remove. `libm.a` is an archive: its members are pulled in only for
   symbols that are still undefined, and these eight are defined by then. `run.sh` links
   an image that calls only these eight and fails if its map names any member of
   `libm.a`.

After linking, `blob.map` must show the eight symbols in the four objects, and these 17
members of `libm.a` must be gone (derived from the current `blob.map` and the symbol
tables of `libm.a`, not from a vehicle link): `sf_sin`, `sf_cos`, `sf_tan`, `sf_atan`,
`wf_asin`, `wf_acos`, `wf_atan2`, `wf_fmod` (the eight functions), and `kf_sin`
(`__kernel_sinf`), `kf_cos` (`__kernel_cosf`), `kf_tan` (`__kernel_tanf`), `ef_rem_pio2`
(`__ieee754_rem_pio2f`), `kf_rem_pio2` (`__kernel_rem_pio2f`), `ef_asin`
(`__ieee754_asinf`), `ef_acos` (`__ieee754_acosf`), `ef_atan2` (`__ieee754_atan2f`),
`ef_fmod` (`__ieee754_fmodf`), which nothing references any more. Everything else stays:
`__ieee754_sqrtf` (still used by `sqrtf` and `powf`), `scalbnf`, `floorf`, `fabsf`, and
the double-precision `sin`, `cos`, `asin`, `atan2`, `pow`, `sqrt`, `floor` with their
kernels (the simulation's scenario and a few rare callers use them).

The objects are independent of `experiments/softfloat-fast` (`__divsf3`, `sqrtf`,
`__ieee754_sqrtf`): different symbols, no call in either direction; both can be linked.

## Not replaced

`sincosf` is not in the image. `fminf` (734 instructions per loop), `fmaxf` (239), `expf`,
`logf`, `powf`, `floorf`, `ceilf`, `roundf` are below 1,000 instructions per loop each
(`loop-count-tables.md`; `floorf`, `ceilf`, `roundf`, `powf` do not appear in the flight
loop at all) and were left alone. `sqrtf` belongs to `experiments/softfloat-fast`.

## Not verified

- Nothing was linked into a vehicle image or run on a board; the per-loop saving and the
  list of libm members that drop out are derived, not observed.
- Cycles per call (multiplier stalls, table loads from `.rodata`) are unknown.
- `atan2f` and `fmodf` were tested on 4.1e10 and 3.8e10 pairs (Acceptance checks, 2), not
  on all 2^64.
- newlib's own accuracy was not measured; "differs from newlib" says nothing about which
  of the two is nearer in a given case beyond the 0.508 ulp bound of the replacements.
- The host reference is Apple's double-precision libm, which is within 0.85 ulp of a
  double for sin, cos, asin, atan and atan2 but up to 2.7 ulp off for tan (Acceptance
  checks, 1); the 512-bit arithmetic of `tools/hp.py` re-decides only the near-ties.
- The exhaustive run on the chip (Acceptance checks, 4) is prepared, not run.
