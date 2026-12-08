"""Check the reference arithmetic of tools/hp.py and tools/resolve.py.

Usage: check_hp.py [inputs-per-function]      (default 25000)

tools/resolve.py re-decides the roundings a double cannot, with the 512-bit
fixed-point functions of tools/hp.py. This script checks those functions in
three independent ways and exits 1 if one of them fails:

1. LIBM: for random float arguments of every function (the hard regions
   included: next to multiples of pi/2, tiny, next to +-1 for asinf and
   acosf, large up to 2^127), the bracket resolve.py computes must contain the
   host's double-precision libm result to within TOLERANCE_ULP of a double.

   Tolerance: the bracket is 2^-464 wide, so a correct hp differs from the
   double by no more than the libm's own error. Measured on 300,000 inputs
   per function with Apple's libm (macOS 27): at most 0.85 ulp for sin, cos,
   asin, atan and atan2, 1.05 ulp for acos (next to pi/2) and 2.71 ulp for
   tan (2.04 at tan(-0.969596863), confirmed by the independent
   implementation of part 2). So the libm is not within one ulp everywhere,
   and the tolerance is 2 ulp, 4 ulp for tanf. What the host tests need from
   the double is far less: test/reference.h leaves every result within 2^-24
   of a float ulp of a tie, which is 32 double ulps, to resolve.py, so a
   reference that is 4 ulp off decides the same, and an error of hp large
   enough to change a decision of resolve.py is 8 to 16 times the tolerance.

2. SECOND: an independent implementation of sin and cos in this file (768
   bits; pi from the Bailey-Borwein-Plouffe series instead of Machin's
   formula, argument halving and the double-angle formulas instead of one
   Taylor series) against hp: sin and cos directly, and every inverse function
   through it (sin(asin x) = x, tan(atan t) = t, the direction of
   atan2(y, x)), each to hp's own claimed bound EPSILON times the condition of
   the check. For sin and cos of large arguments hp does not keep that bound:
   it subtracts n pi/2 with a pi that is good to about 2^-500, so its error
   grows with n. The check allows EPSILON + n 2^-500 there and prints the
   largest error seen (in units of EPSILON) as large_args_second_max_eps.

3. IDENTITY: identities inside hp's own arithmetic: sin^2 + cos^2 = 1, the
   addition formulas of sin, cos and atan, atan(tan x) = x and asin(sin x) = x.

Only the standard library is used.
"""

import math
import os
import random
import struct
import sys
from fractions import Fraction
from multiprocessing import Pool

import hp
import resolve

TOLERANCE_ULP = {"tanf": 4}  # every other function: DEFAULT_TOLERANCE_ULP
DEFAULT_TOLERANCE_ULP = 2
PI_ERROR = Fraction(1, 1 << 500)  # bound taken for the error of hp.HALF_PI
SEED = 0x1F2E3D4C
FUNCTIONS = ("sinf", "cosf", "tanf", "asinf", "acosf", "atanf", "atan2f")
SECOND_SHARE = 10  # every 10th input also goes through the checks of part 2
IDENTITY_CASES = 2000

# ---- independent sin and cos ------------------------------------------------

BITS2 = 768
ONE2 = 1 << BITS2
HALVINGS = 8


def _bbp_pi() -> int:
    """Pi as a BITS2 fixed-point number, by the Bailey-Borwein-Plouffe series."""
    guard = 32
    scale = 1 << (BITS2 + guard)
    total = 0
    for k in range((BITS2 + guard) // 4 + 2):
        term = (
            4 * scale // (8 * k + 1)
            - 2 * scale // (8 * k + 4)
            - scale // (8 * k + 5)
            - scale // (8 * k + 6)
        )
        total += term >> (4 * k)
    return total >> guard


PI2 = _bbp_pi()
HALF_PI2 = PI2 >> 1


def sin_cos2(x: Fraction) -> tuple[Fraction, Fraction]:
    """(sin x, cos x), good to about 2^-(BITS2 - 150) for |x| < 2^130."""
    quadrant = round(x * ONE2 / HALF_PI2)
    reduced = ((x.numerator << BITS2) // x.denominator) - quadrant * HALF_PI2
    negative = reduced < 0
    small = abs(reduced) >> HALVINGS
    # Taylor series of sin and of 1 - cos for the halved argument.
    sine = 0
    versine = 0
    term = small
    k = 1
    while term:
        signed = -term if (k // 2) & 1 else term
        if k & 1:
            sine += signed
        else:
            versine -= signed
        k += 1
        term = ((term * small) >> BITS2) // k
    for _ in range(HALVINGS):
        # sin 2a = 2 sin a cos a, 1 - cos 2a = 2 sin^2 a.
        sine, versine = (2 * sine * (ONE2 - versine)) >> BITS2, (2 * sine * sine) >> BITS2
    cosine = ONE2 - versine
    if negative:
        sine = -sine
    rotated = (
        (sine, cosine),
        (cosine, -sine),
        (-sine, -cosine),
        (-cosine, sine),
    )[quadrant & 3]
    return Fraction(rotated[0], ONE2), Fraction(rotated[1], ONE2)


# ---- inputs -------------------------------------------------------------------


def bits_of(value: float) -> int:
    """Bit pattern of the single nearest to a double."""
    return struct.unpack("<I", struct.pack("<f", value))[0]


def finite_bits(rng: random.Random) -> int:
    """A uniformly random bit pattern of a finite single."""
    while True:
        bits = rng.getrandbits(32)
        if bits & 0x7F800000 != 0x7F800000:
            return bits


def signed(rng: random.Random, magnitude_bits: int) -> int:
    return (magnitude_bits & 0x7FFFFFFF) | (rng.getrandbits(1) << 31)


def trig_input(rng: random.Random, index: int) -> int:
    region = index % 10
    if region < 2:
        return finite_bits(rng)
    if region < 4:
        return bits_of(rng.uniform(-math.pi, math.pi))
    if region < 6:
        # Within three floats of a multiple of pi/2, up to 2^20 pi/2 ...
        multiple = rng.randrange(1, 1 << rng.randrange(1, 21))
        return signed(rng, bits_of(multiple * math.pi / 2) + rng.randrange(-3, 4))
    if region == 6:
        # ... and the floats that come closest to one: |x| = m 2^e near k pi/2
        # for a large k, found by scanning a few thousand neighbours.
        start = finite_bits(rng) & 0x7FFFFFFF | 0x40000000
        best = min(
            range(start, start + 2000),
            key=lambda b: abs(math.remainder(float(hp.float_bits_to_fraction(b)), math.pi / 2)),
        )
        return signed(rng, min(best, 0x7F7FFFFF))
    if region == 7:
        return signed(rng, rng.randrange(1, 0x39800000))  # below 2^-12, subnormals too
    if region == 8:
        return signed(rng, rng.randrange(0x4B800000, 0x7F800000))  # 2^24 and above
    return bits_of(rng.uniform(-1000.0, 1000.0))


def unit_input(rng: random.Random, index: int) -> int:
    region = index % 10
    if region < 4:
        return bits_of(rng.uniform(-1.0, 1.0))
    if region < 7:
        return signed(rng, 0x3F800000 - rng.randrange(0, 1 << rng.randrange(1, 14)))
    if region == 7:
        return signed(rng, rng.randrange(1, 0x39800000))
    if region == 8:
        return signed(rng, 0x3F000000 + rng.randrange(-4096, 4097))
    return signed(rng, rng.randrange(1, 0x3F800001))


def atan_input(rng: random.Random, index: int) -> int:
    region = index % 10
    if region < 3:
        return finite_bits(rng)
    if region < 5:
        return bits_of(rng.uniform(-1.0, 1.0))
    if region < 7:
        return signed(rng, 0x3F800000 + rng.randrange(-4096, 4097))
    if region == 7:
        return signed(rng, rng.randrange(1, 0x39800000))
    if region == 8:
        return signed(rng, rng.randrange(0x4B800000, 0x7F800000))
    return bits_of(rng.uniform(-16.0, 16.0))


def atan2_input(rng: random.Random, index: int) -> tuple[int, int]:
    region = index % 10
    if region < 3:
        return finite_bits(rng), finite_bits(rng)
    if region < 6:
        return bits_of(rng.uniform(-1.0, 1.0)), bits_of(rng.uniform(-1.0, 1.0))
    if region == 6:
        x = finite_bits(rng)
        return signed(rng, max((x & 0x7FFFFFFF) + rng.randrange(-3, 4), 1)), x
    if region == 7:
        return bits_of(rng.uniform(-0.1, 0.1)), bits_of(rng.uniform(0.5, 1.5))
    if region == 8:
        return signed(rng, rng.randrange(1, 0x0D000000)), signed(rng, rng.randrange(1, 0x0D000000))
    # Exponents close to each other anywhere in the range.
    x = finite_bits(rng)
    exponent = min(max(((x >> 23) & 0xFF) + rng.randrange(-30, 31), 0), 254)
    return signed(rng, (exponent << 23) | rng.getrandbits(23) | (exponent == 0)), x


def make_input(function: str, rng: random.Random, index: int) -> tuple[int, int]:
    if function == "atan2f":
        y, x = atan2_input(rng, index)
        if x & 0x7FFFFFFF == 0 and y & 0x7FFFFFFF == 0:
            x |= 1
        return y, x
    if function in ("sinf", "cosf", "tanf"):
        return trig_input(rng, index), 0
    if function in ("asinf", "acosf"):
        return unit_input(rng, index), 0
    return atan_input(rng, index), 0


# ---- part 1 and 2 ---------------------------------------------------------------

LIBM = {
    "sinf": math.sin,
    "cosf": math.cos,
    "tanf": math.tan,
    "asinf": math.asin,
    "acosf": math.acos,
    "atanf": math.atan,
}


def libm_error_ulp(function: str, a_bits: int, b_bits: int) -> Fraction:
    """How far the double libm result lies outside resolve's bracket, in double ulps."""
    a = float(hp.float_bits_to_fraction(a_bits))
    if function == "atan2f":
        double = math.atan2(a, float(hp.float_bits_to_fraction(b_bits)))
    else:
        double = LIBM[function](a)
    low, high = resolve.bracket(function, a_bits, b_bits)
    if low > high:
        raise SystemExit(f"{function} {a_bits:08x} {b_bits:08x}: bracket is inverted")
    value = Fraction(double)
    outside = max(low - value, value - high, Fraction(0))
    return outside / Fraction(math.ulp(double))


def second_error(function: str, a_bits: int, b_bits: int) -> Fraction:
    """Disagreement of hp with the independent sin and cos, in units of hp.EPSILON
    times the condition of the check (so anything above 1 breaks hp's claim)."""
    a = hp.float_bits_to_fraction(a_bits)
    magnitude = abs(a)
    if function in ("sinf", "cosf", "tanf"):
        sine, cosine = (hp.to_fraction(v) for v in hp.sin_cos(magnitude))
        sine2, cosine2 = sin_cos2(magnitude)
        return max(abs(sine - sine2), abs(cosine - cosine2)) / hp.EPSILON
    if function in ("asinf", "acosf"):
        angle = hp.to_fraction(hp.asin(hp.to_fixed(magnitude)))
        sine2, cosine2 = sin_cos2(angle)
        # d(sin)/d(angle) = cos(angle); to_fixed rounds the argument by 2^-512.
        return abs(sine2 - magnitude) / (hp.EPSILON * max(abs(cosine2), Fraction(1, 1 << 40)))
    if function == "atanf":
        angle = hp.to_fraction(hp.atan(hp.to_fixed(magnitude)))
        sine2, cosine2 = sin_cos2(angle)
        return abs(sine2 - magnitude * cosine2) / (hp.EPSILON * (1 + magnitude))
    x = hp.float_bits_to_fraction(b_bits)
    angle = hp.to_fraction(hp.atan2(magnitude, x))
    sine2, cosine2 = sin_cos2(angle)
    if sine2 < 0 or (cosine2 > 0) != (x > 0) and x != 0:
        return Fraction(1 << 600)  # wrong quadrant
    # x sin(angle) - y cos(angle) = hypot(x, y) sin(angle error); the quotient
    # y / x is rounded to 2^-512 before the arc tangent.
    scale = max(abs(x), magnitude)
    relative_rounding = Fraction(1, hp.ONE) * abs(x) / max(magnitude, Fraction(1, 1 << 200))
    return abs(x * sine2 - magnitude * cosine2) / (scale * (hp.EPSILON + relative_rounding))


def run_function(job: tuple[str, int, int, int]) -> dict:
    function, first, count, stride = job
    worst_ulp = Fraction(0)
    worst_ulp_input = (0, 0)
    worst_second = Fraction(0)
    worst_second_input = (0, 0)
    worst_second_large = Fraction(0)
    seconds = 0
    for index in range(first, count, stride):
        # One generator per input: the inputs do not depend on the number of processes.
        rng = random.Random(f"{SEED}-{function}-{index}")
        a_bits, b_bits = make_input(function, rng, index)
        error = libm_error_ulp(function, a_bits, b_bits)
        if error > worst_ulp:
            worst_ulp, worst_ulp_input = error, (a_bits, b_bits)
        if index % SECOND_SHARE == 0 or index % 10 in (6, 8):
            seconds += 1
            error = second_error(function, a_bits, b_bits)
            if function in ("sinf", "cosf", "tanf"):
                # The error hp's argument reduction may add (see the module docstring).
                quadrant = round(abs(hp.float_bits_to_fraction(a_bits)) * 2 / math.pi)
                if quadrant >= 1 << 24:
                    worst_second_large = max(worst_second_large, error)
                error /= 1 + quadrant * PI_ERROR / hp.EPSILON
            if error > worst_second:
                worst_second, worst_second_input = error, (a_bits, b_bits)
    return {
        "function": function,
        "inputs": len(range(first, count, stride)),
        "worst_ulp": worst_ulp,
        "worst_ulp_input": worst_ulp_input,
        "seconds": seconds,
        "worst_second": worst_second,
        "worst_second_input": worst_second_input,
        "worst_second_large": worst_second_large,
    }


# ---- part 3 -----------------------------------------------------------------------


def identities() -> tuple[int, dict[str, Fraction]]:
    """Largest violation of each identity, in units of hp.EPSILON times its condition."""
    rng = random.Random(SEED)
    worst: dict[str, Fraction] = {}

    def note(name: str, error: Fraction, condition: Fraction | int = 1) -> None:
        worst[name] = max(worst.get(name, Fraction(0)), error / (hp.EPSILON * condition))

    for index in range(IDENTITY_CASES):
        limit = (Fraction(3, 2), Fraction(100), Fraction(1 << 30))[index % 3]
        a = Fraction(rng.getrandbits(80), 1 << 80) * limit
        b = Fraction(rng.getrandbits(80), 1 << 80) * limit
        sin_a, cos_a = (hp.to_fraction(v) for v in hp.sin_cos(a))
        sin_b, cos_b = (hp.to_fraction(v) for v in hp.sin_cos(b))
        sin_sum, cos_sum = (hp.to_fraction(v) for v in hp.sin_cos(a + b))
        note("sin^2+cos^2=1", abs(sin_a * sin_a + cos_a * cos_a - 1), 2)
        note("sin(a+b)", abs(sin_sum - (sin_a * cos_b + cos_a * sin_b)), 3)
        note("cos(a+b)", abs(cos_sum - (cos_a * cos_b - sin_a * sin_b)), 3)
        # Inverses on (0, 1.5): atan(tan x) = x and asin(sin x) = x.
        x = Fraction(rng.getrandbits(80), 1 << 80) * Fraction(3, 2)
        sine, cosine = hp.sin_cos(x)
        tangent = hp.fdiv(sine, cosine)
        # tan's error is EPSILON (1 + tan^2) and atan divides it by the same.
        note("atan(tan x)=x", abs(hp.to_fraction(hp.atan(tangent)) - x), 4)
        # asin's derivative is 1 / cos x >= 1, at most 14.2 at x = 1.5.
        note("asin(sin x)=x", abs(hp.to_fraction(hp.asin(sine)) - x), 32)
        # atan s + atan t = atan((s + t) / (1 - s t)) for s t < 1.
        s = Fraction(rng.getrandbits(80), 1 << 80)
        t = Fraction(rng.getrandbits(80), 1 << 80) * Fraction(15, 16)
        combined = hp.atan(hp.to_fixed((s + t) / (1 - s * t)))
        both = hp.atan(hp.to_fixed(s)) + hp.atan(hp.to_fixed(t))
        note("atan s+atan t", abs(hp.to_fraction(combined - both)), 3)
    note("pi (Machin against BBP)", abs(hp.to_fraction(hp.PI) - Fraction(PI2, ONE2)))
    return IDENTITY_CASES, worst


def main() -> None:
    per_function = int(sys.argv[1]) if len(sys.argv) > 1 else 25000
    processes = os.cpu_count() or 1
    jobs = [(f, first, per_function, processes) for f in FUNCTIONS for first in range(processes)]
    with Pool(processes) as pool:
        results = pool.map(run_function, jobs, chunksize=1)
        cases, worst_identity = pool.apply(identities)
    failed = False
    for function in FUNCTIONS:
        parts = [r for r in results if r["function"] == function]
        by_ulp = max(parts, key=lambda r: r["worst_ulp"])
        by_second = max(parts, key=lambda r: r["worst_second"])
        large = max(r["worst_second_large"] for r in parts)
        tolerance = TOLERANCE_ULP.get(function, DEFAULT_TOLERANCE_ULP)
        ok = by_ulp["worst_ulp"] <= tolerance and by_second["worst_second"] <= 1
        failed |= not ok
        large_text = f" large_args_second_max_eps={float(large):.3g}" if large else ""
        print(
            f"HP function={function} inputs={sum(r['inputs'] for r in parts)} "
            f"libm_outside_bracket_max_ulp={float(by_ulp['worst_ulp']):.4f} "
            f"at={by_ulp['worst_ulp_input'][0]:08x},{by_ulp['worst_ulp_input'][1]:08x} "
            f"tolerance_ulp={tolerance} "
            f"second_inputs={sum(r['seconds'] for r in parts)} "
            f"second_max_eps={float(by_second['worst_second']):.3g}{large_text} "
            f"{'ok' if ok else 'FAILED'}"
        )
    for name, error in worst_identity.items():
        ok = error <= 1
        failed |= not ok
        print(
            f"HP identity={name!r} cases={cases} max_eps={float(error):.3g} "
            f"{'ok' if ok else 'FAILED'}"
        )
    if failed:
        raise SystemExit("error: the reference arithmetic disagrees; see the FAILED lines")


if __name__ == "__main__":
    main()
