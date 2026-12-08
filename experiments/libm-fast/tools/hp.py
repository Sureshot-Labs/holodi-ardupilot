"""High-precision reference arithmetic for the libm-fast experiment.

Fixed point on Python integers: a value v is the integer round(v * 2^BITS).
Every function is accurate to far better than 2^-(BITS - 40) absolute for the
arguments used here, which is what the table generator and the tie resolver
need. Only the standard library is used.
"""

import math
from fractions import Fraction

BITS = 512
ONE = 1 << BITS
# Absolute error bound claimed for every result below.
EPSILON = Fraction(1, 1 << (BITS - 48))


def to_fixed(value: Fraction | int) -> int:
    """Round a rational down to fixed point."""
    value = Fraction(value)
    return (value.numerator << BITS) // value.denominator


def to_fraction(fixed: int) -> Fraction:
    """Exact rational value of a fixed-point number."""
    return Fraction(fixed, ONE)


def fmul(a: int, b: int) -> int:
    """Product of two fixed-point numbers."""
    return (a * b) >> BITS


def fdiv(a: int, b: int) -> int:
    """Quotient of two fixed-point numbers."""
    return (a << BITS) // b


def fsqrt(a: int) -> int:
    """Square root of a fixed-point number."""
    return math.isqrt(a << BITS)


def _atan_series(t: int) -> int:
    """atan(t) for |t| well below 1, by its Taylor series."""
    square = fmul(t, t)
    power = t
    total = 0
    k = 0
    while power:
        term = power // (2 * k + 1)
        total += -term if k & 1 else term
        power = fmul(power, square)
        k += 1
    return total


PI = 4 * (4 * _atan_series(ONE // 5) - _atan_series(ONE // 239))
HALF_PI = PI // 2


def atan(t: int) -> int:
    """atan(t) for t >= 0."""
    if t > ONE:
        return HALF_PI - atan(fdiv(ONE, t))
    halvings = 4
    for _ in range(halvings):
        t = fdiv(t, ONE + fsqrt(ONE + fmul(t, t)))
    return _atan_series(t) << halvings


def atan2(y: Fraction, x: Fraction) -> int:
    """atan2(y, x) for rationals, not both zero."""
    if x == 0:
        return HALF_PI if y > 0 else -HALF_PI
    base = atan(to_fixed(abs(y) / abs(x)))
    if x < 0:
        base = PI - base
    return base if y >= 0 else -base


def sin_cos(x: Fraction) -> tuple[int, int]:
    """(sin x, cos x) for a rational x of any size below 2^130."""
    quadrant = round(x / to_fraction(HALF_PI))
    reduced = to_fixed(x) - quadrant * HALF_PI
    negative = reduced < 0
    reduced = abs(reduced)
    sine = 0
    cosine = 0
    term = ONE  # reduced^k / k!
    k = 0
    while term:
        signed = -term if k & 2 else term
        if k & 1:
            sine += signed
        else:
            cosine += signed
        k += 1
        term = fmul(term, reduced) // k
    if negative:
        sine = -sine
    quadrant &= 3
    if quadrant == 0:
        return sine, cosine
    if quadrant == 1:
        return cosine, -sine
    if quadrant == 2:
        return -sine, -cosine
    return -cosine, sine


def asin(x: int) -> int:
    """asin(x) for 0 <= x <= 1."""
    if x >= ONE:
        return HALF_PI
    return atan(fdiv(x, fsqrt(ONE - fmul(x, x))))


def round_to_float_bits(value: Fraction) -> int:
    """Bit pattern of the IEEE-754 single nearest to value (ties to even)."""
    sign = 0x80000000 if value < 0 else 0
    value = abs(value)
    if value == 0:
        return sign
    exponent = value.numerator.bit_length() - value.denominator.bit_length()
    if Fraction(2) ** exponent > value:
        exponent -= 1
    exponent = max(exponent, -126)
    scaled = value / Fraction(2) ** (exponent - 23)
    mantissa = scaled.numerator // scaled.denominator
    remainder = scaled - mantissa
    if remainder > Fraction(1, 2) or (remainder == Fraction(1, 2) and mantissa & 1):
        mantissa += 1
    if mantissa >= 1 << 24:
        mantissa >>= 1
        exponent += 1
    if exponent > 127:
        return sign | 0x7F800000
    if mantissa < 1 << 23:
        return sign | mantissa
    return sign | ((exponent + 127) << 23) | (mantissa - (1 << 23))


def float_bits_to_fraction(bits: int) -> Fraction:
    """Exact value of a finite IEEE-754 single given by its bit pattern."""
    exponent = (bits >> 23) & 0xFF
    mantissa = bits & 0x7FFFFF
    if exponent == 0:
        magnitude = Fraction(mantissa, 1 << 149)
    else:
        magnitude = Fraction(mantissa | 0x800000) * Fraction(2) ** (exponent - 150)
    return -magnitude if bits >> 31 else magnitude
