"""Settle the roundings the host tests could not decide in double precision.

Usage: resolve.py <uncertain-file>...

Each line of an input file is "<function> <abits> <bbits> <resultbits>" (hex;
one-argument functions have bbits 0; atan2f has y then x): an input whose
double-precision reference lies within 2^-24 ulp of the middle between two
floats, with the result the routine under test returned. The exact value is
bracketed with tools/hp.py (hundreds of bits) and rounded; per function one
line is printed:

    RESOLVED function=<f> cases=<n> not_nearest=<n> max_ulp=<largest error>
"""

import sys
from collections import defaultdict
from fractions import Fraction
from pathlib import Path

import hp

TINY = Fraction(1, 1 << 40)


def fixed_bracket(fixed: int) -> tuple[Fraction, Fraction]:
    """The interval a fixed-point result of hp stands for."""
    value = hp.to_fraction(fixed)
    return value - hp.EPSILON, value + hp.EPSILON


def unary_bracket(function: str, x: Fraction) -> tuple[Fraction, Fraction]:
    """An open interval that contains function(x), for x >= 0."""
    cube = x**3
    if function == "sinf":
        return (x - cube / 6, x) if x < TINY else fixed_bracket(hp.sin_cos(x)[0])
    if function == "cosf":
        return fixed_bracket(hp.sin_cos(x)[1])
    if function == "tanf":
        if x < TINY:
            return x, x + cube
        sine, cosine = hp.sin_cos(x)
        return fixed_bracket(hp.fdiv(sine, cosine))
    if function == "asinf":
        return (x, x + cube) if x < TINY else fixed_bracket(hp.asin(hp.to_fixed(x)))
    if function == "acosf":
        return fixed_bracket(hp.HALF_PI - hp.asin(hp.to_fixed(x)))
    if function == "atanf":
        return (x - cube / 3, x) if x < TINY else fixed_bracket(hp.atan(hp.to_fixed(x)))
    raise SystemExit(f"unknown function {function}")


def bracket(function: str, a_bits: int, b_bits: int) -> tuple[Fraction, Fraction]:
    """An open interval that contains the exact result, signed."""
    a = hp.float_bits_to_fraction(a_bits)
    if function == "atan2f":
        x = hp.float_bits_to_fraction(b_bits)
        quotient = abs(a) / abs(x)
        if x > 0 and quotient < TINY:
            low, high = quotient - quotient**3 / 3, quotient
        else:
            low, high = fixed_bracket(hp.atan2(abs(a), x))
        return (-high, -low) if a < 0 else (low, high)
    if function == "acosf":
        if a < 0:
            low, high = fixed_bracket(hp.HALF_PI + hp.asin(hp.to_fixed(-a)))
            return low, high
        return unary_bracket(function, a)
    low, high = unary_bracket(function, abs(a))
    if function == "cosf" or a >= 0:
        return low, high
    return -high, -low


def resolve(function: str, a_bits: int, b_bits: int, result_bits: int) -> tuple[bool, float]:
    """(result is the nearest float, its error in ulp of the exact value's binade)."""
    low, high = bracket(function, a_bits, b_bits)
    middle = (low + high) / 2
    # The exact value is strictly inside (low, high): an end that is itself a
    # rounding boundary is harmless as long as the inside rounds one way.
    nearest = hp.round_to_float_bits(middle)
    for probe in ((3 * low + high) / 4, (low + 3 * high) / 4):
        if hp.round_to_float_bits(probe) != nearest:
            raise SystemExit(f"{function} {a_bits:08x} {b_bits:08x}: bracket too wide to round")
    magnitude = abs(middle)
    exponent = magnitude.numerator.bit_length() - magnitude.denominator.bit_length()
    if Fraction(2) ** exponent > magnitude:
        exponent -= 1
    ulp = Fraction(2) ** (max(exponent, -126) - 23)
    error = abs(hp.float_bits_to_fraction(result_bits) - middle) / ulp
    return result_bits == nearest, float(error)


def main() -> None:
    """Resolve every line of the files given on the command line."""
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    cases: dict[str, set[tuple[int, int, int]]] = defaultdict(set)
    for path in sys.argv[1:]:
        for line in Path(path).read_text().splitlines():
            function, a_bits, b_bits, result_bits = line.split()
            cases[function].add((int(a_bits, 16), int(b_bits, 16), int(result_bits, 16)))
    for function, inputs in sorted(cases.items()):
        not_nearest = 0
        max_ulp = 0.0
        for a_bits, b_bits, result_bits in sorted(inputs):
            is_nearest, error = resolve(function, a_bits, b_bits, result_bits)
            not_nearest += not is_nearest
            max_ulp = max(max_ulp, error)
        print(
            f"RESOLVED function={function} cases={len(inputs)} not_nearest={not_nearest} "
            f"max_ulp={max_ulp:.9f}"
        )


if __name__ == "__main__":
    main()
