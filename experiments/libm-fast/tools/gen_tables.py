"""Generate src/lf_gen.h: every constant and table of the integer libm routines.

Usage: gen_tables.py <output-dir>

Only integer and rational arithmetic is used (tools/hp.py), so the output is
the same on every machine. Each polynomial is the interpolant of its function
at Chebyshev nodes, which is within a small factor of the best polynomial; the
header records the error of the rounded coefficients, measured on a grid.
"""

import math
import sys
from collections.abc import Callable
from fractions import Fraction
from pathlib import Path

import hp

Series = Callable[[int], Fraction]

# Largest z = r^2 of the sin/cos kernels: (pi/4)^2 with a margin for the
# reduced argument's own error.
TRIG_Z_MAX = Fraction(6170, 10000)
ASIN_Z_MAX = Fraction(1, 4)
ATAN_SMALL_Z_MAX = Fraction(1, 256)
ATAN_FIRST_INTERVAL = 2
ATAN_LAST_INTERVAL = 64
GRID_POINTS = 400


def series_value(coefficient: Series, z: Fraction) -> Fraction:
    """Sum of coefficient(k) z^k, to the precision of hp."""
    z_fixed = hp.to_fixed(z)
    power = hp.ONE
    total = 0
    k = 0
    while power:
        c = coefficient(k)
        total += power * c.numerator // c.denominator
        power = hp.fmul(power, z_fixed)
        k += 1
    return hp.to_fraction(total)


def chebyshev_nodes(lo: Fraction, hi: Fraction, count: int) -> list[Fraction]:
    """Chebyshev nodes of [lo, hi] as exact rationals (rounded from floats)."""
    nodes = []
    for j in range(count):
        unit = Fraction(math.cos(math.pi * (2 * j + 1) / (2 * count)))
        nodes.append((lo + hi) / 2 + (hi - lo) / 2 * unit)
    return nodes


def interpolate(nodes: list[Fraction], values: list[Fraction]) -> list[Fraction]:
    """Monomial coefficients of the polynomial through (nodes, values)."""
    count = len(nodes)
    divided = list(values)
    for level in range(1, count):
        for i in range(count - 1, level - 1, -1):
            divided[i] = (divided[i] - divided[i - 1]) / (nodes[i] - nodes[i - level])
    coefficients = [Fraction(0)] * count
    for i in range(count - 1, -1, -1):
        # coefficients = coefficients * (x - nodes[i]) + divided[i]
        shifted = [Fraction(0)] + coefficients[:-1]
        coefficients = [s - nodes[i] * c for s, c in zip(shifted, coefficients, strict=True)]
        coefficients[0] += divided[i]
    return coefficients


def fit_series(coefficient: Series, z_max: Fraction, degree: int) -> list[Fraction]:
    """Near-minimax polynomial of the given degree for a power series on [0, z_max]."""
    nodes = chebyshev_nodes(Fraction(0), z_max, degree + 1)
    return interpolate(nodes, [series_value(coefficient, z) for z in nodes])


def scaled(coefficients: list[Fraction], scales: list[int]) -> list[int]:
    """Magnitudes rounded to the fixed-point scale of each coefficient."""
    return [round(abs(c) * (1 << q)) for c, q in zip(coefficients, scales, strict=True)]


def error_bits(coefficient: Series, z_max: Fraction, ints: list[int], scales: list[int]) -> float:
    """-log2 of the largest error of the rounded polynomial on a grid (exact evaluation)."""
    signs = [1 if coefficient(k) > 0 else -1 for k in range(len(ints))]
    worst = Fraction(0)
    for i in range(GRID_POINTS + 1):
        z = z_max * i / GRID_POINTS
        value = sum(
            (
                s * Fraction(c, 1 << q) * z**k
                for k, (s, c, q) in enumerate(zip(signs, ints, scales))
            ),
            Fraction(0),
        )
        worst = max(worst, abs(value - series_value(coefficient, z)))
    return -math.log2(worst)


def sin_series(k: int) -> Fraction:
    """(1 - sin(r) / r) / z with z = r^2: 1/3! - z/5! + ..."""
    return Fraction((-1) ** k, math.factorial(2 * k + 3))


def cos_tail_series(k: int) -> Fraction:
    """(cos(r) - 1 + z/2) / z^2: 1/4! - z/6! + ..."""
    return Fraction((-1) ** k, math.factorial(2 * k + 4))


def atan_series(k: int) -> Fraction:
    """(1 - atan(t) / t) / z with z = t^2: 1/3 - z/5 + ..."""
    return Fraction((-1) ** k, 2 * k + 3)


def asin_series(k: int) -> Fraction:
    """(asin(u) / u - 1) / z with z = u^2: 1/6 + 3z/40 + ..."""
    n = k + 1
    return Fraction(math.comb(2 * n, n), 4**n * (2 * n + 1))


def emit_polynomial(
    lines: list[str],
    name: str,
    coefficient: Series,
    z_max: Fraction,
    scales: list[int],
) -> None:
    """Fit, round and print one kernel polynomial as LF_<name>_<k> macros."""
    fitted = fit_series(coefficient, z_max, len(scales) - 1)
    for k, c in enumerate(fitted):
        if (c > 0) != (coefficient(k) > 0):
            raise SystemExit(f"{name}: coefficient {k} changed sign")
    ints = scaled(fitted, scales)
    for value in ints:
        if value >= 1 << 32:
            raise SystemExit(f"{name}: a coefficient does not fit 32 bits")
    bits = error_bits(coefficient, z_max, ints, scales)
    lines.append(
        f"/* {name}: degree {len(scales) - 1} on z in [0, {float(z_max):.6g}], "
        f"error of the rounded coefficients below 2^-{bits:.1f}. */"
    )
    for k, (value, q) in enumerate(zip(ints, scales, strict=True)):
        lines.append(f"#define LF_{name}_{k} 0x{value:08x}u /* 2^{q} * |c{k}| */")
    lines.append("")


def atan_table() -> tuple[list[tuple[int, int, int, int, int]], float]:
    """Per interval of t (width 1/64): atan(c + h) as a degree-4 polynomial in h.

    Returns the rows and -log2 of the largest error of the rounded polynomials.
    """
    rows = []
    worst = Fraction(0)
    half_width = Fraction(1, 128)
    for i in range(ATAN_FIRST_INTERVAL, ATAN_LAST_INTERVAL + 1):
        centre = Fraction(2 * i + 1, 128)
        nodes = chebyshev_nodes(-half_width, half_width, 5)
        values = [hp.to_fraction(hp.atan(hp.to_fixed(centre + h))) for h in nodes]
        p = interpolate(nodes, values)
        row = (
            round(p[0] * (1 << 62)),
            round(p[1] * (1 << 31)),
            round(p[2] * (1 << 32)),
            round(p[3] * (1 << 26)),
            round(p[4] * (1 << 20)),
        )
        rows.append(row)
        for j in range(33):
            h = half_width * (j - 16) / 16
            value = (
                Fraction(row[0], 1 << 62)
                + Fraction(row[1], 1 << 31) * h
                + Fraction(row[2], 1 << 32) * h**2
                + Fraction(row[3], 1 << 26) * h**3
                + Fraction(row[4], 1 << 20) * h**4
            )
            exact = hp.to_fraction(hp.atan(hp.to_fixed(centre + h)))
            worst = max(worst, abs(value - exact))
    return rows, -math.log2(worst)


def two_over_pi_words() -> list[int]:
    """Word idx: floor(2/pi * 2^(8 (idx - 1))) mod 2^32, a 32-bit window every 8 bits."""
    two_over_pi = hp.fdiv(2 * hp.ONE, hp.PI)
    words = []
    for idx in range(26):
        shift = hp.BITS - 8 * (idx - 1)
        words.append((two_over_pi >> shift) & 0xFFFFFFFF)
    return words


def recip_table() -> list[int]:
    """Entry i: 2^15 * r for y in [(128 + i) / 256, (129 + i) / 256), r = 2 / (lo + hi)."""
    table = []
    for i in range(128):
        denominator = 257 + 2 * i
        table.append(((1 << 25) + denominator) // (2 * denominator))
    return table


def rsqrt_table() -> list[int]:
    """Entry j: 2^16 / sqrt(x) at the middle of its interval of x in [1, 4).

    j < 128: x in [1, 2) in steps of 1/128; j >= 128: x in [2, 4) in steps of 1/64.
    """
    table = []
    for j in range(256):
        middle = Fraction(257 + 2 * j, 256) if j < 128 else Fraction(2 * j + 1, 128)
        root = hp.fsqrt(hp.to_fixed(middle))
        table.append(min(65535, round(Fraction(1 << 16) / hp.to_fraction(root))))
    return table


def emit_table(lines: list[str], declaration: str, values: list[str], per_line: int) -> None:
    """Print a C array."""
    lines.append(f"{declaration} = {{")
    for start in range(0, len(values), per_line):
        lines.append("    " + ", ".join(values[start : start + per_line]) + ",")
    lines.append("};")
    lines.append("")


def generate() -> str:
    """The text of lf_gen.h."""
    lines = [
        "/* Generated by tools/gen_tables.py; do not edit. */",
        "#ifndef LF_GEN_H",
        "#define LF_GEN_H",
        "",
        "#include <stdint.h>",
        "",
        f"#define LF_PIO2_Q63 0x{hp.HALF_PI >> (hp.BITS - 63):016x}ull /* 2^63 * pi/2 */",
        f"#define LF_PIO2_Q61 0x{hp.HALF_PI >> (hp.BITS - 61):016x}ull /* 2^61 * pi/2 */",
        f"#define LF_PI_Q61 0x{hp.PI >> (hp.BITS - 61):016x}ull /* 2^61 * pi */",
        "",
    ]
    emit_polynomial(lines, "SIN", sin_series, TRIG_Z_MAX, [34, 38, 38, 38])
    emit_polynomial(lines, "COSK", cos_tail_series, TRIG_Z_MAX, [36, 40, 40, 40])
    emit_polynomial(lines, "ATAN", atan_series, ATAN_SMALL_Z_MAX, [33, 25, 17, 9])
    emit_polynomial(lines, "ASIN", asin_series, ASIN_Z_MAX, [34] * 8)
    words = [f"0x{w:08x}u" for w in two_over_pi_words()]
    lines.append("/* Word i: floor(2/pi * 2^(8 (i - 1))) mod 2^32. */")
    emit_table(lines, "LF_TABLE uint32_t lf_two_over_pi[26]", words, 6)
    rows, atan_error_bits = atan_table()
    lines.append(
        "/* Row i - 2 for t in [i / 64, (i + 1) / 64), h = t - (2 i + 1) / 128:\n"
        " * atan(t) = p0 + p1 h + p2 h^2 + p3 h^3 + p4 h^4 with\n"
        " * { 2^62 p0 (low, high word), 2^31 p1, 2^32 p2, 2^26 p3, 2^20 p4 };\n"
        f" * error of the rounded polynomial below 2^-{atan_error_bits:.1f}. */"
    )
    values = []
    for p0, p1, p2, p3, p4 in rows:
        values.append(
            f"{{0x{p0 & 0xFFFFFFFF:08x}u, 0x{p0 >> 32:08x}u, 0x{p1:08x}u, {p2}, {p3}, {p4}}}"
        )
    emit_table(lines, f"LF_TABLE struct lf_atan_row lf_atan_table[{len(rows)}]", values, 1)
    lines.append(
        "/* Entry i: 2^15 * r, r close to 1 / y for y in [(128 + i) / 256, (129 + i) / 256). */"
    )
    emit_table(lines, "LF_TABLE uint16_t lf_recip_table[128]", [str(v) for v in recip_table()], 12)
    lines.append(
        "/* Entry j: 2^16 / sqrt(x); x in [1, 2) in steps of 1/128 for j < 128,\n"
        " * x in [2, 4) in steps of 1/64 for j >= 128. */"
    )
    emit_table(lines, "LF_TABLE uint16_t lf_rsqrt_table[256]", [str(v) for v in rsqrt_table()], 12)
    lines.append("#endif")
    return "\n".join(lines) + "\n"


def main() -> None:
    """Write lf_gen.h into the directory given on the command line."""
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    Path(sys.argv[1], "lf_gen.h").write_text(generate())


if __name__ == "__main__":
    main()
