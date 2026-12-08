"""Turn harness logs into a results table or a host-vs-rv32 comparison.

The logs are the stdout of a benchmark run: `BENCH ...` lines carry
instruction counts, `OUT ...` lines carry result bit patterns.
"""

import argparse
import re
import sys
from collections import defaultdict
from pathlib import Path

CLOCK_HZ = 350e6
CPI_BEST = 1.2
CPI_WORST = 2.0

BENCH_LINE = re.compile(
    r"^BENCH name=(\S+) iters=(\d+) insn_min=(\d+) insn_med=(\d+) insn_max=(\d+)\s*$"
)
OUT_LINE = re.compile(r"^OUT name=(\S+) idx=(\d+) bits=0x([0-9a-f]+) dec=(\S+)\s*$")


def read_bench(path: Path) -> dict[str, tuple[int, int, int]]:
    """Returns {name: (insn_min, insn_med, insn_max)} in file order."""
    counts = {}
    for line in path.read_text().splitlines():
        match = BENCH_LINE.match(line)
        if match:
            counts[match[1]] = (int(match[3]), int(match[4]), int(match[5]))
    if not counts:
        sys.exit(f"error: no BENCH lines in {path}; did the rv32 run succeed?")
    return counts


def read_out(path: Path) -> dict[str, dict[int, str]]:
    """Returns {name: {idx: hex bit pattern}}."""
    values: dict[str, dict[int, str]] = defaultdict(dict)
    for line in path.read_text().splitlines():
        match = OUT_LINE.match(line)
        if match:
            values[match[1]][int(match[2])] = match[3]
    if not values:
        sys.exit(f"error: no OUT lines in {path}; did the run succeed?")
    return values


def microseconds(instructions: int, cycles_per_instruction: float) -> float:
    return instructions * cycles_per_instruction / CLOCK_HZ * 1e6


def table(columns: list[str]) -> None:
    """Prints one row per benchmark; each column is a `label=logfile` run."""
    labels = []
    runs = []
    for column in columns:
        label, separator, path = column.partition("=")
        if not separator:
            sys.exit(f"error: column '{column}' is not of the form label=logfile")
        labels.append(label)
        runs.append(read_bench(Path(path)))
    if any(run.keys() != runs[0].keys() for run in runs):
        sys.exit("error: the logs contain different benchmark names")
    header = "".join(f" {label} insn med (min..max) |" for label in labels)
    print(f"| benchmark |{header} est. time, {labels[0]} med, CPI {CPI_BEST}..{CPI_WORST} |")
    print("|---|" + "---:|" * (len(labels) + 1))
    for name in runs[0]:
        cells = ""
        for run in runs:
            low, median, high = run[name]
            cells += f" {median} ({low}..{high}) |"
        median = runs[0][name][1]
        best = microseconds(median, CPI_BEST)
        worst = microseconds(median, CPI_WORST)
        print(f"| {name} |{cells} {best:.2f}..{worst:.2f} us |")


def ordered(bits: str) -> int:
    """Maps an IEEE-754 bit pattern to an integer whose differences are ULPs."""
    width = len(bits) * 4
    raw = int(bits, 16)
    sign = raw >> (width - 1)
    magnitude = raw & ((1 << (width - 1)) - 1)
    return -magnitude if sign else magnitude


def compare(host_log: Path, rv32_log: Path, allow_diff: set[str]) -> None:
    host = read_out(host_log)
    rv32 = read_out(rv32_log)
    if host.keys() != rv32.keys():
        sys.exit(f"error: {host_log} and {rv32_log} contain different OUT names")
    unexpected = []
    print("| name | values | bit-identical | max difference (ULP) | verdict |")
    print("|---|---:|---:|---:|---|")
    for name, host_values in host.items():
        rv32_values = rv32[name]
        if host_values.keys() != rv32_values.keys():
            sys.exit(f"error: {name}: host and rv32 printed different idx sets")
        differences = [
            abs(ordered(bits) - ordered(rv32_values[idx])) for idx, bits in host_values.items()
        ]
        identical = differences.count(0)
        worst = max(differences)
        if worst == 0:
            verdict = "identical"
        elif name in allow_diff:
            verdict = "differs (allowed: libm)"
        else:
            verdict = "UNEXPECTED DIFFERENCE"
            unexpected.append(name)
        print(f"| {name} | {len(differences)} | {identical} | {worst} | {verdict} |")
    if unexpected:
        sys.exit(f"error: unexpected host/rv32 differences in: {', '.join(unexpected)}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    table_parser = commands.add_parser("table", help="markdown table of instruction counts")
    table_parser.add_argument(
        "columns",
        nargs="+",
        metavar="label=logfile",
        help="one rv32 run per column; time is estimated for the first",
    )
    compare_parser = commands.add_parser("compare", help="compare OUT lines of two runs")
    compare_parser.add_argument("host_log", type=Path)
    compare_parser.add_argument("rv32_log", type=Path)
    compare_parser.add_argument(
        "--allow-diff",
        default="",
        help="comma-separated OUT names that may differ (libm implementations)",
    )
    args = parser.parse_args()
    if args.command == "table":
        table(args.columns)
    else:
        compare(args.host_log, args.rv32_log, set(filter(None, args.allow_diff.split(","))))


if __name__ == "__main__":
    main()
