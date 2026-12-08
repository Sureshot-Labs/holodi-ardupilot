"""Compare the log of an exhaustive hash run with the expected hashes.

    python3 check.py <log> [expected.txt] [--partial]

<log> is a board.log written by dabao/host/capture.py (every line carries a
time stamp and a tab first) or a twin.log (plain lines). Per function it
prints PASS or FAIL with the first line that differs or is missing. A
function the log does not mention at all is reported as "not run". With
--partial a function whose lines all match passes although its later parts
are missing, and its final line is not looked at (a truncated run prints
another one): the QEMU twin runs only the first part.

The cost per call is printed too, from the ticks field of the part lines: CPU
cycles on the board (a log with FCBENCH lines), instructions in the twin.

Exit status 0 only if every function the log mentions passed and the log
mentions at least one.
"""

import argparse
import re
import sys
from pathlib import Path

LINE = re.compile(
    r"LIBMHASH fn=(?P<fn>\w+) (?:part=(?P<part>\w+)|final inputs=0x(?P<inputs>[0-9a-f]+))"
    r" a=(?P<a>[0-9a-f]{8}) b=(?P<b>[0-9a-f]{8})(?: ticks=0x(?P<ticks>[0-9a-f]+))?"
)
UNARY_PART_INPUTS = 1 << 26
PAIR_PART_INPUTS = 1 << 25
CPU_HZ = 350e6


def parse(path: Path) -> dict[str, dict[str, tuple[str, int | None]]]:
    """Per function: line key ("0".."63", "edges", "final <inputs>") -> (hash, ticks)."""
    table: dict[str, dict[str, tuple[str, int | None]]] = {}
    for raw in path.read_text(errors="replace").splitlines():
        match = LINE.search(raw)
        if not match:
            continue
        key = match["part"] if match["part"] is not None else f"final {int(match['inputs'], 16)}"
        ticks = int(match["ticks"], 16) if match["ticks"] else None
        lines = table.setdefault(match["fn"], {})
        if key in lines:
            sys.exit(f"error: {path}: {match['fn']} {key} appears twice (two runs in one log?)")
        lines[key] = (f"a={match['a']} b={match['b']}", ticks)
    return table


def check_function(
    name: str,
    expected: dict[str, tuple[str, int | None]],
    got: dict,
    partial: bool,
    unit: str,
) -> bool:
    """Print the verdict for one function; True when it passed."""
    matched = 0
    if partial:
        got = {key: value for key, value in got.items() if not key.startswith("final")}
    for key, (want, _) in expected.items():
        if key not in got:
            if partial:
                continue
            print(f"FAIL {name}: line '{key}' is missing after {matched} matching lines")
            return False
        if got[key][0] != want:
            print(
                f"FAIL {name}: first mismatch at '{key}': expected {want}, got {got[key][0]} "
                f"({matched} lines before it match)"
            )
            return False
        matched += 1
    unknown = [key for key in got if key not in expected]
    if unknown:
        print(f"FAIL {name}: unexpected line '{unknown[0]}'")
        return False
    part_inputs = PAIR_PART_INPUTS if name in ("atan2f", "fmodf") else UNARY_PART_INPUTS
    parts = [ticks for key, (_, ticks) in got.items() if key.isdigit() and ticks is not None]
    timing = ""
    if parts:
        per_call = sum(parts) / (len(parts) * part_inputs)
        timing = f"; {per_call:.1f} {unit} per call with the loop around it"
        if unit == "cycles":
            timing += (
                f" ({per_call / CPU_HZ * 1e9:.0f} ns at 350 MHz), longest part "
                f"{max(parts) / CPU_HZ:.1f} s, all parts {sum(parts) / CPU_HZ / 60:.1f} min"
            )
    scope = "all lines" if matched == len(expected) else f"the first {matched} lines (partial)"
    print(f"PASS {name}: {scope} match{timing}")
    return True


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument(
        "expected", type=Path, nargs="?", default=Path(__file__).with_name("expected.txt")
    )
    parser.add_argument("--partial", action="store_true", help="accept a truncated run")
    args = parser.parse_args()
    expected = parse(args.expected)
    got = parse(args.log)
    if not got:
        sys.exit(f"error: no LIBMHASH line in {args.log}")
    text = args.log.read_text(errors="replace")
    unit = "cycles" if "FCBENCH" in text else "instructions"
    passed = True
    for name, lines in expected.items():
        if name in got:
            passed &= check_function(name, lines, got[name], args.partial, unit)
    absent = [name for name in expected if name not in got]
    if absent:
        print(f"not in the log: {' '.join(absent)}")
    for name in got:
        if name not in expected:
            print(f"FAIL {name}: not in {args.expected}")
            passed = False
    if not args.partial and "LIBMHASH done" not in text:
        print("FAIL: the log does not end with 'LIBMHASH done' (the run was cut short)")
        passed = False
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
