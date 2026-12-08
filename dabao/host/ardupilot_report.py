"""Tables for an ArduPilot blob: board log (capture.py) against its twin.

    python3 ardupilot_report.py <out-dir>      # reads board.log and twin.log

Every result line of the benchmark (`EKF phase=...` or `STAT name=...`)
carries counts in the platform's unit: instructions in the twin, timer ticks
on the board. Per count: instructions, time on the board, cycles per
instruction; per-second totals become a CPU share.
"""

import argparse
import sys
from pathlib import Path

from report import fields, parse_board, tick_rate

RESULT_PREFIXES = ("EKF ", "STAT ")
CHECK_PREFIXES = ("STATE ", "OUT ")


def lines_with(path: Path, prefixes: tuple[str, ...]) -> list[str]:
    """Lines of a log that start with a prefix; board logs carry a time stamp first."""
    found = []
    for raw in path.read_text().splitlines():
        line = raw.partition("\t")[2] if "\t" in raw else raw
        if line.startswith(prefixes):
            found.append(line)
    return found


def results(path: Path) -> dict[str, dict[str, int]]:
    """Result lines keyed by phase or stage name, with their insn_* counts."""
    table = {}
    for line in lines_with(path, RESULT_PREFIXES):
        values = fields(line)
        key = values.get("phase") or values["name"]
        table[key] = {k[5:]: int(v) for k, v in values.items() if k.startswith("insn_")}
    return table


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out_dir", type=Path)
    args = parser.parse_args()
    board_log = args.out_dir / "board.log"
    twin_log = args.out_dir / "twin.log"

    board = parse_board(board_log)
    for error in board.errors:
        print(f"board reported: {error}")
    tick_hz = tick_rate(board)
    cpu_hz = board.configured_cpu_hz
    print(f"CPU clock as configured by the image: {cpu_hz / 1e6:.0f} MHz")

    board_checks = lines_with(board_log, CHECK_PREFIXES)
    if board_checks and board_checks == lines_with(twin_log, CHECK_PREFIXES):
        print(f"results identical to the emulator in all {len(board_checks)} check lines")
    else:
        print("RESULTS DIFFER from the emulator")

    twin = results(twin_log)
    measured = results(board_log)
    if not measured:
        sys.exit("error: the board log has no result lines")

    print("\n| Part | Statistic | Instructions | Time (us) | Cycles/instr |")
    print("|---|---|---:|---:|---:|")
    for part, counts in measured.items():
        for statistic, ticks in counts.items():
            if statistic == "per_s":
                continue
            instructions = twin[part][statistic]
            seconds = ticks / tick_hz
            cpi = seconds * cpu_hz / instructions
            print(f"| {part} | {statistic} | {instructions} | {seconds * 1e6:.1f} | {cpi:.2f} |")

    print("\n| Part | Instructions per second | CPU share | Cycles/instr |")
    print("|---|---:|---:|---:|")
    for part, counts in measured.items():
        if "per_s" in counts:
            share = counts["per_s"] / tick_hz
            cpi = share * cpu_hz / twin[part]["per_s"]
            print(f"| {part} | {twin[part]['per_s']} | {share:.1%} | {cpi:.2f} |")


if __name__ == "__main__":
    main()
