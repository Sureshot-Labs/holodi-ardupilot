"""Turn the log of the FreeRTOS latency test (rtbench.c) into tables.

    python3 report.py <out-dir>                  # reads board.log (capture.py)
    python3 report.py <out-dir> --twin           # reads twin.log (QEMU)

Board times are converted with the timer rate that the log's calibrations
give. Twin times stay in instructions: they only show that the test works.
"""

import argparse
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "host"))
from report import parse_board, tick_rate  # noqa: E402

FIELD = re.compile(r"(\w+)=(\S+)")
DISTRIBUTIONS = {
    "isr": "Timer expiry to the interrupt handler",
    "wake": "Timer expiry to the high-priority task running",
    "handoff": "Interrupt handler to the high-priority task running",
}


@dataclass
class Run:
    values: dict[str, str]
    stats: dict[str, dict[str, int]] = field(default_factory=dict)

    @property
    def label(self) -> str:
        return f"{self.values['rate_hz']} Hz | {self.values['load']}"

    def number(self, key: str) -> int:
        return int(self.values[key])


@dataclass
class Log:
    start: dict[str, str] = field(default_factory=dict)
    quiet: dict[str, str] = field(default_factory=dict)
    yields: dict[str, str] = field(default_factory=dict)
    inversions: list[dict[str, str]] = field(default_factory=list)
    runs: dict[str, Run] = field(default_factory=dict)
    memory: list[dict[str, str]] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)
    finished: bool = False


def parse(path: Path) -> Log:
    log = Log()
    for raw in path.read_text().splitlines():
        line = raw.partition("\t")[2] if "\t" in raw else raw
        if not line.startswith("RTBENCH "):
            continue
        kind = line.split()[1]
        values = dict(FIELD.findall(line))
        if kind == "start":
            log.start = values
        elif kind == "quiet":
            log.quiet = values
        elif kind == "yield":
            log.yields = values
        elif kind == "pi":
            log.inversions.append(values)
        elif kind == "run":
            log.runs[values["id"]] = Run(values)
        elif kind == "mem":
            log.memory.append(values)
        elif kind == "end":
            log.finished = True
        elif kind.startswith("error"):
            log.errors.append(line)
        elif values.get("id") in log.runs:
            log.runs[values["id"]].stats[kind] = {
                key: int(value) for key, value in values.items() if key != "id"
            }
    return log


def distribution_table(log: Log, kind: str, unit: str, scale: float) -> None:
    print(f"\n## {DISTRIBUTIONS[kind]} ({unit})\n")
    print("| Rate | Load | Samples | min | mean | p50 | p99 | p99.9 | max |")
    print("|---:|---|---:|---:|---:|---:|---:|---:|---:|")
    for run in log.runs.values():
        stats = run.stats[kind]
        cells = [
            f"{stats[key] * scale:.2f}" for key in ("min", "mean", "p50", "p99", "p999", "max")
        ]
        print(f"| {run.label} | {stats['n']} | {' | '.join(cells)} |")


def runs_table(log: Log) -> None:
    print("\n## Runs\n")
    print(
        "| Id | Rate | Load | Samples | Interrupts | Missed wake-ups | Medium jobs | EKF3 flights |"
    )
    print("|---:|---:|---|---:|---:|---:|---:|---:|")
    for run in log.runs.values():
        values = run.values
        print(
            f"| {values['id']} | {run.label} | {values['samples']} | {values['interrupts']} "
            f"| {values['overruns']} | {values['medium_jobs']} | {values['ekf_passes']} |"
        )
    over = [
        f"run {run.values['id']} {kind}: {run.stats[kind]['over']}"
        for run in log.runs.values()
        for kind in DISTRIBUTIONS
        if run.stats[kind]["over"]
    ]
    bin_ticks = int(log.start["bin_ticks"])
    limit = bin_ticks * (int(log.start["bins"]) - 1)
    print(
        f"\nPercentiles are upper edges of {bin_ticks}-tick bins; min, mean and max are exact. "
        f"Samples above {limit} ticks, where percentiles fall back to the maximum: "
        f"{', '.join(over) or 'none'}."
    )


def kernel_costs(log: Log, unit: str, scale: float) -> float:
    """Prints the costs measured without interrupts; returns ticks per float chunk."""
    chunk_ticks = int(log.quiet["chunk_total_ticks"]) / int(log.quiet["chunks"])
    switch_ticks = int(log.yields["ticks"]) / int(log.yields["switches"])
    print(f"\n## Kernel costs ({unit})\n")
    print("| What | Value |")
    print("|---|---:|")
    print(f"| Task switch through `taskYIELD()`, trap to trap | {switch_ticks * scale:.2f} |")
    for run in log.runs.values():
        tick = run.stats["body_tick"]
        plain = run.stats["body_plain"]
        if tick["n"] and plain["n"]:
            name = f"{run.values['rate_hz']} Hz, {run.values['load']}"
            print(
                f"| Handler body without the kernel tick, {name} (mean / max) "
                f"| {plain['mean'] * scale:.2f} / {plain['max'] * scale:.2f} |"
            )
            print(
                f"| Handler body with the kernel tick, {name} (mean / max) "
                f"| {tick['mean'] * scale:.2f} / {tick['max'] * scale:.2f} |"
            )
    print(f"| One chunk of the soft-float workload | {chunk_ticks * scale:.2f} |")

    print("\n| Rate | Processor time per interrupt and wake-up | Share of the processor |")
    print("|---:|---:|---:|")
    for run in log.runs.values():
        if run.values["load"] != "low":
            continue
        elapsed = run.number("interrupts") * run.number("period_ticks")
        stolen = (elapsed - run.number("low_chunks") * chunk_ticks) / run.number("interrupts")
        print(
            f"| {run.values['rate_hz']} Hz | {stolen * scale:.2f} {unit} "
            f"| {stolen / run.number('period_ticks'):.2%} |"
        )
    print(
        "\nProcessor time per interrupt is what the low-priority loop lost in the `low` runs: "
        "interrupt entry, handler, kernel tick, switch to the high task, its sample, switch back."
    )
    return chunk_ticks


def medium_table(log: Log, unit: str, scale: float) -> None:
    print(f"\n## Medium task: timer expiry to its job starting ({unit})\n")
    print("| Rate | Load | Jobs | min | mean | max |")
    print("|---:|---|---:|---:|---:|---:|")
    for run in log.runs.values():
        stats = run.stats["mwake"]
        if stats["n"]:
            cells = [f"{stats[key] * scale:.2f}" for key in ("min", "mean", "max")]
            print(f"| {run.label} | {stats['n']} | {' | '.join(cells)} |")


def inversion_table(log: Log, unit: str, scale: float) -> None:
    print("\n## Priority inversion check\n")
    print(
        f"| Lock | Order after the low task releases it | Low task's priority while holding | High task blocked ({unit}) |"
    )
    print("|---|---|---:|---:|")
    for values in log.inversions:
        print(
            f"| {values['lock']} | {values['order']} | {values['low_priority_while_held']} "
            f"| {int(values['high_blocked_ticks']) * scale:.1f} |"
        )
    print(
        "\n`HM`: the high task got the lock before the medium task ran (priority inheritance). "
        "`MH`: the medium task ran first (inversion, expected for a plain semaphore)."
    )


def memory_table(log: Log) -> None:
    print("\n## Memory (bytes)\n")
    print("| Task | Stack | Used at most |")
    print("|---|---:|---:|")
    for values in log.memory:
        if "task" in values:
            size = int(values["stack_bytes"])
            print(f"| {values['task']} | {size} | {size - int(values['stack_never_used_bytes'])} |")
    for values in log.memory:
        if "tcb_bytes" in values:
            print(
                f"\nPer task {values['tcb_bytes']} bytes of kernel data, per mutex or semaphore "
                f"{values['semaphore_bytes']}; interrupt stack {values['isr_stack_bytes']}; "
                f"heap used by the EKF3 workload {values['ekf_heap_bytes']}."
            )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("--twin", action="store_true", help="read twin.log; times in instructions")
    parser.add_argument("--tick-hz", type=float, help="timer rate when the log has no calibration")
    args = parser.parse_args()

    if args.twin:
        log = parse(args.out_dir / "twin.log")
        unit, scale = "instructions", 1.0
        print("QEMU twin: instruction counts with a 100-instruction timer, a functional check only")
    else:
        log = parse(args.out_dir / "board.log")
        tick_hz = args.tick_hz or tick_rate(parse_board(args.out_dir / "board.log"))
        unit, scale = "microseconds", 1e6 / tick_hz
        print(f"timer rate used: {tick_hz / 1e6:.3f} MHz")
    for error in log.errors:
        print(f"PROBLEM: the test reported: {error}")
    if not log.finished:
        print("PROBLEM: the log has no `RTBENCH end` line; the test did not finish")
    if not log.runs or not log.quiet or not log.yields:
        sys.exit("error: the log has no complete run")

    runs_table(log)
    for kind in DISTRIBUTIONS:
        distribution_table(log, kind, unit, scale)
    medium_table(log, unit, scale)
    kernel_costs(log, unit, scale)
    inversion_table(log, unit, scale)
    memory_table(log)


if __name__ == "__main__":
    main()
