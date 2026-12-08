#!/usr/bin/env python3
"""Exact instruction and call counts of the whole main loop, per task and function.

    loop_count.py <case>                  run the twin, then write the tables
    loop_count.py <case> --report-only    write the tables from the last run's counts

Runs the case's twin in QEMU with loop_plugin.c, which counts every
instruction of the unmodified image per thread (from FreeRTOS's
pxCurrentTCB), per region and per function, and every call edge, for the
phases of the flight in WINDOWS. A region is a function called by a
dispatcher: for the main thread the AP_Scheduler tasks, for the timer thread
the timer processes. Interrupt handlers count for what they interrupt.

Run inside the toolchain shell. Writes into dabao/out/ap-hal/<case>/:
loop-count.txt (the plugin's output), loop-count.symbols (the symbol table
its numbers refer to) and loop-count-tables.md.
"""

import argparse
import re
import subprocess
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import profile_report  # noqa: E402

DABAO = HERE.parents[2] / "dabao"
TWIN_SHIFT = 0x2000_0000
FRAME_HZ = 400
# Phases of copter/Bench.cpp, in seconds of the flight.
WINDOWS = {
    "disarmed": (45, 59),
    "flight_stabilize": (71, 87),
    "flight_loiter": (90, 109.5),
}
BEFORE = "flight_stabilize"
AFTER = "flight_loiter"
DISPATCHERS = [
    "AP_Scheduler::run(unsigned long)",
    "AP_Scheduler::loop()",
    "AP_Vehicle::loop()",
    "Baochip::Scheduler::run_timers()",
]
MAIN_LOOP = "AP_Scheduler::loop()"
FRAME = "Sim::step(unsigned long, ByteBuffer&)"
TRAP_OBJECT = "kernel_portASM.o"
SOFT_FLOAT = profile_report.SOFT_FLOAT
LIBM = "newlib libm"
ARITHMETIC = {SOFT_FLOAT, LIBM, "libgcc"}
# Double-precision soft-float routines of RVfplib and libgcc.
DOUBLE_SOFT_FLOAT = re.compile(
    r"__((add|sub|mul|div)df3|negdf2|extendsfdf2|truncdfsf2|fix(uns)?df[sd]i"
    r"|float(un)?[sd]idf|(eq|ne|lt|le|gt|ge|unord)df2)"
)
FLAG_ENTRY = 1
FLAG_DISPATCHER = 2
# A task or timer process is called through a functor's wrapper, named after it.
TASK = re.compile(r"method_wrapper<.*, &(.+)>\(void\*\)$")
# Mark of a region that a dispatcher calls directly, and of the dispatcher's own code.
DIRECT = "(direct) "
# The tasks that get their own tables.
NAMED_TASKS = [
    "Copter::read_AHRS",
    "Copter::update_flight_mode",
    "Copter::run_rate_controller_main",
    "Copter::motors_output_main",
]


@dataclass
class Symbol:
    library: str
    function: str
    raw: str
    entry: bool


@dataclass
class Scope:
    """Counts of one or more (thread, region) pairs in one window, per symbol."""

    instructions: dict[int, int] = field(default_factory=lambda: defaultdict(int))
    calls: dict[int, int] = field(default_factory=lambda: defaultdict(int))
    edges: dict[tuple[int, int], int] = field(default_factory=lambda: defaultdict(int))

    def add(self, other: "Scope") -> None:
        for symbol, count in other.instructions.items():
            self.instructions[symbol] += count
        for symbol, count in other.calls.items():
            self.calls[symbol] += count
        for edge, count in other.edges.items():
            self.edges[edge] += count

    def total(self) -> int:
        return sum(self.instructions.values())


@dataclass
class Run:
    symbols: list[Symbol]
    threads: dict[int, str]
    # window -> (thread name, region symbol) -> counts
    scopes: dict[str, dict[tuple[str, int], Scope]]

    def region_name(self, region: int) -> str:
        name = self.symbols[region].function
        task = TASK.search(name)
        if task:
            return task.group(1).replace("(anonymous namespace)::", "")
        return DIRECT + name

    def merged(self, window: str, thread: str, wanted=lambda name: True) -> Scope:
        result = Scope()
        for (name, region), scope in self.scopes[window].items():
            if name == thread and wanted(self.region_name(region)):
                result.add(scope)
        return result

    def loops(self, window: str) -> int:
        calls = self.merged(window, "main").calls
        return sum(n for symbol, n in calls.items() if self.symbols[symbol].raw == MAIN_LOOP)


def write_symbols(symbols: profile_report.Symbols, path: Path) -> dict[str, int]:
    """The plugin's symbol file; returns the twin address of each function."""
    addresses = {}
    with path.open("w") as out:
        rows = zip(symbols.addresses, symbols.starts, symbols.sizes, symbols.names)
        for board_address, start, size, name in sorted(rows):
            address = board_address + TWIN_SHIFT
            addresses.setdefault(name, address)
            library = symbols.library(start)
            # RVfplib's local labels are not calls; its routines begin with "__".
            flags = FLAG_ENTRY * (library != SOFT_FLOAT or name.startswith("__"))
            flags |= FLAG_DISPATCHER * (name in DISPATCHERS)
            label = f"{library}\t{symbols.function(start)}\t{name}"
            out.write(f"{address:x} {max(size, 2):x} {flags} {label}\n")
    return addresses


def trap_range(symbols: profile_report.Symbols) -> tuple[int, int]:
    """Twin addresses of the port's trap handler (the last code of portASM.S)."""
    sections = [
        (start, end)
        for start, end, name in zip(
            symbols.section_starts, symbols.section_ends, symbols.section_objects
        )
        if name == TRAP_OBJECT
    ]
    if not sections:
        sys.exit(f"error: no code of {TRAP_OBJECT} in the map")
    start, end = max(sections)
    # Offsets in the image back to addresses: the code is in .data (RAM) or in flash.
    marks = symbols.marks
    flash_bytes = marks["__data_lma"] - marks["__blob_start"]
    base = marks["__data_start"] - flash_bytes if start >= flash_bytes else marks["__blob_start"]
    return start + base + TWIN_SHIFT, end + base + TWIN_SHIFT


def data_address(symbols_file: Path, name: str) -> int:
    for line in symbols_file.read_text().splitlines():
        parts = line.split()
        if parts[-1] == name:
            return int(parts[0], 16) + TWIN_SHIFT
    sys.exit(f"error: {symbols_file} has no {name}")


def build_plugin(work: Path) -> Path:
    qemu = Path(subprocess.check_output(["which", "qemu-system-riscv32"], text=True).strip())
    include = qemu.resolve().parents[1] / "include"
    plugin = work / "loop_plugin.dylib"
    subprocess.check_call(
        ["cc", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC"]
        + ["-undefined", "dynamic_lookup", f"-I{HERE / 'shim'}", f"-I{include}"]
        + [str(HERE / "loop_plugin.c"), "-o", str(plugin)]
    )
    return plugin


def run_twin(case: str, out_dir: Path) -> None:
    work = DABAO / "build" / "ap-hal" / case
    twin = work / "twin.elf"
    if not twin.exists():
        sys.exit(f"error: {twin} is missing; build the case first")
    symbols = profile_report.Symbols(out_dir / "symbols.txt", out_dir / "blob.map")
    addresses = write_symbols(symbols, out_dir / "loop-count.symbols")
    trap_start, trap_end = trap_range(symbols)
    windows = "/".join(
        f"{name}:{round(first * FRAME_HZ)}:{round(last * FRAME_HZ)}"
        for name, (first, last) in WINDOWS.items()
    )
    options = (
        f"{build_plugin(work)},symbols={out_dir / 'loop-count.symbols'},"
        f"tcb={data_address(out_dir / 'symbols.txt', 'pxCurrentTCB'):x},"
        f"switch={trap_start:x}:{trap_end:x},frame={addresses[FRAME]:x},"
        f"windows={windows},out={out_dir / 'loop-count.txt'}"
    )
    subprocess.run(
        [
            "qemu-system-riscv32",
            "-M",
            "virt",
            "-cpu",
            "rv32,f=off,d=off,zfa=off",
            "-m",
            "64M",
        ]
        + ["-bios", "none", "-nographic", "-monitor", "none", "-serial", "stdio"]
        + ["-icount", "shift=0", "-kernel", str(twin), "-plugin", options],
        stdout=subprocess.DEVNULL,
        timeout=7200,
        check=False,
    )


def read_run(out_dir: Path) -> Run:
    symbols = []
    for line in (out_dir / "loop-count.symbols").read_text().splitlines():
        _, _, flags, label = line.split(" ", 3)
        library, function, raw = label.split("\t")
        symbols.append(Symbol(library, function, raw, bool(int(flags) & FLAG_ENTRY)))
    symbols.append(Symbol("(no symbol)", "(no symbol)", "(no symbol)", False))
    threads: dict[int, str] = {}
    window_names: dict[int, str] = {}
    scopes: dict[str, dict[tuple[str, int], Scope]] = defaultdict(lambda: defaultdict(Scope))
    for line in (out_dir / "loop-count.txt").read_text().splitlines():
        kind, *parts = line.split()
        if kind == "#":
            if parts[-2:] != ["failed", "0"]:
                sys.exit(f"error: the plugin stopped counting: {line}")
        elif kind == "T":
            threads[int(parts[0])] = parts[2]
        elif kind == "W":
            window_names[int(parts[0])] = parts[1]
        elif kind in "IE":
            window, thread, region, first, second, count = (int(part) for part in parts[:6])
            scope = scopes[window_names[window]][(threads[thread], region)]
            if kind == "I":
                scope.instructions[first] += second
                scope.calls[first] += count
            else:
                scope.edges[(first, second)] += count
    if "main" not in threads.values():
        sys.exit(f"error: no thread named main among {sorted(threads.values())}")
    return Run(symbols, threads, scopes)


class Functions:
    """A scope's counts per function (RVfplib: per source file) instead of per symbol."""

    def __init__(self, run: Run, scope: Scope):
        self.run = run
        self.own: dict[tuple[str, str], int] = defaultdict(int)
        self.calls: dict[tuple[str, str], int] = defaultdict(int)
        self.entries: dict[tuple[str, str], dict[str, int]] = defaultdict(dict)
        self.callees: dict[tuple[str, str], dict[tuple[str, str], int]] = defaultdict(
            lambda: defaultdict(int)
        )
        self.callers: dict[tuple[str, str], dict[tuple[str, str], int]] = defaultdict(
            lambda: defaultdict(int)
        )
        for symbol, count in scope.instructions.items():
            self.own[self.key(symbol)] += count
        for symbol, count in scope.calls.items():
            if count:
                self.calls[self.key(symbol)] += count
                self.entries[self.key(symbol)][run.symbols[symbol].raw] = count
        for (caller, callee), count in scope.edges.items():
            if caller != len(run.symbols) - 1 and TRAP_OBJECT not in run.symbols[callee].library:
                self.callees[self.key(caller)][self.key(callee)] += count
                self.callers[self.key(callee)][self.key(caller)] += count
        self.total = sum(self.own.values())
        self._inclusive: dict[tuple[str, str], float] = {}

    def key(self, symbol: int) -> tuple[str, str]:
        return (self.run.symbols[symbol].library, self.run.symbols[symbol].function)

    def inclusive(self, function: tuple[str, str], path: frozenset = frozenset()) -> float:
        """Own instructions plus those of the callees, shared out by calls (as gprof)."""
        if function in self._inclusive:
            return self._inclusive[function]
        total = float(self.own.get(function, 0))
        inner = path | {function}
        for callee, count in self.callees.get(function, {}).items():
            if callee not in inner and self.calls.get(callee):
                total += self.inclusive(callee, inner) * count / self.calls[callee]
        if not path:
            self._inclusive[function] = total
        return total

    def with_arithmetic(self, function: tuple[str, str]) -> float:
        """Own instructions plus the soft-float, libm and libgcc routines called directly."""
        total = float(self.own.get(function, 0))
        if function[0] in ARITHMETIC:
            return total
        for callee, count in self.callees.get(function, {}).items():
            if callee[0] in ARITHMETIC and self.calls.get(callee):
                total += self.inclusive(callee) * count / self.calls[callee]
        return total

    def libraries(self) -> dict[str, int]:
        result: dict[str, int] = defaultdict(int)
        for (library, _), count in self.own.items():
            result[library] += count
        return result


def is_double(function: tuple[str, str], entries: dict[str, int]) -> bool:
    library, name = function
    if library == LIBM:
        return not name.split("(")[0].rstrip("_").endswith("f")
    return any(DOUBLE_SOFT_FLOAT.fullmatch(raw) for raw in entries) or bool(
        DOUBLE_SOFT_FLOAT.fullmatch(name)
    )


def number(value: float) -> str:
    return f"{value:,.0f}" if abs(value) >= 100 else f"{value:,.1f}"


def name_of(function: tuple[str, str], limit: int = 64) -> str:
    return f"`{profile_report.short(function[1], limit)}`"


class Report:
    def __init__(self, run: Run):
        self.run = run
        self.loops = {window: run.loops(window) for window in WINDOWS}
        self.lines: list[str] = []

    def per_loop(self, window: str, count: float) -> float:
        return count / self.loops[window]

    def pair(self, before: float, after: float) -> str:
        b = self.per_loop(BEFORE, before)
        a = self.per_loop(AFTER, after)
        return f"{number(b)} | {number(a)} | {a - b:+,.0f}"

    def functions(self, thread: str, wanted) -> dict[str, Functions]:
        return {
            window: Functions(self.run, self.run.merged(window, thread, wanted))
            for window in WINDOWS
        }

    def threads(self) -> None:
        out = self.lines
        out += ["## Threads", ""]
        out += [
            "| Window | seconds | main loops | loops per second (twin) |",
            "|---|---:|---:|---:|",
        ]
        for window, (first, last) in WINDOWS.items():
            loops = self.loops[window]
            out.append(f"| {window} | {last - first} | {loops} | {loops / (last - first):.1f} |")
        out += ["", "Instructions per main loop (twin, exact):", ""]
        out += [
            "| Thread | " + " | ".join(WINDOWS) + " |",
            "|---|" + "---:|" * len(WINDOWS),
        ]
        for thread in sorted(set(self.run.threads.values())):
            cells = [
                number(self.per_loop(window, self.run.merged(window, thread).total()))
                for window in WINDOWS
            ]
            out.append(f"| {thread} | " + " | ".join(cells) + " |")
        out.append("")

    def summary(self) -> None:
        out = self.lines
        out += ["## Main thread in five parts", ""]
        out += [
            "| Part | instructions per loop: " + " | ".join(WINDOWS) + f" | {AFTER} - {BEFORE} |",
            "|---|" + "---:|" * (len(WINDOWS) + 1),
        ]
        parts = [(f"`{task}`", lambda name, task=task: name == task) for task in NAMED_TASKS]
        parts += [
            ("the other tasks", other_task),
            ("AP_Scheduler itself, between the tasks", direct),
            ("**main thread**", lambda name: True),
        ]
        for label, wanted in parts:
            values = {
                window: self.per_loop(window, self.run.merged(window, "main", wanted).total())
                for window in WINDOWS
            }
            out.append(
                f"| {label} | "
                + " | ".join(number(values[window]) for window in WINDOWS)
                + f" | {values[AFTER] - values[BEFORE]:+,.0f} |"
            )
        out.append("")

    def regions(self, thread: str, title: str, limit: int) -> None:
        totals: dict[str, dict[str, int]] = defaultdict(lambda: defaultdict(int))
        runs: dict[str, dict[str, int]] = defaultdict(lambda: defaultdict(int))
        for window in WINDOWS:
            for (name, region), scope in self.run.scopes[window].items():
                if name == thread:
                    label = self.run.region_name(region)
                    totals[label][window] += scope.total()
                    runs[label][window] += scope.calls.get(region, 0)
        out = self.lines
        out += [f"## {title}", ""]
        out += [
            f"| Region | runs per loop ({AFTER}) | instructions per loop: "
            + " | ".join(WINDOWS)
            + f" | {AFTER} - {BEFORE} |",
            "|---|---:|" + "---:|" * (len(WINDOWS) + 1),
        ]
        ordered = sorted(totals.items(), key=lambda item: -item[1][AFTER])
        rest: dict[str, int] = defaultdict(int)
        for position, (label, by_window) in enumerate(ordered):
            if position >= limit:
                for window in WINDOWS:
                    rest[window] += by_window[window]
                continue
            cells = [number(self.per_loop(window, by_window[window])) for window in WINDOWS]
            difference = self.per_loop(AFTER, by_window[AFTER]) - self.per_loop(
                BEFORE, by_window[BEFORE]
            )
            out.append(
                f"| `{profile_report.short(label, 70)}` | "
                f"{self.per_loop(AFTER, runs[label][AFTER]):.3f} | "
                + " | ".join(cells)
                + f" | {difference:+,.0f} |"
            )
        if len(ordered) > limit:
            cells = [number(self.per_loop(window, rest[window])) for window in WINDOWS]
            out.append(
                f"| the other {len(ordered) - limit} regions | | " + " | ".join(cells) + " | |"
            )
        sums = [
            number(self.per_loop(window, sum(by_window[window] for by_window in totals.values())))
            for window in WINDOWS
        ]
        out += ["| **all** | | " + " | ".join(sums) + " | |", ""]

    def libraries(self, scopes: dict[str, Functions]) -> None:
        out = self.lines
        before = scopes[BEFORE].libraries()
        after = scopes[AFTER].libraries()
        out += [
            f"| Library | instructions per loop: {BEFORE} | {AFTER} | difference | "
            f"share ({AFTER}) |",
            "|---|---:|---:|---:|---:|",
        ]
        total = scopes[AFTER].total or 1
        for library in sorted(set(before) | set(after), key=lambda name: -after.get(name, 0)):
            if max(before.get(library, 0), after.get(library, 0)) < self.loops[AFTER]:
                continue
            out.append(
                f"| {library} | {self.pair(before.get(library, 0), after.get(library, 0))} | "
                f"{100 * after.get(library, 0) / total:.1f}% |"
            )
        out += [
            f"| **all** | {self.pair(scopes[BEFORE].total, scopes[AFTER].total)} | |",
            "",
        ]

    def routines(self, scopes: dict[str, Functions]) -> None:
        """Soft float, libm and libgcc, routine by routine."""
        out = self.lines
        before, after = scopes[BEFORE], scopes[AFTER]
        out += [
            f"| Routine | library | calls per loop: {BEFORE} | {AFTER} | difference | "
            f"instructions per loop: {BEFORE} | {AFTER} | difference | "
            "instructions per call | entered as (calls per loop) |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|---|",
        ]
        keys = [key for key in set(before.own) | set(after.own) if key[0] in ARITHMETIC]
        sums = [0, 0, 0, 0]
        for key in sorted(keys, key=lambda key: -after.own.get(key, 0)):
            values = [
                before.calls.get(key, 0),
                after.calls.get(key, 0),
                before.own.get(key, 0),
                after.own.get(key, 0),
            ]
            sums = [total + value for total, value in zip(sums, values)]
            if max(values[2:]) < self.loops[AFTER] / 10:
                continue
            entries = ", ".join(
                f"{raw} {self.per_loop(AFTER, count):.1f}"
                for raw, count in sorted(after.entries.get(key, {}).items())
            )
            each = number(values[3] / values[1]) if values[1] else ""
            out.append(
                f"| {name_of(key)} | {key[0]} | {self.pair(values[0], values[1])} | "
                f"{self.pair(values[2], values[3])} | {each} | {entries} |"
            )
        out += [
            f"| **all** | | {self.pair(sums[0], sums[1])} | {self.pair(sums[2], sums[3])} | | |",
            "",
        ]

    def doubles(self, scopes: dict[str, Functions]) -> None:
        out = self.lines
        before, after = scopes[BEFORE], scopes[AFTER]
        keys = [
            key
            for key in set(before.own) | set(after.own)
            if key[0] in ARITHMETIC
            and is_double(key, {**before.entries.get(key, {}), **after.entries.get(key, {})})
        ]
        out += ["Double-precision routines (soft float, libgcc, libm):", ""]
        if not keys:
            out += ["None.", ""]
            return
        out += [
            f"| Routine | calls per loop: {BEFORE} | {AFTER} | difference | "
            f"instructions per loop: {BEFORE} | {AFTER} | difference | "
            f"called by ({AFTER}, calls per loop) |",
            "|---|---:|---:|---:|---:|---:|---:|---|",
        ]
        for key in sorted(keys, key=lambda key: -after.own.get(key, 0)):
            callers = sorted(after.callers.get(key, {}).items(), key=lambda item: -item[1])
            names = ", ".join(
                f"{name_of(caller, 48)} {self.per_loop(AFTER, count):.2f}"
                for caller, count in callers[:4]
            )
            out.append(
                f"| {name_of(key)} | {self.pair(before.calls.get(key, 0), after.calls.get(key, 0))}"
                f" | {self.pair(before.own.get(key, 0), after.own.get(key, 0))} | {names} |"
            )
        out.append("")

    def libm_calls(self, scopes: dict[str, Functions]) -> None:
        """libm as its callers see it: each function with the soft float it runs."""
        out = self.lines
        rows = {}
        for window in (BEFORE, AFTER):
            functions = scopes[window]
            for key in functions.own:
                callers = functions.callers.get(key, {})
                outside = sum(count for caller, count in callers.items() if caller[0] != LIBM)
                if key[0] == LIBM and outside:
                    share = outside / functions.calls[key]
                    rows.setdefault(key, {})[window] = (outside, functions.inclusive(key) * share)
        out += ["libm functions as called from outside libm, with everything they call:", ""]
        if not rows:
            out += ["None.", ""]
            return
        out += [
            f"| Function | calls per loop: {BEFORE} | {AFTER} | difference | "
            f"instructions per loop: {BEFORE} | {AFTER} | difference | "
            f"instructions per call ({AFTER}) |",
            "|---|---:|---:|---:|---:|---:|---:|---:|",
        ]
        sums = [0.0, 0.0]
        for key, by_window in sorted(rows.items(), key=lambda row: -row[1].get(AFTER, (0, 0))[1]):
            before = by_window.get(BEFORE, (0, 0.0))
            after = by_window.get(AFTER, (0, 0.0))
            sums = [sums[0] + before[1], sums[1] + after[1]]
            each = number(after[1] / after[0]) if after[0] else ""
            out.append(
                f"| {name_of(key)} | {self.pair(before[0], after[0])} | "
                f"{self.pair(before[1], after[1])} | {each} |"
            )
        out += [f"| **all** | | | | {self.pair(sums[0], sums[1])} | |", ""]

    def function_table(self, scopes: dict[str, Functions], limit: int, order: str) -> None:
        out = self.lines
        before, after = scopes[BEFORE], scopes[AFTER]

        def difference(key: tuple[str, str]) -> float:
            return self.per_loop(AFTER, after.with_arithmetic(key)) - self.per_loop(
                BEFORE, before.with_arithmetic(key)
            )

        keys = [key for key in set(before.own) | set(after.own) if key[0] not in ARITHMETIC]
        if order == "difference":
            keys.sort(key=lambda key: -abs(difference(key)))
        elif order == "inclusive":
            keys.sort(key=lambda key: -after.inclusive(key))
        else:
            keys.sort(key=lambda key: -after.with_arithmetic(key))
        out += [
            f"| Function | library | calls per loop: {BEFORE} | {AFTER} | difference | "
            f"own instructions per loop: {BEFORE} | {AFTER} | difference | "
            f"with its arithmetic: {BEFORE} | {AFTER} | difference | "
            f"with everything it calls ({AFTER}) |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
        ]
        for key in keys[:limit]:
            out.append(
                f"| {name_of(key)} | {key[0]} | "
                f"{self.pair(before.calls.get(key, 0), after.calls.get(key, 0))} | "
                f"{self.pair(before.own.get(key, 0), after.own.get(key, 0))} | "
                f"{self.pair(before.with_arithmetic(key), after.with_arithmetic(key))} | "
                f"{number(self.per_loop(AFTER, after.inclusive(key)))} |"
            )
        out.append("")

    def scope(self, title: str, thread: str, wanted, limit: int = 40) -> None:
        scopes = self.functions(thread, wanted)
        out = self.lines
        out += [f"## {title}", ""]
        self.libraries(scopes)
        out += ["### Soft float, libm and libgcc routines", ""]
        self.routines(scopes)
        self.doubles(scopes)
        self.libm_calls(scopes)
        out += [f"### Functions, by instructions with their arithmetic in {AFTER}", ""]
        self.function_table(scopes, limit, "arithmetic")
        out += [f"### Functions, by the difference {AFTER} - {BEFORE}", ""]
        self.function_table(scopes, limit, "difference")
        out += [f"### Functions, by instructions with everything they call in {AFTER}", ""]
        self.function_table(scopes, limit, "inclusive")


def other_task(name: str) -> bool:
    return name not in NAMED_TASKS and not direct(name)


def direct(name: str) -> bool:
    return name.startswith(DIRECT)


def write_report(case: str, out_dir: Path) -> None:
    report = Report(read_run(out_dir))
    report.lines += [
        f"# Instructions of the whole main loop: `{case}` in the QEMU twin",
        "",
        "Written by `ap_hal_baochip/copter/twin_count/loop_count.py`. Every number is an exact "
        "count from the twin of the image that flies (nothing in it is instrumented), divided "
        "by the main loops of the window, except the two columns described as shared out.",
        "",
        "- A region is a function called by a dispatcher: an AP_Scheduler task for the main "
        "thread, a timer process for the timer thread. The dispatcher's own code is a region "
        f"of its name. Regions marked `{DIRECT.strip()}` are dispatcher code and what it calls "
        "without a functor: for the main thread that is AP_Scheduler's own work between the "
        "tasks. Interrupt handlers (the 10 kHz tick) count for the region they interrupt.",
        "- Threads are told apart by FreeRTOS's `pxCurrentTCB`. `bench` is the simulated world "
        "and is not the vehicle's work.",
        '- RVfplib\'s routines are named by their source file; "entered as" gives the calls by '
        "entry point (`__subsf3` runs the code of `addsf3`).",
        '- "With its arithmetic": the function\'s own instructions plus those of the soft-float, '
        "libm and libgcc routines it calls directly (libm routines with the soft float they "
        'call). "With everything it calls": plus all other callees. A callee\'s instructions are '
        "shared out among its callers by their number of calls, as gprof does: exact when the "
        "callee costs the same for every caller, an estimate otherwise.",
        "",
    ]
    report.threads()
    report.summary()
    report.regions("main", "Main thread per AP_Scheduler task", 45)
    report.regions("timer", "Timer thread per timer process", 12)
    report.scope("Main thread, all of it", "main", lambda name: True, 25)
    report.scope(
        f"Main thread without `{NAMED_TASKS[0]}`", "main", lambda name: name != NAMED_TASKS[0], 25
    )
    for task in NAMED_TASKS[1:]:
        report.scope(f"Inside `{task}`", "main", lambda name, task=task: name == task)
    report.scope(
        "The other tasks of the main thread (all but the four named ones)",
        "main",
        other_task,
    )
    report.scope("AP_Scheduler itself, between the tasks", "main", direct, 15)
    report.scope("Timer thread", "timer", lambda name: True, 25)
    (out_dir / "loop-count-tables.md").write_text("\n".join(report.lines))
    print(f"wrote {out_dir / 'loop-count-tables.md'}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("case")
    parser.add_argument("--report-only", action="store_true")
    args = parser.parse_args()
    out_dir = DABAO / "out" / "ap-hal" / args.case
    if not args.report_only:
        run_twin(args.case, out_dir)
    write_report(args.case, out_dir)


if __name__ == "__main__":
    main()
