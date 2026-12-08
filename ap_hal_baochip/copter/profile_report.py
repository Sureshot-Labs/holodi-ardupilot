#!/usr/bin/env python3
"""Profile of a `-prof` copter build from its log (port/profile.h).

    profile_report.py <dabao/out/ap-hal/copter-prof> [--log twin.log]

Reads the `PROF` lines of board.log (default) or twin.log, the symbol table
(symbols.txt) and the linker map (blob.map) of the same directory. On the
board a tick is 1/350 us; in the QEMU twin a tick is one instruction, with
the timer's resolution of 100 instructions.

"cpu" is time the main thread ran, "wall" is time on the clock. Every time
is corrected for the profiler's own cost with the calibration of the run.
"""

import argparse
import bisect
import re
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import size_report  # noqa: E402  (map file syntax, library names)

FIELD = re.compile(r"(\w+)=(\S+)")
HOST = "(host: timer and peripheral functions of the image that starts the blob)"
PROFILER = "profiler (port/profile.c)"
SOFT_FLOAT = "RVfplib (soft float)"
# Linker symbols that bound the code in flash and the part of the image
# that is copied to RAM.
MARKS = {"__blob_start", "__data_lma", "__data_start", "__data_end"}

# The parts of Copter::read_AHRS, as (label, regular expression on the
# function's name, kind). "tree" takes the function with everything it
# calls, "self" its own code only. A function counts for the first entry it
# matches; `STEP_PARENTS` are the functions whose own code is the remainder
# of the level above.
STEPS = [
    ("EKF3 read IMU, downsample, delayed sample", r"NavEKF3_core::readIMUData\(", "tree"),
    ("EKF3 state prediction (strapdown)", r"NavEKF3_core::UpdateStrapdownEquationsNED\(", "tree"),
    ("EKF3 covariance prediction", r"NavEKF3_core::CovariancePrediction\(", "tree"),
    ("GSF yaw estimator, prediction", r"NavEKF3_core::runYawEstimatorPrediction\(", "tree"),
    ("GSF yaw estimator, correction", r"NavEKF3_core::runYawEstimatorCorrection\(", "tree"),
    ("EKF3 magnetometer / yaw fusion", r"NavEKF3_core::SelectMagFusion\(", "tree"),
    ("EKF3 GPS and barometer fusion", r"NavEKF3_core::SelectVelPosFusion\(", "tree"),
    ("EKF3 airspeed fusion (select only)", r"NavEKF3_core::SelectTasFusion\(", "tree"),
    ("EKF3 sideslip / drag fusion", r"NavEKF3_core::SelectBetaDragFusion\(", "tree"),
    ("EKF3 range beacon, flow, body odometry", r"NavEKF3_core::Select\w+Fusion\(", "tree"),
    ("EKF3 output predictor", r"NavEKF3_core::calcOutputStates\(", "tree"),
    ("EKF3 mode control, sensor selection", r"NavEKF3_core::controlFilterModes\(", "tree"),
    ("EKF3 filter status", r"NavEKF3_core::updateFilterStatus\(", "tree"),
    (
        "EKF3 1 Hz tasks (origin, earth field)",
        r"NavEKF3_core::(moveEKFOrigin|checkUpdateEarthField)\(",
        "tree",
    ),
    ("EKF3 core, rest of UpdateFilter", r"NavEKF3_core::UpdateFilter\(", "rest"),
    ("DAL: copy of the sensors' state for EKF3", r"AP_DAL::start_frame\(", "tree"),
    (
        "EKF3 front end (core selection, error scores)",
        r"NavEKF3::\w+\(|AP_DAL::|errorScore",
        "rest",
    ),
    ("DCM (fallback estimator)", r"AP_AHRS::update_DCM\(", "tree"),
    ("AHRS: results out of EKF3 (update_EKF3 less the filter)", r"AP_AHRS::update_EKF3\(", "rest"),
    ("AHRS: update_state (published copies)", r"AP_AHRS::update_state\(", "tree"),
    ("AHRS: attitude view for the controllers", r"AP_AHRS_View::update\(", "tree"),
    ("AHRS::update, rest (flags, trim, AOA/SSA)", r"AP_AHRS::update\(bool\)", "rest"),
]


@dataclass
class Function:
    slot: int
    name: str
    calls: int
    child_calls: int
    descendant_calls: int
    inclusive_cpu: float
    self_cpu: float
    inclusive_wall: float
    max_wall: float
    max_cpu: float


@dataclass
class Phase:
    name: str
    header: dict[str, str]
    functions: dict[int, Function] = field(default_factory=dict)
    bits: dict[int, int] = field(default_factory=dict)
    signatures: list[dict[str, str]] = field(default_factory=list)
    worst: dict[str, str] = field(default_factory=dict)
    worst_functions: list[dict[str, str]] = field(default_factory=list)
    histogram: dict[int, int] = field(default_factory=dict)
    histogram_bin_us: int = 100
    series: list[tuple[int, int]] = field(default_factory=list)
    threads: dict[int, str] = field(default_factory=dict)
    samples: dict[int, int] = field(default_factory=dict)

    # In the twin a tick is one instruction and times are instruction counts.
    twin: bool = False

    @property
    def ticks_per_us(self) -> float:
        return 1.0 if self.twin else int(self.header["ticks_per_second"]) / 1e6

    @property
    def elapsed(self) -> int:
        return int(self.header["elapsed"])

    @property
    def inner(self) -> float:
        """Profiler ticks inside a timed call's own time."""
        return int(self.header["calibration_inner"]) / int(self.header["calibration_calls"])

    @property
    def outer(self) -> float:
        """Profiler ticks of a timed call that fall into its caller's time."""
        total = int(self.header["calibration_total"]) / int(self.header["calibration_calls"])
        return max(total - self.inner, 0.0)


class Symbols:
    """Functions of the image by their place in it, counted from the blob's start.

    Code that runs from RAM (blob.ld.in, RAM_CODE) is linked into .data: its
    place in the image is where .data is stored, as in port/profile.c.
    """

    def __init__(self, symbols: Path, linker_map: Path):
        marks = {}
        functions = []
        for line in symbols.read_text().splitlines():
            parts = line.split(" ", 3)
            if len(parts) == 3 and parts[2] in MARKS:
                marks[parts[2]] = int(parts[0], 16)
            elif len(parts) == 4 and parts[2] in "tTwW" and len(parts[1]) == 8:
                functions.append((int(parts[0], 16), int(parts[1], 16), parts[3]))
            elif len(parts) >= 3 and parts[1] in "tT":
                # Assembly routines (RVfplib) carry no size: they reach to
                # the next symbol.
                functions.append((int(parts[0], 16), 0, line.split(" ", 2)[2]))
        missing = MARKS - set(marks)
        if missing:
            sys.exit(f"error: {symbols} has no {', '.join(sorted(missing))}")
        self.marks = marks
        functions.sort()
        following = [start for start, _, _ in functions[1:]] + [functions[-1][0] + 2]
        self.addresses: list[int] = []
        self.starts: list[int] = []
        self.sizes: list[int] = []
        self.names: list[str] = []
        for (address, size, name), after in zip(functions, following):
            offset = self.offset_of(address)
            if offset is None:
                continue
            self.addresses.append(address)
            self.starts.append(offset)
            self.sizes.append(size or after - address)
            self.names.append(name)
        self.section_starts: list[int] = []
        self.section_ends: list[int] = []
        self.section_owners: list[str] = []
        self.section_objects: list[str] = []
        self.read_map(linker_map)

    def offset_of(self, address: int) -> int | None:
        """Place of a code address in the image; None outside it."""
        marks = self.marks
        if marks["__blob_start"] <= address < marks["__data_lma"]:
            return address - marks["__blob_start"]
        if marks["__data_start"] <= address < marks["__data_end"]:
            return address - marks["__data_start"] + marks["__data_lma"] - marks["__blob_start"]
        return None

    def read_map(self, linker_map: Path) -> None:
        """Which library each piece of code belongs to."""
        sections = []
        output = None
        pending = None
        for line in linker_map.read_text().splitlines():
            if line.startswith("."):
                output = line.split()[0]
                pending = None
                continue
            if output not in (".text", ".data"):
                continue
            entry = size_report.INPUT_SECTION.match(line)
            if entry is None and pending is not None:
                continued = size_report.CONTINUATION.match(line)
                if continued:
                    sections.append((pending, *continued.groups()))
                pending = None
                continue
            pending = None
            if entry:
                sections.append(entry.groups())
            elif size_report.INPUT_NAME_ONLY.match(line):
                pending = line.strip()
        code = [
            (int(a, 16), int(s, 16), p) for name, a, s, p in sections if name.startswith(".text")
        ]
        for address, size, path in sorted(code):
            offset = self.offset_of(address)
            if size == 0 or offset is None:
                continue
            owner, object_name = size_report.owner_of(path)
            if path.endswith("profile.o"):
                owner = PROFILER
            self.section_starts.append(offset)
            self.section_ends.append(offset + size)
            self.section_owners.append(owner)
            self.section_objects.append(object_name)

    def function(self, offset: int) -> str:
        section = bisect.bisect_right(self.section_starts, offset) - 1
        if section >= 0 and self.section_owners[section] == SOFT_FLOAT:
            # RVfplib's routines are full of local labels: name the routine
            # by its source file.
            return "RVfplib " + self.section_objects[section].removeprefix("softfloat_")[:-2]
        index = bisect.bisect_right(self.starts, offset) - 1
        if index < 0:
            return f"0x{offset:x}"
        if offset >= self.starts[index] + max(self.sizes[index], 2):
            return f"{self.names[index]} + 0x{offset - self.starts[index]:x}"
        return self.names[index]

    def library(self, offset: int) -> str:
        index = bisect.bisect_right(self.section_starts, offset) - 1
        if index < 0 or offset >= self.section_ends[index]:
            return "not in the map"
        return self.section_owners[index]


def log_lines(path: Path) -> list[str]:
    lines = []
    for raw in path.read_text(errors="replace").splitlines():
        _, tab, line = raw.partition("\t")
        lines.append(line if tab else raw)
    return lines


def parse(lines: list[str], symbols: Symbols, twin: bool) -> list[Phase]:
    phases: list[Phase] = []
    phase = None
    for line in lines:
        if not line.startswith("PROF "):
            continue
        kind = line.split(" ", 2)[1]
        values = dict(FIELD.findall(line))
        if kind == "begin":
            phase = Phase(values["phase"], values, twin=twin)
            phases.append(phase)
        elif phase is None:
            continue
        elif kind == "fn":
            phase.functions[int(values["slot"])] = Function(
                slot=int(values["slot"]),
                name=symbols.function(int(values["at"], 16)),
                calls=int(values["calls"]),
                child_calls=int(values["child_calls"]),
                descendant_calls=int(values["descendant_calls"]),
                inclusive_cpu=int(values["inclusive_cpu"]),
                self_cpu=int(values["self_cpu"]),
                inclusive_wall=int(values["inclusive_wall"]),
                max_wall=int(values["max_wall"]),
                max_cpu=int(values["max_cpu"]),
            )
        elif kind == "bit":
            phase.bits[int(values["bit"])] = int(values["slot"])
        elif kind == "signature":
            phase.signatures.append(values)
        elif kind == "worst":
            phase.worst = values
        elif kind == "worst_fn":
            phase.worst_functions.append(values)
        elif kind == "histogram":
            phase.histogram_bin_us = int(values["bin_us"])
            for item in line.split()[3:]:
                index, count = item.split(":")
                phase.histogram[int(index)] = int(count)
        elif kind == "series":
            for item in line.split()[2:]:
                wall, signature = item.split(":")
                phase.series.append((int(wall), int(signature)))
        elif kind == "thread":
            phase.threads[int(values["context"])] = values["name"]
        elif kind == "pc":
            for item in line.split()[2:]:
                key, count = item.split(":")
                phase.samples[int(key, 16)] = phase.samples.get(int(key, 16), 0) + int(count, 16)
    return phases


def corrected(phase: Phase) -> None:
    """Takes the profiler's own time out of every function's times."""
    inner, outer = phase.inner, phase.outer
    for function in phase.functions.values():
        function.self_cpu -= function.calls * inner + function.child_calls * outer
        below = function.calls * inner + function.descendant_calls * (inner + outer)
        function.inclusive_cpu -= below
        function.inclusive_wall -= below
        function.max_wall -= inner
        function.max_cpu -= inner
        function.self_cpu = max(function.self_cpu, 0.0)


def short(name: str, limit: int = 78) -> str:
    name = name.replace("NavEKF3_core::", "EKF3core::")
    name = re.sub(r"\(.*\)( const)?$", "()", name) if len(name) > limit else name
    return name if len(name) <= limit else name[: limit - 3] + "..."


def percent(ticks: float, phase: Phase) -> str:
    return f"{100 * ticks / phase.elapsed:.2f}%"


def microseconds(ticks: float, phase: Phase) -> str:
    value = ticks / phase.ticks_per_us
    return f"{value:.1f}" if value < 100 else f"{value:.0f}"


def step_rows(phase: Phase) -> list[tuple[str, float, float, float, float]]:
    """(label, calls, cpu ticks, largest single call in wall ticks, calls that did work)."""
    taken: set[int] = set()
    rows = []
    trees: list[Function] = []
    for label, pattern, kind in STEPS:
        matcher = re.compile(pattern)
        matched = [
            f for f in phase.functions.values() if f.slot not in taken and matcher.search(f.name)
        ]
        taken.update(f.slot for f in matched)
        if not matched:
            continue
        calls = sum(f.calls for f in matched)
        if kind == "tree":
            cpu = sum(f.inclusive_cpu for f in matched)
            trees += matched
        else:
            cpu = sum(f.self_cpu for f in matched)
        rows.append((label, calls, cpu, max(f.max_wall for f in matched), kind))
    return rows


def decomposition(phase: Phase) -> list[str]:
    seconds = phase.elapsed / int(phase.header["ticks_per_second"])
    root = next(
        (f for f in phase.functions.values() if f.name.startswith("AP_AHRS::update(")), None
    )
    out = [
        "| Part of `read_AHRS` | calls/s | mean cpu per call | longest call, wall | CPU |",
        "|---|---:|---:|---:|---:|",
    ]
    unit = "instructions" if phase.twin else "us"
    total = 0.0
    for label, calls, cpu, longest, kind in step_rows(phase):
        total += cpu
        note = " (own code)" if kind == "rest" else ""
        out.append(
            f"| {label}{note} | {calls / seconds:.0f} | {microseconds(cpu / calls, phase)} | "
            f"{microseconds(longest, phase)} | {percent(cpu, phase)} |"
        )
    if root is not None:
        out.append(
            f"| timed functions in none of the rows above | | | | "
            f"{percent(root.inclusive_cpu - total, phase)} |\n"
            f"| **`AP_AHRS::update` measured as a whole** | {root.calls / seconds:.0f} | "
            f"{microseconds(root.inclusive_cpu / root.calls, phase)} | "
            f"{microseconds(root.max_wall, phase)} | **{percent(root.inclusive_cpu, phase)}** "
            f"(wall {percent(root.inclusive_wall, phase)}) |"
        )
    out += ["", f"Times in {unit}.", ""]
    return out


def function_table(phase: Phase, limit: int) -> list[str]:
    seconds = phase.elapsed / int(phase.header["ticks_per_second"])
    out = [
        "| Function | calls/s | own code: CPU | mean per call | with what it calls: CPU | "
        "mean per call | longest call, wall |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    ordered = sorted(phase.functions.values(), key=lambda f: -f.self_cpu)
    for function in ordered[:limit]:
        out.append(
            f"| `{short(function.name)}` | {function.calls / seconds:.0f} | "
            f"{percent(function.self_cpu, phase)} | "
            f"{microseconds(function.self_cpu / function.calls, phase)} | "
            f"{percent(function.inclusive_cpu, phase)} | "
            f"{microseconds(function.inclusive_cpu / function.calls, phase)} | "
            f"{microseconds(function.max_wall, phase)} |"
        )
    rest = ordered[limit:]
    if rest:
        out.append(
            f"| the other {len(rest)} functions | {sum(f.calls for f in rest) / seconds:.0f} | "
            f"{percent(sum(f.self_cpu for f in rest), phase)} | | | | |"
        )
    out.append("")
    return out


def pattern_table(phase: Phase) -> list[str]:
    calls = sum(int(s["count"]) for s in phase.signatures)
    if calls == 0:
        return []
    out = [
        "| Functions that did real work in the call | calls | of all calls | every n-th call | "
        "mean wall | longest wall | CPU |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for signature in sorted(phase.signatures, key=lambda s: -int(s["cpu"])):
        mask = int(signature["mask"], 16)
        names = [
            short(phase.functions[phase.bits[bit]].name, 48).split("(")[0]
            for bit in sorted(phase.bits)
            if mask >> bit & 1 and phase.bits[bit] in phase.functions
        ]
        count = int(signature["count"])
        out.append(
            f"| {', '.join(f'`{n}`' for n in names) or 'none'} | {count} | "
            f"{100 * count / calls:.1f}% | {calls / count:.1f} | "
            f"{microseconds(int(signature['wall']) / count, phase)} | "
            f"{microseconds(int(signature['max_wall']), phase)} | "
            f"{percent(int(signature['cpu']), phase)} |"
        )
    out.append("")
    return out


def worst_call(phase: Phase) -> list[str]:
    if not phase.worst_functions:
        return []
    out = [
        f"The longest call: {microseconds(int(phase.worst['wall']), phase)} wall, "
        f"{microseconds(int(phase.worst['cpu']), phase)} cpu (uncorrected). Own code of each "
        "function in it, largest first:",
        "",
        "| Function | calls | own code |",
        "|---|---:|---:|",
    ]
    entries = sorted(phase.worst_functions, key=lambda e: -int(e["self_cpu"]))
    for entry in entries[:14]:
        function = phase.functions.get(int(entry["slot"]))
        name = short(function.name) if function else f"slot {entry['slot']}"
        own = int(entry["self_cpu"]) - int(entry["calls"]) * phase.inner
        out.append(f"| `{name}` | {entry['calls']} | {microseconds(own, phase)} |")
    out.append("")
    return out


def call_lengths(phase: Phase) -> list[str]:
    calls = sum(phase.histogram.values())
    if calls == 0:
        return []
    out = ["| Length of the call (wall) | calls | share |", "|---|---:|---:|"]
    edges = [0, 3, 5, 10, 20, 30, 40, 50, 60, 70, 80, 128]
    for low, high in zip(edges, edges[1:]):
        count = sum(c for index, c in phase.histogram.items() if low <= index < high)
        if count:
            bin_ms = phase.histogram_bin_us / 1000
            out.append(
                f"| {low * bin_ms:.1f} to {high * bin_ms:.1f} ms | {count} | "
                f"{100 * count / calls:.2f}% |"
            )
    out.append("")
    if not phase.twin and phase.series:
        long_calls = [i for i, (wall, _) in enumerate(phase.series) if wall >= 3000]
        gaps = defaultdict(int)
        for first, second in zip(long_calls, long_calls[1:]):
            gaps[second - first] += 1
        if gaps:
            text = ", ".join(f"{gap}: {count}" for gap, count in sorted(gaps.items())[:16])
            out += [
                f"Calls of 3 ms and more among the last {len(phase.series)}: {len(long_calls)}. "
                f"Main loops from one to the next (loops: times seen): {text}.",
                "",
            ]
    return out


def sample_tables(phase: Phase, symbols: Symbols, limit: int) -> list[str]:
    pc_bits = int(phase.header["key_pc_bits"])
    first_thread = int(phase.header["context_thread"])
    host = (1 << pc_bits) - 1
    in_root: dict[int, int] = defaultdict(int)
    main_outside: dict[int, int] = defaultdict(int)
    by_context: dict[int, dict[str, int]] = defaultdict(lambda: defaultdict(int))
    threads: dict[str, int] = defaultdict(int)
    for key, count in phase.samples.items():
        context = key >> pc_bits
        pc = key & host
        if context >= first_thread:
            threads[phase.threads.get(context, "other threads")] += count
        elif context == 0:
            main_outside[pc] += count
        else:
            in_root[pc] += count
            library = HOST if pc == host else symbols.library(pc << 1)
            by_context[context - 1][library] += count
    total = int(phase.header["samples"])
    root_samples = sum(in_root.values())
    out = [
        f"{total} samples, one per tick: {int(phase.header['idle_samples'])} in the idle "
        f"thread, {root_samples} in the main thread inside `AP_AHRS::update`, "
        f"{sum(main_outside.values())} in the main thread outside it, "
        + ", ".join(f"{count} in `{name}`" for name, count in sorted(threads.items()))
        + f"; {phase.header['samples_dropped']} not stored (table full). Threads that work "
        "right after a tick for less than a tick are under-sampled; see port/profile.h.",
        "",
    ]
    if root_samples == 0:
        return out

    def library_of(pc: int) -> str:
        return HOST if pc == host else symbols.library(pc << 1)

    def function_of(pc: int) -> str:
        return HOST if pc == host else symbols.function(pc << 1)

    def grouped(samples: dict[int, int], group) -> list[tuple[str, int]]:
        sums: dict[str, int] = defaultdict(int)
        for pc, count in samples.items():
            sums[group(pc)] += count
        return sorted(sums.items(), key=lambda item: -item[1])

    out += [
        "Inside `AP_AHRS::update`, by library the interrupted instruction belongs to:",
        "",
        "| Library | samples | of `AP_AHRS::update` | of the processor |",
        "|---|---:|---:|---:|",
    ]
    for library, count in grouped(in_root, library_of)[:14]:
        out.append(
            f"| {library} | {count} | {100 * count / root_samples:.1f}% | "
            f"{100 * count / total:.2f}% |"
        )
    out += [
        "",
        "Inside `AP_AHRS::update`, by function:",
        "",
        "| Function | library | samples | of `AP_AHRS::update` | of the processor |",
        "|---|---|---:|---:|---:|",
    ]
    libraries = {}
    for pc in in_root:
        libraries[function_of(pc)] = library_of(pc)
    for function, count in grouped(in_root, function_of)[:limit]:
        out.append(
            f"| `{short(function, 60)}` | {libraries[function]} | {count} | "
            f"{100 * count / root_samples:.1f}% | {100 * count / total:.2f}% |"
        )
    out += [
        "",
        "Where the time of each timed function's own code goes (the samples taken while it "
        "was the innermost timed function), for the functions with most samples:",
        "",
        "| Timed function | samples | its own instructions | RVfplib | libm | libgcc | "
        "AP_Math | other |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    ordered = sorted(by_context.items(), key=lambda item: -sum(item[1].values()))
    for slot, libraries_hit in ordered[:16]:
        function = phase.functions.get(slot)
        if function is None:
            continue
        count = sum(libraries_hit.values())
        own = symbols_library_of_function(function.name, symbols)
        shares = {
            "own": libraries_hit.get(own, 0),
            "soft": libraries_hit.get(SOFT_FLOAT, 0),
            "libm": libraries_hit.get("newlib libm", 0),
            "libgcc": libraries_hit.get("libgcc", 0),
            "math": libraries_hit.get("AP_Math", 0) if own != "AP_Math" else 0,
        }
        other = count - sum(shares.values())
        out.append(
            f"| `{short(function.name, 60)}` | {count} | "
            + " | ".join(f"{100 * v / count:.0f}%" for v in shares.values())
            + f" | {100 * other / count:.0f}% |"
        )
    out += [
        "",
        "The main thread outside `AP_AHRS::update`, by library:",
        "",
        "| Library | samples | of the processor |",
        "|---|---:|---:|",
    ]
    for library, count in grouped(main_outside, library_of)[:12]:
        out.append(f"| {library} | {count} | {100 * count / total:.2f}% |")
    out.append("")
    return out


def symbols_library_of_function(name: str, symbols: Symbols) -> str:
    """The library that holds a function, found by its name."""
    try:
        index = symbols.names.index(name)
    except ValueError:
        return ""
    return symbols.library(symbols.starts[index])


def report(out_dir: Path, log: str) -> list[str]:
    lines = log_lines(out_dir / log)
    if not any(line.startswith("PROF begin") for line in lines):
        return []
    symbols = Symbols(out_dir / "symbols.txt", out_dir / "blob.map")
    phases = parse(lines, symbols, twin=log != "board.log")
    out = [
        "## Profile of `Copter::read_AHRS`",
        "",
        "From the port's profiler (`ap_hal_baochip/port/profile.h`): the AHRS and EKF "
        "libraries are compiled with `-finstrument-functions`, and the tick interrupt samples "
        "the program counter. Only `AP_AHRS::update` (all of `read_AHRS`) and what it calls is "
        "timed. CPU is the time the main thread ran inside the function as share of the "
        "processor; it contains interrupt entry and exit, like FreeRTOS's thread times. "
        "Vector and matrix code, soft float and the C library are not timed on their own: "
        "their time is part of the function that calls them.",
        "",
    ]
    for phase in phases:
        corrected(phase)
        unit = "instructions" if phase.twin else "us"
        out += [
            f"### Phase `{phase.name}`",
            "",
            f"{phase.elapsed / int(phase.header['ticks_per_second']):.1f} s; the main thread ran "
            f"{percent(int(phase.header['main_cpu']), phase)} of it; "
            f"{phase.header['root_calls']} calls of `AP_AHRS::update`; "
            f"{len(phase.functions)} functions timed. One timed call costs "
            f"{microseconds(phase.inner + phase.outer, phase)} {unit} ({microseconds(phase.inner, phase)} "
            "inside the function's own time), measured at the start of the run and taken out of "
            f"every figure below. Problems: {phase.header['stack_errors']} stack errors, "
            f"{phase.header['touched_overflow']} / {phase.header['signature_overflow']} "
            "table overflows.",
            "",
        ]
        out += decomposition(phase)
        out += [
            "Calls of `AP_AHRS::update` by which functions ran 200 us or more of their own "
            "code in them (in the twin: 80,000 instructions):",
            "",
        ]
        out += pattern_table(phase)
        out += call_lengths(phase)
        out += worst_call(phase)
        out += ["Timed functions by their own code:", ""]
        out += function_table(phase, 40)
        out += ["#### Program counter samples", ""]
        out += sample_tables(phase, symbols, 40)
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("--log", default="board.log", help="board.log (default) or twin.log")
    args = parser.parse_args()
    lines = report(args.out_dir, args.log)
    if not lines:
        sys.exit(f"error: {args.out_dir / args.log} has no PROF lines")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
