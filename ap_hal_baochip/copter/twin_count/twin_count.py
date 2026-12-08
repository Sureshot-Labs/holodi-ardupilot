#!/usr/bin/env python3
"""Exact instruction and call counts per function inside Copter::read_AHRS.

    twin_count.py <case>          a copter case that build.sh or variant.sh has built

Runs the case's twin in QEMU with count_plugin.c, which counts every
instruction executed between the entry of AP_AHRS::update and the entry of
the next scheduler task, per function, for three stretches of the flight:
ground (45 to 55 s), Stabilize (75 to 85 s) and Loiter (95 to 105 s). The
image is not instrumented; the counts are those of the image as it flies.
The two threads that preempt read_AHRS are left out from the function that
starts their work to the call that ends it (the timer thread's 1 kHz
processes, the bench thread's world step); the tick interrupt and the thread
switches stay in.

Run inside the toolchain shell. Writes twin-count.txt (the plugin's output)
and twin-count.md into dabao/out/ap-hal/<case>/.
"""

import argparse
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import profile_report  # noqa: E402

DABAO = HERE.parents[2] / "dabao"
TWIN_SHIFT = 0x2000_0000
ROOT = "AP_AHRS::update(bool)"
STOP = "Copter::read_inertia()"
# Work of the threads that preempt the main thread: from / to.
SUSPEND = ["Baochip::Scheduler::run_timers()", "port_world_pause"]
RESUME = ["xTaskDelayUntil", "port_world_resume"]
# Seconds of the flight; the twin's log gives the main loop count there.
WINDOWS = {"ground": (45, 55), "stabilize": (75, 85), "loiter": (95, 105)}
LIBM = "newlib libm"
# Double-precision soft-float routines of RVfplib and libgcc.
DOUBLE_SOFT_FLOAT = re.compile(
    r"(RVfplib )?__((add|sub|mul|div)df3|negdf2|extendsfdf2|truncdfsf2|fix(uns)?df[sd]i"
    r"|float(un)?[sd]idf|(eq|ne|lt|le|gt|ge|unord)df2)"
)


def loops_at(log: Path) -> dict[int, int]:
    """Main loops done at each STATE line's time, in seconds."""
    loops = {}
    for line in log.read_text(errors="replace").splitlines():
        match = re.match(r"STATE t_ms=(\d+) .* loops=(\d+)", line)
        if match:
            loops[int(match.group(1)) // 1000] = int(match.group(2))
    return loops


def build_plugin(work: Path) -> Path:
    qemu = Path(subprocess.check_output(["which", "qemu-system-riscv32"], text=True).strip())
    include = qemu.resolve().parents[1] / "include"
    plugin = work / "count_plugin.dylib"
    subprocess.check_call(
        ["cc", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC"]
        + ["-undefined", "dynamic_lookup", f"-I{HERE / 'shim'}", f"-I{include}"]
        + [str(HERE / "count_plugin.c"), "-o", str(plugin)]
    )
    return plugin


def write_symbols(symbols: profile_report.Symbols, path: Path) -> dict[str, int]:
    """The plugin's symbol file; returns the twin address of each function."""
    addresses = {}
    with path.open("w") as out:
        rows = zip(symbols.addresses, symbols.starts, symbols.sizes, symbols.names)
        for board_address, start, size, name in sorted(rows):
            address = board_address + TWIN_SHIFT
            addresses.setdefault(name, address)
            library = symbols.library(start)
            label = f"{library}\t{symbols.function(start)}"
            # RVfplib's local labels are not calls; its routines begin with "__".
            entry = int(library != profile_report.SOFT_FLOAT or name.startswith("__"))
            out.write(f"{address:x} {max(size, 2):x} {entry} {label}\n")
    return addresses


def parse_counts(path: Path) -> dict[str, tuple[int, dict[tuple[str, str], list[int]]]]:
    """window -> (root calls, (library, function) -> [instructions, calls])."""
    result = {}
    counts = None
    for line in path.read_text().splitlines():
        if line.startswith("window "):
            _, name, _, calls = line.split()
            counts = defaultdict(lambda: [0, 0])
            result[name] = (int(calls), counts)
        elif counts is not None and not line.startswith("#"):
            instructions, calls, label = line.split(" ", 2)
            library, _, function = label.partition("\t")
            entry = counts[(library, function or library)]
            entry[0] += int(instructions)
            entry[1] += int(calls)
    return result


def table(name: str, root_calls: int, counts: dict[tuple[str, str], list[int]]) -> list[str]:
    total = sum(entry[0] for entry in counts.values())
    seconds = WINDOWS[name][1] - WINDOWS[name][0]
    out = [
        f"### {name}: {WINDOWS[name][0]} to {WINDOWS[name][1]} s",
        "",
        f"{root_calls} calls of `read_AHRS`, {total / root_calls:,.0f} instructions per call, "
        f"{total / seconds / 1e6:.1f} million per second.",
        "",
        "| Library | instructions per call of `read_AHRS` | share |",
        "|---|---:|---:|",
    ]
    libraries: dict[str, int] = defaultdict(int)
    for (library, _), entry in counts.items():
        libraries[library] += entry[0]
    for library, instructions in sorted(libraries.items(), key=lambda item: -item[1])[:12]:
        out.append(
            f"| {library} | {instructions / root_calls:,.0f} | {100 * instructions / total:.1f}% |"
        )
    out += [
        "",
        "| Function | library | calls per call of `read_AHRS` | instructions per call of it | "
        "instructions per call of `read_AHRS` | share |",
        "|---|---|---:|---:|---:|---:|",
    ]
    ordered = sorted(counts.items(), key=lambda item: -item[1][0])
    for (library, function), (instructions, calls) in ordered[:45]:
        each = f"{instructions / calls:,.0f}" if calls else ""
        out.append(
            f"| `{profile_report.short(function, 70)}` | {library} | {calls / root_calls:,.1f} | "
            f"{each} | {instructions / root_calls:,.0f} | {100 * instructions / total:.2f}% |"
        )
    doubles = [
        (function, entry)
        for (library, function), entry in counts.items()
        if DOUBLE_SOFT_FLOAT.fullmatch(function)
        or (library == LIBM and not function.split("(")[0].endswith("f"))
    ]
    out += ["", "Double-precision routines (soft float and libm) reached inside `read_AHRS`:", ""]
    if doubles:
        out += [
            "| Function | calls per call of `read_AHRS` | instructions per call of `read_AHRS` |"
        ]
        out += ["|---|---:|---:|"]
        for function, (instructions, calls) in sorted(doubles, key=lambda item: -item[1][0]):
            out.append(
                f"| `{function}` | {calls / root_calls:.3f} | {instructions / root_calls:,.1f} |"
            )
    else:
        out.append("None.")
    out.append("")
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case")
    args = parser.parse_args()
    out_dir = DABAO / "out" / "ap-hal" / args.case
    work = DABAO / "build" / "ap-hal" / args.case
    twin = work / "twin.elf"
    if not twin.exists():
        sys.exit(f"error: {twin} is missing; build the case first")
    loops = loops_at(out_dir / "twin.log")
    try:
        windows = "/".join(
            f"{name}:{loops[first]}:{loops[last]}" for name, (first, last) in WINDOWS.items()
        )
    except KeyError as missing:
        sys.exit(f"error: {out_dir / 'twin.log'} has no STATE line at {missing} s")
    symbols = profile_report.Symbols(out_dir / "symbols.txt", out_dir / "blob.map")
    addresses = write_symbols(symbols, work / "count.symbols")
    plugin = build_plugin(work)
    counts_file = out_dir / "twin-count.txt"
    options = (
        f"{plugin},symbols={work / 'count.symbols'},root={addresses[ROOT]:x},"
        f"stop={addresses[STOP]:x},"
        f"suspend={'/'.join(f'{addresses[name]:x}' for name in SUSPEND)},"
        f"resume={'/'.join(f'{addresses[name]:x}' for name in RESUME)},"
        f"windows={windows},out={counts_file}"
    )
    subprocess.run(
        ["qemu-system-riscv32", "-M", "virt", "-cpu", "rv32,f=off,d=off,zfa=off", "-m", "64M"]
        + ["-bios", "none", "-nographic", "-monitor", "none", "-serial", "stdio"]
        + ["-icount", "shift=0", "-kernel", str(twin), "-plugin", options],
        stdout=subprocess.DEVNULL,
        timeout=3600,
        check=False,
    )
    write_report(args.case, out_dir, counts_file)


def write_report(case: str, out_dir: Path, counts_file: Path) -> None:
    lines = [
        f"# Instructions inside `Copter::read_AHRS`: `{case}` in the QEMU twin",
        "",
        "Exact counts from `ap_hal_baochip/copter/twin_count`: every instruction executed "
        "between the entry of `AP_AHRS::update` and the entry of the next scheduler task "
        "(`Copter::read_inertia`), per function. The image is the one that flies; nothing in "
        "it is instrumented. The work of the two threads that preempt `read_AHRS` is left "
        "out (the timer thread's 1 kHz processes and the bench thread's step of the simulated "
        "world); the tick interrupt and the thread switches are counted. RVfplib's routines "
        "are named by their source file (`__addsf3` holds addition and, entered through "
        "`__subsf3`, subtraction).",
        "",
    ]
    for name, (root_calls, counts) in parse_counts(counts_file).items():
        lines += table(name, root_calls, counts)
    (out_dir / "twin-count.md").write_text("\n".join(lines))
    print(f"wrote {out_dir / 'twin-count.md'}")


if __name__ == "__main__":
    main()
