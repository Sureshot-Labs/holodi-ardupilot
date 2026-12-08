#!/usr/bin/env python3
"""Tables of the fixed-point covariance experiment, from the logs of run.sh.

    summarise.py <logs-dir>      markdown on stdout

Instruction counts are exact (QEMU, -icount shift=0). Cycle figures are
estimates from the cycles-per-instruction values of research/ahrs-cost.md.
"""

import math
import re
import struct
import sys
from collections import defaultdict
from pathlib import Path

LOOP_HZ = 400
PHASES = [("ground", 45, 60), ("climb", 62, 70), ("manoeuvre", 70, 110), ("all", 0, 1000)]
KERNELS = ["orig", "restruct", "fixed"]
# research/ahrs-cost.md, section 2 (estimates from board samples over twin counts).
CPI_SOFT_FLOAT = 1.5
CPI_EKF_OWN = 4.0
# Fixed-point code: small loops, like the fixed-point Betaflight filters measured
# on the board (1.52 to 1.74, an earlier benchmark that is not part of this
# repository); 3.0 as a pessimistic bound.
CPI_FIXED = (1.6, 3.0)
CLOCK_HZ = 350e6
# Covariance prediction in the vehicle, Stabilize (ahrs-cost.md, section 2, board):
# mean time per call and share of the CPU; magnetometer fusion's share.
BOARD_COV_US = 633.0
COV_CPU_SHARE = 5.18
MAG_CPU_SHARE = 4.70
TRACE_STATE = 25  # words of filter state in a TRACE line, then 24 variances, then truth


def as_float(word: str) -> float:
    return struct.unpack("<f", struct.pack("<I", int(word, 16)))[0]


def fields(line: str) -> dict[str, str]:
    return dict(item.split("=", 1) for item in line.split() if "=" in item)


def phase_of(frame: int) -> list[str]:
    return [name for name, start, end in PHASES if start * LOOP_HZ <= frame < end * LOOP_HZ]


def records(log: Path) -> dict[str, list[dict[str, str]]]:
    by_phase: dict[str, list[dict[str, str]]] = defaultdict(list)
    for line in log.read_text().splitlines():
        if line.startswith("REC "):
            rec = fields(line)
            for name in phase_of(int(rec["frame"])):
                by_phase[name].append(rec)
    return by_phase


def mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else float("nan")


def standalone_table(logs: Path) -> list[str]:
    count = records(logs / "standalone-count.log")
    census = records(logs / "standalone-census.log")
    out = [
        "### Instructions per kernel call, stand-alone on recorded inputs (exact)",
        "",
        "| Phase | records | original float | restructured float | fixed point | "
        "speed-up fixed | speed-up restructured |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for name, _, _ in PHASES:
        recs = count[name]
        m = {k: mean([float(r[k]) for r in recs]) for k in KERNELS}
        out.append(
            f"| {name} | {len(recs)} | {m['orig']:,.0f} | {m['restruct']:,.0f} | "
            f"{m['fixed']:,.0f} | {m['orig'] / m['fixed']:.2f}x | "
            f"{m['orig'] / m['restruct']:.2f}x |"
        )
    out += [
        "",
        "### Soft-float share (census build, RVfplib calls wrapped and counted)",
        "",
        "| Phase | original: RVfplib calls | RVfplib instructions | own instructions | "
        "restructured: RVfplib calls | RVfplib instructions | fixed: RVfplib calls |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    for name, _, _ in PHASES:
        recs = census[name]
        base = count[name]
        sf_calls = mean([float(r["orig_sf_calls"]) for r in recs])
        sf = mean([float(r["orig_sf"]) for r in recs])
        own = mean([float(r["orig"]) for r in base]) - sf
        out.append(
            f"| {name} | {sf_calls:,.0f} | {sf:,.0f} | {own:,.0f} | "
            f"{mean([float(r['restruct_sf_calls']) for r in recs]):,.0f} | "
            f"{mean([float(r['restruct_sf']) for r in recs]):,.0f} | "
            f"{mean([float(r['fixed_sf_calls']) for r in recs]):,.0f} |"
        )
    out += cycle_estimate(count["manoeuvre"], census["manoeuvre"])
    return out


def cycle_estimate(count: list[dict[str, str]], census: list[dict[str, str]]) -> list[str]:
    orig = mean([float(r["orig"]) for r in count])
    fixed = mean([float(r["fixed"]) for r in count])
    sf = mean([float(r["orig_sf"]) for r in census])
    orig_cycles = sf * CPI_SOFT_FLOAT + (orig - sf) * CPI_EKF_OWN
    low, high = (fixed * cpi for cpi in CPI_FIXED)
    return [
        "",
        "### Estimated cycles per kernel call, manoeuvre (estimate, split model)",
        "",
        f"- Original: {sf:,.0f} RVfplib instructions at {CPI_SOFT_FLOAT} cycles + "
        f"{orig - sf:,.0f} own instructions at {CPI_EKF_OWN} = {orig_cycles:,.0f} cycles, "
        f"{orig_cycles / CLOCK_HZ * 1e6:.0f} us at 350 MHz.",
        f"- Fixed point: {fixed:,.0f} instructions at {CPI_FIXED[0]} to {CPI_FIXED[1]} "
        f"cycles = {low:,.0f} to {high:,.0f} cycles, {low / CLOCK_HZ * 1e6:.0f} to "
        f"{high / CLOCK_HZ * 1e6:.0f} us.",
        f"- Speed-up in cycles: {orig_cycles / high:.1f}x to {orig_cycles / low:.1f}x "
        f"(instructions: {orig / fixed:.2f}x).",
    ]


def profile_table(logs: Path) -> list[str]:
    stages = [
        "build F from q, delta angle, delta velocity; per-state exponents; scale F",
        "convert P (264 floats) to scaled Q1.30",
        "A = F' Q (rows 0..9, about 1,250 multiply-adds)",
        "P' = A F'^T for the 0..9 block (213 multiply-adds), noise, convert 195 results to float",
        "write back, process noise on the diagonal of states 10..",
    ]
    out = [
        "### Where the fixed-point kernel's instructions go (profile build, all records)",
        "",
        "| Stage | instructions per call |",
        "|---|---:|",
    ]
    for line in (logs / "standalone-profile.log").read_text().splitlines():
        if line.startswith("PROFILE "):
            f = fields(line)
            out.append(f"| {stages[int(f['stage']) - 1]} | {int(f['insn_mean']):,} |")
    out.append("")
    out.append("Each stage includes about 10 instructions of the profile's counter read.")
    return out


def error_lines(log: Path) -> dict[tuple[str, str], dict[str, str]]:
    result = {}
    for line in log.read_text().splitlines():
        if line.startswith("ERR "):
            f = fields(line)
            result[(f["phase"], f["name"])] = f
    return result


def error_table(log: Path, title: str) -> list[str]:
    errs = error_lines(log)
    out = [
        f"### {title}",
        "",
        "| Phase | comparison | calls | scaled error: max | mean | diagonal: max | "
        "relative (elements >= 1e-3 of scale): max | not positive definite |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    names = ["orig_vs_double", "restruct_vs_double", "fixed_vs_double", "fixed_vs_orig"]
    for phase, _, _ in PHASES:
        for name in names:
            f = errs.get((phase, name))
            if f is None:
                continue
            out.append(
                f"| {phase} | {name.replace('_vs_', ' vs ')} | {f['calls']} | "
                f"{as_float(f['scaled_max']):.2e} | {as_float(f['scaled_mean']):.2e} | "
                f"{as_float(f['diag_max']):.2e} | {as_float(f['rel_max']):.2e} | {f['not_pd']} |"
            )
    return out


def fxp_lines(log: Path) -> dict[str, dict[str, str]]:
    result = {}
    for line in log.read_text().splitlines():
        if line.startswith("FXP mode="):
            f = fields(line)
            result[f["phase"]] = f
        elif line.startswith("FXP counters"):
            result["counters"] = fields(line)
    return result


def ekf_lines(log: Path) -> dict[str, dict[str, str]]:
    return {
        fields(line)["phase"]: fields(line)
        for line in log.read_text().splitlines()
        if line.startswith("EKF phase=")
    }


def in_ekf_table(logs: Path) -> list[str]:
    modes = [
        ("orig", "original (block in place)"),
        ("restruct", "restructured float"),
        ("fixed", "fixed point"),
    ]
    fxp = {mode: fxp_lines(logs / f"ekf-{mode}.log") for mode, _ in modes}
    ekf = {mode: ekf_lines(logs / f"ekf-{mode}.log") for mode, _ in modes}
    out = [
        "### Inside the EKF3 bench, closed loop (exact)",
        "",
        "Kernel: the replaced block. Function: all of `CovariancePrediction`. "
        "`UpdateFilter`: millions of instructions per second of flight, all of EKF3.",
        "",
        "| Phase | variant | kernel mean | kernel max | function mean | function max | "
        "`UpdateFilter` M instr/s |",
        "|---|---|---:|---:|---:|---:|---:|",
    ]
    for phase in ["ground", "climb", "manoeuvre"]:
        for mode, label in modes:
            f = fxp[mode][phase]
            e = ekf[mode][phase]
            out.append(
                f"| {phase} | {label} | {int(f['kernel_mean']):,} | {int(f['kernel_max']):,} | "
                f"{int(f['function_mean']):,} | {int(f['function_max']):,} | "
                f"{int(e['insn_per_s']) / 1e6:.2f} |"
            )
    counters = fxp_lines(logs / "ekf-fixedchk.log")["counters"]
    out += [
        "",
        "Range checks of the fixed-point kernel over the closed-loop run (checked build): "
        + ", ".join(f"{key} {value}" for key, value in counters.items())
        + ".",
    ]
    return out


def extrapolation(logs: Path) -> list[str]:
    orig = int(fxp_lines(logs / "ekf-orig.log")["manoeuvre"]["function_mean"])
    fixed = int(fxp_lines(logs / "ekf-fixed.log")["manoeuvre"]["function_mean"])
    cpi_board = BOARD_COV_US * CLOCK_HZ / 1e6 / orig
    out = [
        "### Extrapolation to the vehicle (estimate)",
        "",
        f"`CovariancePrediction` takes {BOARD_COV_US:.0f} us per call on the board in "
        f"Stabilize ({COV_CPU_SHARE}% of the CPU); the bench counts {orig:,} instructions per "
        f"call in flight, so the float function runs at about {cpi_board:.2f} cycles per "
        f"instruction (board time of the vehicle over the bench's count: two builds). With the "
        f"fixed-point kernel the function is {fixed:,} instructions.",
        "",
        "| Cycles per instruction assumed for the fixed-point function | time per call | "
        "CPU share | saved |",
        "|---|---:|---:|---:|",
    ]
    cases = [
        (f"{cpi_board:.2f}, as the float function", cpi_board),
        (f"{CPI_FIXED[0]}, as the fixed-point Betaflight filters on the board", CPI_FIXED[0]),
        (f"{CPI_FIXED[1]}, pessimistic", CPI_FIXED[1]),
    ]
    for label, cpi in cases:
        us = fixed * cpi / (CLOCK_HZ / 1e6)
        share = COV_CPU_SHARE * us / BOARD_COV_US
        out.append(f"| {label} | {us:.0f} us | {share:.1f}% | {COV_CPU_SHARE - share:.1f} points |")
    low = BOARD_COV_US / (fixed * CPI_FIXED[1] / (CLOCK_HZ / 1e6))
    high = BOARD_COV_US / (fixed * CPI_FIXED[0] / (CLOCK_HZ / 1e6))
    out += [
        "",
        f"By analogy (not measured): if 3-axis magnetometer fusion ({MAG_CPU_SHARE}% of the "
        f"CPU) gained the same {low:.1f}x to {high:.1f}x, it would take "
        f"{MAG_CPU_SHARE / high:.1f}% to {MAG_CPU_SHARE / low:.1f}%.",
    ]
    return out


def traces(log: Path) -> dict[int, list[float]]:
    result = {}
    for line in log.read_text().splitlines():
        if line.startswith("TRACE "):
            parts = line.split()
            result[int(parts[1].split("=")[1])] = [as_float(w) for w in parts[2:]]
    return result


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def deviation(a: list[float], b: list[float]) -> dict[str, float]:
    """Differences between two TRACE rows: attitude, velocity, position, biases, P."""
    att = max(abs(wrap(a[22 + i] - b[22 + i])) for i in range(3)) * 180 / math.pi
    vel = math.dist(a[4:7], b[4:7])
    pos = math.dist(a[7:10], b[7:10])
    gyro = max(abs(a[10 + i] - b[10 + i]) for i in range(3))
    accel = max(abs(a[13 + i] - b[13 + i]) for i in range(3))
    variances = [
        abs(a[TRACE_STATE + i] - b[TRACE_STATE + i]) / b[TRACE_STATE + i]
        for i in range(24)
        if b[TRACE_STATE + i] > 0
    ]
    return {
        "att": att,
        "vel": vel,
        "pos": pos,
        "gyro": gyro,
        "accel": accel,
        "pvar": max(variances, default=0.0),
    }


def truth_error(row: list[float]) -> dict[str, float]:
    truth = row[TRACE_STATE + 24 :]
    att = max(abs(wrap(row[22 + i] - truth[6 + i])) for i in range(3)) * 180 / math.pi
    return {
        "att": att,
        "vel": math.dist(row[4:7], truth[3:6]),
        "pos": math.dist(row[7:10], truth[0:3]),
    }


def closed_loop_table(logs: Path) -> list[str]:
    reference = traces(logs / "ekf-orig.log")
    out = [
        "### Closed loop: filter state against the original float filter (10 Hz samples)",
        "",
        "Largest difference over the phase. Attitude in degrees (largest Euler angle), "
        "velocity m/s, position m, gyro bias rad/s, accelerometer bias m/s^2, "
        "variances relative.",
        "",
        "| Phase | variant | attitude | velocity | position | gyro bias | accel bias | variances |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    for mode in ["capture", "restruct", "fixed", "fixedchk"]:
        other = traces(logs / f"ekf-{mode}.log")
        for phase, start, end in PHASES[:3]:
            times = [t for t in reference if start * 1000 <= t < end * 1000 and t in other]
            worst: dict[str, float] = defaultdict(float)
            for t in times:
                for key, value in deviation(other[t], reference[t]).items():
                    worst[key] = max(worst[key], value)
            out.append(
                f"| {phase} | {mode} | {worst['att']:.2e} | {worst['vel']:.2e} | "
                f"{worst['pos']:.2e} | {worst['gyro']:.2e} | {worst['accel']:.2e} | "
                f"{worst['pvar']:.2e} |"
            )
    out += [
        "",
        "### Closed loop: error against the true trajectory (RMS / max over the phase)",
        "",
        "| Phase | variant | attitude (deg) | velocity (m/s) | position (m) |",
        "|---|---|---:|---:|---:|",
    ]
    for mode in ["orig", "restruct", "fixed"]:
        rows = traces(logs / f"ekf-{mode}.log")
        for phase, start, end in PHASES[:3]:
            errs = [truth_error(r) for t, r in rows.items() if start * 1000 <= t < end * 1000]
            cells = []
            for key in ["att", "vel", "pos"]:
                values = [e[key] for e in errs]
                rms = math.sqrt(mean([v * v for v in values]))
                cells.append(f"{rms:.3f} / {max(values):.3f}")
            out.append(f"| {phase} | {mode} | " + " | ".join(cells) + " |")
    return out


def main() -> None:
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    logs = Path(sys.argv[1])
    check = next(
        line
        for line in (logs / "standalone-count.log").read_text().splitlines()
        if line.startswith("CHECK ")
    )
    census_counters = next(
        line
        for line in (logs / "standalone-census.log").read_text().splitlines()
        if line.startswith("FXP counters")
    )
    match = re.search(r"orig_mismatch=(\d+)", check)
    lines = [
        "# Fixed-point covariance prediction: results",
        "",
        "Generated by `tools/summarise.py` from `build/logs`. "
        f"Stand-alone check: {check.removeprefix('CHECK ')} (the extracted original must "
        "reproduce the EKF's own result bit for bit: "
        f"{'yes' if match and match.group(1) == '0' else 'NO'}). "
        f"Fixed-point range checks on the records (checked build): "
        f"{census_counters.removeprefix('FXP counters ')}.",
        "",
    ]
    lines += standalone_table(logs) + [""]
    lines += profile_table(logs) + [""]
    lines += in_ekf_table(logs) + [""]
    lines += extrapolation(logs) + [""]
    lines += error_table(
        logs / "standalone-count.log", "Accuracy per call, stand-alone on the recorded inputs"
    ) + [""]
    lines += error_table(
        logs / "ekf-compare.log",
        "Accuracy per call, every call of the run (open loop on the float filter's trajectory)",
    ) + [""]
    lines += closed_loop_table(logs) + [""]
    print("\n".join(lines))


if __name__ == "__main__":
    main()
