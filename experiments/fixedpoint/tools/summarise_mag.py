#!/usr/bin/env python3
"""Tables of the fixed-point magnetometer-fusion experiment, from the logs of run.sh.

    summarise_mag.py <logs-dir>      markdown on stdout

Instruction counts are exact (QEMU, -icount shift=0). Times and CPU shares are
estimates from board measurements in research/ahrs-cost.md and say so.
"""

import math
import sys
from collections import defaultdict
from pathlib import Path

from summarise import (
    CLOCK_HZ,
    CPI_FIXED,
    PHASES,
    TRACE_STATE,
    as_float,
    deviation,
    ekf_lines,
    fields,
    fxp_lines,
    mean,
    phase_of,
    traces,
    truth_error,
)

KERNELS = ["orig", "restruct", "fixed", "fixedb"]
LABELS = {
    "orig": "original float",
    "restruct": "rank-one float",
    "fixed": "fixed point (a)",
    "fixedb": "fixed point (b)",
}
FLIGHT = PHASES[1:3]  # 3-axis fusion runs in flight only; on the ground EKF3 fuses heading
# research/ahrs-cost.md (board, unprofiled and profiled copter, Stabilize).
BOARD_MAG_CALL_MS = 4.97 + 0.22  # FuseMagnetometer's own code + its three ForceSymmetry calls
BOARD_MAG_RATE = 8.9  # 3-axis fusions per second
MAG_CPU_SHARE = 4.70  # magnetometer / yaw fusion row, per cent of the CPU
BOARD_COV_US = 633.0  # CovariancePrediction per call
COV_RATE = 82.0  # filter steps per second
COV_IN_LONGEST_MS = 0.60  # CovariancePrediction inside the longest read_AHRS call
LONGEST_READ_AHRS_MS = 7.76  # baseline copter, Stabilize (7.71 Loiter)
MAG_CAL2_LONGEST_MS = (3.8, 4.0)  # EK3_MAG_CAL 2 (copter-tuned / copter-x-mag_heading)
MAG_CAL2_SAVED = 4.4  # points, copter-x-mag_heading
RATIO_WORD = TRACE_STATE + 24 + 9  # first test-ratio word of a TRACE line
RATIO_NAMES = ["vel", "pos", "hgt", "mag x", "mag y", "mag z"]
MODES_VS_FLOAT = [
    "magcapture",
    "magrestruct",
    "magfixed",
    "magfixedb",
    "magfixedchk",
    "bothfixed",
    "bothfixedb",
]


def prefixed(log: Path, prefix: str) -> list[dict[str, str]]:
    return [fields(line) for line in log.read_text().splitlines() if line.startswith(prefix)]


def mag_records(log: Path) -> dict[str, list[dict[str, str]]]:
    by_phase: dict[str, list[dict[str, str]]] = defaultdict(list)
    for rec in prefixed(log, "MREC "):
        for name in phase_of(int(rec["frame"])):
            by_phase[name].append(rec)
    return by_phase


def per_call(recs: list[dict[str, str]], kernel: str) -> list[int]:
    """Kernel instructions per FuseMagnetometer call: innovation variances + three axes."""
    calls: dict[str, int] = defaultdict(int)
    innov = "fixed" if kernel == "fixedb" else kernel
    for r in recs:
        calls[r["idx"]] += int(r[kernel])
        if r["axis"] == "0":
            calls[r["idx"]] += int(r[f"innov_{innov}"])
    return list(calls.values())


def standalone_tables(logs: Path) -> list[str]:
    count = mag_records(logs / "magalone-count.log")
    census = mag_records(logs / "magalone-census.log")
    out = [
        "### Instructions per call, stand-alone on recorded inputs (exact)",
        "",
        "One axis: H, K, KHP, health check, P -= KHP, ForceSymmetry (the part replaced in "
        "`fxm_axis`). Innovation variances: the three generated expressions. Per fusion: "
        "innovation variances plus three axes, mean and largest over the recorded calls.",
        "",
        "| Phase | axis calls | kernel | one axis | innovation variances | per fusion: mean | "
        "per fusion: max | speed-up |",
        "|---|---:|---|---:|---:|---:|---:|---:|",
    ]
    for name, _, _ in FLIGHT + PHASES[3:]:
        recs = count[name]
        if not recs:
            continue
        base = mean(per_call(recs, "orig"))
        for kernel in KERNELS:
            innov = "fixed" if kernel == "fixedb" else kernel
            axis0 = [r for r in recs if r["axis"] == "0"]
            calls = per_call(recs, kernel)
            out.append(
                f"| {name} | {len(recs)} | {LABELS[kernel]} | "
                f"{mean([float(r[kernel]) for r in recs]):,.0f} | "
                f"{mean([float(r[f'innov_{innov}']) for r in axis0]):,.0f} | "
                f"{mean(calls):,.0f} | {max(calls):,} | {base / mean(calls):.1f}x |"
            )
    out += [
        "",
        "### Soft-float share (census build, RVfplib calls wrapped and counted)",
        "",
        "| Phase | kernel | one axis: RVfplib calls | RVfplib instructions | own instructions | "
        "innovation variances: RVfplib calls |",
        "|---|---|---:|---:|---:|---:|",
    ]
    for name, _, _ in FLIGHT:
        recs = census[name]
        base = count[name]
        for kernel in KERNELS:
            innov = "fixed" if kernel == "fixedb" else kernel
            sf = mean([float(r[f"{kernel}_sf"]) for r in recs])
            total = mean([float(r[kernel]) for r in base])
            axis0 = [r for r in recs if r["axis"] == "0"]
            out.append(
                f"| {name} | {LABELS[kernel]} | "
                f"{mean([float(r[f'{kernel}_sf_calls']) for r in recs]):,.0f} | {sf:,.0f} | "
                f"{total - sf:,.0f} | "
                f"{mean([float(r[f'innov_{innov}_sf_calls']) for r in axis0]):,.0f} |"
            )
    return out


def profile_table(logs: Path) -> list[str]:
    stages = {
        "orig": [
            "H and K (generated)",
            "KHP (8 products per element) and health check",
            "P -= KHP",
            "ForceSymmetry",
        ],
        "fixed": [
            "per-state exponents, P to Q1.30 (one triangle)",
            "H scaled, v = H P (64-bit), g, K",
            "health check, Q -= g g^T",
            "Q to float (one triangle, mirrored)",
        ],
        "fixedb": [
            "per-state exponents, the 8 rows of P that H P needs to Q1.30",
            "H scaled, v = H P (64-bit), g, K",
            "v to float, health check",
            "P -= K v^T in float (one triangle, mirrored)",
        ],
    }
    out = [
        "### Where one axis call's instructions go (profile build, all records)",
        "",
        "| Kernel | stage | instructions |",
        "|---|---|---:|",
    ]
    for f in prefixed(logs / "magalone-profile.log", "MPROFILE "):
        kernel = f["kernel"]
        out.append(
            f"| {LABELS[kernel]} | {stages[kernel][int(f['stage']) - 1]} | "
            f"{int(f['insn_mean']):,} |"
        )
    out.append("")
    out.append("Each stage includes about 10 instructions of the profile's counter read.")
    return out


def fxm_lines(log: Path) -> dict[str, dict[str, str]]:
    result = {}
    for line in log.read_text().splitlines():
        if line.startswith("FXM mode="):
            result[fields(line)["phase"]] = fields(line)
        elif line.startswith("FXM counters"):
            result["counters"] = fields(line)
    return result


def in_ekf_table(logs: Path) -> list[str]:
    modes = [
        ("magorig", "original float"),
        ("magrestruct", "rank-one float"),
        ("magfixed", "fixed point (a)"),
        ("magfixedb", "fixed point (b)"),
        ("bothfixed", "both kernels fixed (a)"),
        ("bothfixedb", "both kernels fixed (b)"),
    ]
    out = [
        "### Inside the EKF3 bench, closed loop (exact)",
        "",
        "`FuseMagnetometer`: whole calls that fused (with ConstrainVariances, state "
        "correction and the rest of ArduPilot's float code). Kernels: the replaced "
        "arithmetic within them (not counted in the original, which runs in place). "
        "`UpdateFilter`: all of EKF3, millions of instructions per second of flight and "
        "the longest single call (one filter step).",
        "",
        "| Phase | variant | fusions | `FuseMagnetometer` mean | max | kernels mean | "
        "`UpdateFilter` M instr/s | `UpdateFilter` longest |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    for phase, _, _ in FLIGHT:
        for mode, label in modes:
            f = fxm_lines(logs / f"ekf-{mode}.log")[phase]
            e = ekf_lines(logs / f"ekf-{mode}.log")[phase]
            kernel = int(f["kernel_mean"])
            out.append(
                f"| {phase} | {label} | {f['fused_calls']} | {int(f['fused_mean']):,} | "
                f"{int(f['fused_max']):,} | {kernel:,} | "
                f"{int(e['insn_per_s']) / 1e6:.2f} | {int(e['insn_max']):,} |"
            )
    plain = ekf_lines(logs / "ekf-orig.log")
    counted = ekf_lines(logs / "ekf-magorig.log")
    out += [
        "",
        "Calls that returned before fusing (manoeuvre, original): "
        f"{fxm_lines(logs / 'ekf-magorig.log')['manoeuvre']['other_calls']}. "
        "Baseline check: `UpdateFilter` in the manoeuvres "
        f"{int(plain['manoeuvre']['insn_per_s']) / 1e6:.2f} M/s with ArduPilot's file "
        f"unchanged, {int(counted['manoeuvre']['insn_per_s']) / 1e6:.2f} M/s with the "
        "counter around `FuseMagnetometer`.",
    ]
    for mode in ["magfixedchk", "magcompare"]:
        counters = fxm_lines(logs / f"ekf-{mode}.log")["counters"]
        out.append("")
        out.append(
            f"Range checks, `ekf-{mode}` (checked fixed-point build, every call of the run): "
            + ", ".join(f"{key} {value}" for key, value in counters.items())
            + "."
        )
    return out


def error_table(log: Path, title: str) -> list[str]:
    errs = {(f["phase"], f["name"]): f for f in prefixed(log, "MERR ")}
    gains = {(f["phase"], f["name"]): f for f in prefixed(log, "MGAIN ")}
    out = [
        f"### {title}",
        "",
        "Covariance after one axis against the double-precision original on the same input "
        "P and S: `scaled` = |P_ij - R_ij| / sqrt(R_ii R_jj), largest element per call; "
        "`relative` over elements of at least 1e-3 of their scale. K: largest |K_i - R_i| "
        "over the largest |R_i|. S: relative error of the innovation variances.",
        "",
        "| Phase | kernel | axis calls | scaled: max | mean | diagonal: max | relative: max | "
        "not pos. def. | K: max | health differs | S: max |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for phase, _, _ in FLIGHT + PHASES[3:]:
        for kernel in KERNELS:
            name = f"{kernel}_vs_double"
            f = errs.get((phase, name))
            g = gains.get((phase, name))
            if f is None or g is None or f["calls"] == "0":
                continue
            out.append(
                f"| {phase} | {LABELS[kernel]} | {f['calls']} | "
                f"{as_float(f['scaled_max']):.2e} | {as_float(f['scaled_mean']):.2e} | "
                f"{as_float(f['diag_max']):.2e} | {as_float(f['rel_max']):.2e} | "
                f"{f['not_pd']} | {as_float(g['k_rel_max']):.2e} | {g['health_differs']} | "
                f"{as_float(g['s_rel_max']):.2e} |"
            )
    return out


def ratio_difference(a: list[float], b: list[float]) -> float:
    return max(abs(a[RATIO_WORD + i] - b[RATIO_WORD + i]) for i in range(6))


def closed_loop_tables(logs: Path) -> list[str]:
    reference = traces(logs / "ekf-magorig.log")
    plain = traces(logs / "ekf-orig.log")
    same = all(plain[t][:RATIO_WORD] == reference[t][:RATIO_WORD] for t in reference)
    out = [
        "### Closed loop: filter state against the original float filter (10 Hz samples)",
        "",
        "Largest difference over the phase. Attitude in degrees (largest Euler angle), "
        "velocity m/s, position m, gyro bias rad/s, variances relative, test ratios "
        "(sqrt of ArduPilot's, 1 = gate) absolute. The float baseline is `ekf-magorig`; "
        f"its trace is {'identical' if same else 'NOT identical'} to `ekf-orig` "
        "(ArduPilot's file unchanged).",
        "",
        "| Phase | variant | attitude | velocity | position | gyro bias | variances | "
        "test ratios |",
        "|---|---|---:|---:|---:|---:|---:|---:|",
    ]
    for mode in MODES_VS_FLOAT:
        other = traces(logs / f"ekf-{mode}.log")
        for phase, start, end in PHASES[:3]:
            times = [t for t in reference if start * 1000 <= t < end * 1000 and t in other]
            worst: dict[str, float] = defaultdict(float)
            for t in times:
                for key, value in deviation(other[t], reference[t]).items():
                    worst[key] = max(worst[key], value)
                worst["ratio"] = max(worst["ratio"], ratio_difference(other[t], reference[t]))
            out.append(
                f"| {phase} | {mode} | {worst['att']:.2e} | {worst['vel']:.2e} | "
                f"{worst['pos']:.2e} | {worst['gyro']:.2e} | {worst['pvar']:.2e} | "
                f"{worst['ratio']:.2e} |"
            )
    out += [
        "",
        "### Closed loop: error against the true trajectory (RMS / max over the phase)",
        "",
        "| Phase | variant | attitude (deg) | velocity (m/s) | position (m) |",
        "|---|---|---:|---:|---:|",
    ]
    for mode in ["magorig", "magrestruct", "magfixed", "magfixedb", "bothfixed", "bothfixedb"]:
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


def innovation_table(logs: Path) -> list[str]:
    modes = ["magorig", "magrestruct", "magfixed", "magfixedb", "bothfixed", "bothfixedb"]
    out = [
        "### Innovation consistency: fusion events and rejections",
        "",
        "An event is a new test ratio of that measurement kind (each fusion attempt); a "
        "rejection is a ratio at or above the gate. `REJECT` lines: the rejections with "
        "their time, compared with the float filter's.",
        "",
        "| Phase | variant | velocity: events / rejected / max ratio | position | height | "
        "magnetometer |",
        "|---|---|---|---|---|---|",
    ]
    reference = {
        line
        for line in (logs / "ekf-magorig.log").read_text().splitlines()
        if line.startswith("REJECT ")
    }
    notes = []
    for mode in modes:
        log = logs / f"ekf-{mode}.log"
        innov = {(f["phase"], f["kind"]): f for f in prefixed(log, "INNOV ")}
        for phase, _, _ in PHASES[:3]:
            cells = []
            for kind in ["vel", "pos", "hgt", "mag"]:
                f = innov[(phase, kind)]
                cells.append(f"{f['events']} / {f['rejected']} / {as_float(f['ratio_max']):.3f}")
            out.append(f"| {phase} | {mode} | " + " | ".join(cells) + " |")
        rejects = {line for line in log.read_text().splitlines() if line.startswith("REJECT ")}
        notes.append(
            f"- `{mode}`: {len(rejects)} rejections, {len(rejects - reference)} not in the "
            f"float run, {len(reference - rejects)} of the float run's missing."
        )
    return out + [""] + notes


def extrapolation(logs: Path) -> list[str]:
    def fused_mean(mode: str) -> int:
        return int(fxm_lines(logs / f"ekf-{mode}.log")["manoeuvre"]["fused_mean"])

    def kernel_mean(mode: str) -> int:
        return int(fxm_lines(logs / f"ekf-{mode}.log")["manoeuvre"]["kernel_mean"])

    orig = fused_mean("magorig")
    cpi = BOARD_MAG_CALL_MS * 1e-3 * CLOCK_HZ / orig
    cov_orig = int(fxp_lines(logs / "ekf-orig.log")["manoeuvre"]["function_mean"])
    cov_fixed = int(fxp_lines(logs / "ekf-fixed.log")["manoeuvre"]["function_mean"])
    cov_cpi = BOARD_COV_US * 1e-6 * CLOCK_HZ / cov_orig
    out = [
        "### Extrapolation to the vehicle (estimate)",
        "",
        f"On the board one 3-axis fusion takes {BOARD_MAG_CALL_MS:.2f} ms (`FuseMagnetometer` "
        f"4.97 ms plus its three `ForceSymmetry` calls 0.22 ms, longest `read_AHRS`, "
        f"Stabilize), {BOARD_MAG_RATE} times a second; the bench counts {orig:,} instructions "
        f"for the same call in the manoeuvres, so the float call runs at about {cpi:.2f} "
        "cycles per instruction (two builds: an estimate). The replaced kernels run at the "
        "assumed fixed-point cycles per instruction, the rest of the call at the float "
        f"call's. `CovariancePrediction`: {BOARD_COV_US:.0f} us per call on the board at "
        f"{cov_cpi:.2f} cycles per instruction, {COV_RATE:.0f} calls a second.",
        "",
        "| Variant | cycles per instruction (kernels) | `FuseMagnetometer` per fusion | "
        "mag fusion CPU saved | with fixed covariance prediction: CPU saved | "
        "longest `read_AHRS` |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for mode in ["magrestruct", "magfixed", "magfixedb"]:
        total = fused_mean(mode)
        kernels = kernel_mean(mode)
        rest = total - kernels
        for kcpi in [cpi, *CPI_FIXED] if mode != "magrestruct" else [cpi]:
            ms = (kernels * kcpi + rest * cpi) / CLOCK_HZ * 1e3
            mag_saved = (BOARD_MAG_CALL_MS - ms) * BOARD_MAG_RATE / 10.0
            cov_ms = cov_fixed * (kcpi if mode != "magrestruct" else cov_cpi) / CLOCK_HZ * 1e3
            cov_saved = (BOARD_COV_US / 1e3 - cov_ms) * COV_RATE / 10.0
            longest = (
                LONGEST_READ_AHRS_MS
                - (BOARD_MAG_CALL_MS - ms)
                - (COV_IN_LONGEST_MS - cov_ms if mode != "magrestruct" else 0.0)
            )
            both = f"{mag_saved + cov_saved:.1f} points" if mode != "magrestruct" else "-"
            out.append(
                f"| {LABELS[mode.removeprefix('mag')]} | {kcpi:.2f} | {ms:.2f} ms | "
                f"{mag_saved:.1f} points | {both} | {longest:.1f} ms |"
            )
    out += [
        "",
        f"For comparison, `EK3_MAG_CAL 2` (heading fusion, no magnetic field states) saved "
        f"{MAG_CAL2_SAVED} points on the board and brought the longest `read_AHRS` to "
        f"{MAG_CAL2_LONGEST_MS[0]}-{MAG_CAL2_LONGEST_MS[1]} ms (measured). The longest-call "
        "column assumes the longest call keeps its other contents (GSF, output predictor, "
        f"the rest: {LONGEST_READ_AHRS_MS - BOARD_MAG_CALL_MS - COV_IN_LONGEST_MS:.1f} ms); "
        "once the 3-axis step shrinks, a GPS-fusion step (3.3 to 4.3 ms on the board) may "
        "become the longest.",
    ]
    return out


def main() -> None:
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    logs = Path(sys.argv[1])
    check = prefixed(logs / "magalone-count.log", "MCHECK ")[0]
    counters = prefixed(logs / "magalone-census.log", "FXM counters")[0]
    lines = [
        "# Fixed-point magnetometer fusion: results",
        "",
        "Generated by `tools/summarise_mag.py` from `build/logs`. Stand-alone check: "
        f"{check['records']} recorded axis calls ({check['innov_records']} fusions); the "
        "extracted original reproduces the EKF's own P, K and health decision bit for bit in "
        f"all but {check['orig_mismatch']}, the innovation variances in all but "
        f"{check['innov_mismatch']}. Range checks of the fixed-point kernels on the records "
        "(checked build): " + ", ".join(f"{k} {v}" for k, v in counters.items()) + ".",
        "",
    ]
    lines += standalone_tables(logs) + [""]
    lines += profile_table(logs) + [""]
    lines += in_ekf_table(logs) + [""]
    lines += extrapolation(logs) + [""]
    lines += error_table(
        logs / "magalone-count.log", "Accuracy per axis call, stand-alone on the recorded inputs"
    ) + [""]
    lines += error_table(
        logs / "ekf-magcompare.log",
        "Accuracy per axis call, every call of "
        "the run (open loop on the float filter's trajectory)",
    ) + [""]
    lines += closed_loop_tables(logs) + [""]
    lines += innovation_table(logs)
    print("\n".join(lines))


if __name__ == "__main__":
    main()
