#!/usr/bin/env python3
"""Report of a live run (build.sh copter-ramwide-gcs): what the vehicle did and what it cost.

    live_report.py <directory of dabao/out/ap-hal> [--log board.log]

Reads the `LIVE` records that copter/live/LiveBench.cpp prints when the run
ends and writes Markdown to standard output. Lines that start with PROBLEM
mark a run that cannot be used.
"""

import argparse
import re
import sys
from collections import defaultdict
from pathlib import Path

RECORD = re.compile(r"LIVE (\w+) (.*)")
FIELD = re.compile(r"(\w+)=(\S+)")
MODES = {
    0: "Stabilize",
    1: "Acro",
    2: "AltHold",
    3: "Auto",
    4: "Guided",
    5: "Loiter",
    6: "RTL",
    7: "Circle",
    9: "Land",
    16: "PosHold",
    17: "Brake",
    21: "SmartRTL",
}
NOMINAL_LOOP_HZ = 400


def parse(text: str) -> tuple[dict[str, list[dict[str, str]]], bool]:
    """Returns the records by kind, in order, and whether the run ended."""
    records: dict[str, list[dict[str, str]]] = defaultdict(list)
    for line in text.splitlines():
        match = RECORD.search(line)
        if match:
            records[match.group(1)].append(dict(FIELD.findall(match.group(2))))
    return records, re.search(r"^(\S+\t)?HALTEST end$", text, re.MULTILINE) is not None


def state_name(armed: str, mode: str) -> str:
    name = MODES.get(int(mode), f"mode {mode}")
    return f"armed, {name}" if armed == "1" else f"disarmed ({name})"


def triple(value: str) -> list[int]:
    return [int(part) for part in value.split(",")]


def angle_error_cdeg(a: int, b: int) -> int:
    return abs((a - b + 18000) % 36000 - 18000)


def segment_rows(
    segments: list[dict[str, str]], states: dict[str, dict[str, str]]
) -> list[str]:
    rows = [
        "| From (s) | To (s) | State | Idle | Main loop (Hz) | Loops over 3 ms | Longest loop (ms) "
        "| World model | True height (m) | Estimated height (m) |",
        "|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for segment in segments:
        end_ms = int(segment["t_ms"])
        duration_ms = int(segment["dur_ms"])
        loops = int(segment["loops"])
        state = states.get(segment["t_ms"])
        true_height = estimated = ""
        if state:
            true_height = f"{-triple(state['true_ned_cm'])[2] / 100:.2f}"
            if state["est_valid"] == "1":
                estimated = f"{-triple(state['est_ned_cm'])[2] / 100:.2f}"
        late = f"{100 * int(segment['over_3ms']) / loops:.1f}%" if loops else ""
        rows.append(
            f"| {(end_ms - duration_ms) / 1000:.1f} | {end_ms / 1000:.1f} "
            f"| {state_name(segment['armed'], segment['mode'])} "
            f"| {int(segment['idle_permille']) / 10:.1f}% "
            f"| {1000 * loops / duration_ms:.1f} | {late} "
            f"| {int(segment['loop_max_us']) / 1000:.2f} "
            f"| {int(segment['model_permille']) / 10:.1f}% | {true_height} | {estimated} |"
        )
    return rows


def summary_rows(segments: list[dict[str, str]]) -> list[str]:
    totals: dict[str, dict[str, float]] = {}
    for segment in segments:
        total = totals.setdefault(
            state_name(segment["armed"], segment["mode"]),
            {
                "ms": 0,
                "loops": 0,
                "late": 0,
                "idle": 0,
                "model": 0,
                "step": 0,
                "longest": 0,
            },
        )
        duration_ms = int(segment["dur_ms"])
        total["ms"] += duration_ms
        total["loops"] += int(segment["loops"])
        total["late"] += int(segment["over_3ms"])
        total["idle"] += int(segment["idle_permille"]) * duration_ms
        total["model"] += int(segment["model_permille"]) * duration_ms
        total["step"] += int(segment["model_step_ns"]) * duration_ms
        total["longest"] = max(total["longest"], int(segment["loop_max_us"]))
    rows = [
        "| State | Time (s) | Idle | Main loop (Hz) | Loops over 3 ms | Longest loop (ms) "
        "| World model | One model step (us) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name, total in totals.items():
        ms = total["ms"]
        if ms == 0:
            continue
        late = f"{100 * total['late'] / total['loops']:.1f}%" if total["loops"] else ""
        rows.append(
            f"| {name} | {ms / 1000:.1f} | {total['idle'] / ms / 10:.1f}% "
            f"| {1000 * total['loops'] / ms:.1f} | {late} | {total['longest'] / 1000:.2f} "
            f"| {total['model'] / ms / 10:.2f}% | {total['step'] / ms / 1000:.1f} |"
        )
    return rows


def estimate_errors(states: list[dict[str, str]]) -> str:
    position = [0, 0, 0]
    attitude = [0, 0, 0]
    used = 0
    for state in states:
        if state["est_valid"] != "1":
            continue
        used += 1
        true_ned, est_ned = triple(state["true_ned_cm"]), triple(state["est_ned_cm"])
        true_rpy, est_rpy = (
            triple(state["true_rpy_cdeg"]),
            triple(state["est_rpy_cdeg"]),
        )
        for axis in range(3):
            position[axis] = max(position[axis], abs(true_ned[axis] - est_ned[axis]))
            attitude[axis] = max(
                attitude[axis], angle_error_cdeg(true_rpy[axis], est_rpy[axis])
            )
    if used == 0:
        return "The vehicle had no position estimate at the end of any segment."
    return (
        f"Largest difference between the vehicle's estimate and the model's true state at the "
        f"end of {used} segments: north {position[0] / 100:.2f} m, east {position[1] / 100:.2f} m, "
        f"down {position[2] / 100:.2f} m; roll {attitude[0] / 100:.2f}, pitch "
        f"{attitude[1] / 100:.2f}, yaw {attitude[2] / 100:.2f} degrees. (Samples at segment ends "
        f"only; the estimate's origin is where EKF3 set it, at the start.)"
    )


def report(name: str, log_name: str, text: str) -> list[str]:
    records, ended = parse(text)
    segments = records["segment"]
    lines = [f"# Live run of `{name}` ({log_name})", ""]
    if not ended:
        lines.append("PROBLEM the run did not end (no `HALTEST end`).")
    if records["error"]:
        lines.append(f"PROBLEM the firmware reported: {records['error'][0]}")
    if not segments:
        lines.append("PROBLEM no measurements (no `LIVE segment` record).")
        return lines
    for run in records["run"]:
        lines.append(
            f"The run ended after {int(run['t_ms']) / 1000:.1f} s of the vehicle's clock "
            f"(`end={run['end']}`), {run['loops']} main loops."
        )
    lines += ["", "## What the vehicle did", "", "| Time (s) | State |", "|---:|---|"]
    for event in records["event"]:
        lines.append(
            f"| {int(event['t_ms']) / 1000:.1f} | {state_name(event['armed'], event['mode'])} |"
        )
    lines += [
        "",
        "## Processor load by state",
        "",
        f"Idle is the idle thread's share of the processor; the main loop's nominal rate is "
        f'{NOMINAL_LOOP_HZ} Hz. "World model" is the processor share of the simulated '
        "quadcopter (one step per IMU sample, in the timer thread): load that a board with "
        "real sensors does not have, and that is inside the idle figure here.",
        "",
        *summary_rows(segments),
        "",
        "## Every segment",
        "",
        *segment_rows(segments, {state["t_ms"]: state for state in records["state"]}),
        "",
        estimate_errors(records["state"]),
        "",
        "## UART2 (MAVLink)",
        "",
    ]
    for uart in records["uart"]:
        lines.append(
            f"{uart['baud']} baud asked, {uart['actual_baud']} set. Received {uart['rx_bytes']} "
            f"bytes ({uart['interrupt_bytes']} by interrupt in {uart['interrupts']} interrupts, "
            f"{uart['poll_bytes']} by the 1 kHz poll), sent {uart['tx_bytes']}. Bytes dropped: "
            f"{uart['line_errors']} with a line error, {uart['ring_overruns']} to a full ring."
        )
    lines += [
        "",
        "What is real and what is simulated in this run: `ap_hal_baochip/copter/DEMO.md`.",
    ]
    return lines


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("directory", type=Path)
    parser.add_argument("--log", default="board.log")
    arguments = parser.parse_args()
    log = arguments.directory / arguments.log
    if not log.is_file():
        sys.exit(f"error: {log} is missing")
    text = log.read_text(errors="replace")
    print("\n".join(report(arguments.directory.name, arguments.log, text)))


if __name__ == "__main__":
    main()
