#!/usr/bin/env python3
"""Board runs of copter cases side by side, as a Markdown table.

    compare_runs.py <case or board.log>...       e.g. compare_runs.py copter copter-tuned

A case is a directory of dabao/out/ap-hal with a board.log; a path to a log
file is taken as it is and named by its file name. For each run and each of
the phases disarmed, flight_stabilize and flight_loiter: idle, main loop
rate, loop period, and Copter::read_AHRS and all tasks as AP_Scheduler times
them. "wall" is time on the clock inside the task; "CPU (est.)" is that
scaled so that all tasks add up to the main thread's run time, as in
copter_report.py. A second table has the error of the vehicle's reported
attitude and position against the true flight: largest and RMS over every
telemetry message of the flight phases where the log has `COPTER accuracy`
lines, otherwise the largest of the report's five-second samples from 65 s
on. A third table has the rate controller's side: which thread sends the
motor frames, how often, and how long after the gyro sample.
"""

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import copter_report  # noqa: E402

OUT = HERE.parents[1] / "dabao" / "out" / "ap-hal"
PHASES = {
    "disarmed": "ground",
    "flight_stabilize": "Stabilize",
    "flight_loiter": "Loiter",
    "flight_auto": "Auto",
}
TASK = "Copter::read_AHRS"
# The phases in the air, for the error of the estimate.
FLIGHT_PHASES = ("climb_stabilize", "flight_stabilize", "flight_loiter", "flight_auto")


def measurements(log: Path) -> dict[str, dict[str, float]]:
    """Per phase: the figures of one run."""
    lines = copter_report.log_lines(log)
    phases = {p["name"]: p for p in copter_report.records(lines, "COPTER phase")}
    periods = copter_report.by_phase(lines, "loop_period_us")
    late = copter_report.by_phase(lines, "loop_late")
    threads = copter_report.by_phase(lines, "thread")
    tasks = copter_report.by_phase(lines, "task")
    result = {}
    for name in PHASES:
        if name not in phases or name not in periods:
            continue
        elapsed_us = int(phases[name]["elapsed_us"])
        period = periods[name][0]
        cpu = {t["name"]: int(t["cpu_millipercent"]) / 1000 for t in threads[name]}
        all_tasks_us = sum(int(t["total_us"]) for t in tasks[name])
        # A fast task's name ends in "*".
        task = next(t for t in tasks[name] if t["name"].rstrip("*") == TASK)
        wall = 100 * int(task["total_us"]) / elapsed_us
        loops = int(period["n"])
        result[name] = {
            "idle": cpu["IDLE"],
            "main": cpu["main"],
            "rate": loops / (elapsed_us / 1e6),
            "p99": int(period["p99"]) / 1000,
            "max": int(period["max"]) / 1000,
            "over_3ms": 100 * int(late[name][0]["over_3000us"]) / loops,
            "wall": wall,
            "cpu": wall * cpu["main"] / (100 * all_tasks_us / elapsed_us),
            "mean_us": int(task["total_us"]) / max(int(task["runs"]), 1),
            "max_us": int(task["max_us"]),
            "tasks_wall": 100 * all_tasks_us / elapsed_us,
            "p50": int(period["p50"]) / 1000,
            "timer": cpu.get("timer", 0.0),
            "rate_thread": cpu.get("rate"),
            "motor": motor_output(lines, name, elapsed_us),
        }
    return result


def combined(errors: list[tuple[int, float, float]]) -> tuple[float, float]:
    """Largest and RMS error of several (count, largest, rms) together."""
    count = sum(n for n, _, _ in errors)
    largest = max((largest for _, largest, _ in errors), default=0.0)
    mean_square = sum(n * rms * rms for n, _, rms in errors) / count if count else 0.0
    return largest, mean_square**0.5


def message_errors(lines: list[str]) -> dict[str, str] | None:
    """Largest / RMS error over every telemetry message of the flight phases."""
    phases = copter_report.accuracy_by_phase(lines)
    flight = [phases[name] for name in FLIGHT_PHASES if name in phases]
    if not flight:
        return None
    tilt = [(p["n"][0], *p["attitude"][axis]) for p in flight for axis in (0, 1)]
    yaw = [(p["n"][0], *p["attitude"][2]) for p in flight]
    position = [(p["n"][1], *p["position"][axis]) for p in flight for axis in (0, 1, 2)]
    return {
        "samples": f"{sum(p['n'][0] for p in flight)} messages",
        "tilt": "{:.2f} / {:.3f}".format(*combined(tilt)),
        "yaw": "{:.2f} / {:.3f}".format(*combined(yaw)),
        "position": "{:.2f} / {:.3f}".format(*combined(position)),
    }


def tracking_errors(log: Path, from_ms: int = 65000) -> dict[str, str] | None:
    """Error of the vehicle's reported state against the truth in flight.

    From the `COPTER accuracy` lines when the log has them, otherwise the largest error of
    the STATE samples from from_ms on.
    """
    lines = copter_report.log_lines(log)
    rows: dict[str, dict[str, str]] = {}
    for line in lines:
        if line.startswith("STATE "):
            record = copter_report.fields(line)
            rows.setdefault(record["t_ms"], {}).update(record)
    worst = {"tilt": 0.0, "yaw": 0.0, "position": 0.0}
    samples = 0
    flags = set()
    for time_ms, row in rows.items():
        if int(time_ms) < from_ms or "attitude_cdeg" not in row or "position_cm" not in row:
            continue
        pairs = zip(row["attitude_cdeg"].split(","), row["true_cdeg"].split(","), strict=True)
        errors = [abs((int(e) - int(t) + 18000) % 36000 - 18000) / 100 for e, t in pairs]
        worst["tilt"] = max(worst["tilt"], errors[0], errors[1])
        worst["yaw"] = max(worst["yaw"], errors[2])
        pairs = zip(row["position_cm"].split(","), row["true_cm"].split(","), strict=True)
        worst["position"] = max(worst["position"], *(abs(int(e) - int(t)) / 100 for e, t in pairs))
        flags.add(row["ekf_flags"])
        samples += 1
    if not flags:
        return None
    errors = message_errors(lines) or {
        "samples": f"{samples} five-second samples",
        **{key: f"{value:.2f}" for key, value in worst.items()},
    }
    return {**errors, "flags": ", ".join(sorted(flags))}


def motor_output(lines: list[str], phase: str, elapsed_us: int) -> dict[str, str] | None:
    """The probe's figures for the thread that sent the phase's motor frames."""
    probes = [p for p in copter_report.records(lines, "COPTER rate_probe") if p["phase"] == phase]
    if not probes:
        return None
    probe = probes[0]
    thread = "rate" if int(probe["pushes_rate"]) else "main"
    period = next(
        r
        for r in copter_report.by_phase(lines, "dshot_period_ticks")[phase]
        if r["thread"] == thread
    )
    latency = next(
        r
        for r in copter_report.by_phase(lines, "dshot_latency_ticks")[phase]
        if r["thread"] == thread
    )
    samples = max(int(probe["gyro_samples"]), 1)
    per_us = int(probe["ticks_per_us"])
    return {
        "thread": thread,
        "frames": f"{int(probe[f'pushes_{thread}']) / (elapsed_us / 1e6):.1f}",
        "at_1khz": f"{int(probe['decimation_1']) / samples:.0%}" if thread == "rate" else "",
        "period": copter_report.distribution(period, ("min", "p50", "p99", "max"), per_us),
        "latency": copter_report.distribution(latency, ("mean", "p99", "max"), per_us),
        "slow": probe["slow_frames"],
        "dropped": probe["dropped"],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+")
    args = parser.parse_args()
    runs = []
    logs = []
    for run in args.runs:
        path = Path(run)
        log = path if path.is_file() else OUT / run / "board.log"
        if not log.exists():
            sys.exit(f"error: {log} not found")
        name = path.stem if path.is_file() else run
        runs.append((name, measurements(log)))
        logs.append((name, log))
    print(
        "| Phase | Run | Idle | Loop rate (Hz) | Period p99 / max (ms) | Periods over 3 ms | "
        "`read_AHRS` wall | CPU (est.) | mean / max (us) | Main thread |"
    )
    print("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|")
    for phase, label in PHASES.items():
        for name, result in runs:
            if phase not in result:
                continue
            m = result[phase]
            print(
                f"| {label} | `{name}` | {m['idle']:.1f}% | {m['rate']:.1f} | "
                f"{m['p99']:.2f} / {m['max']:.2f} | {m['over_3ms']:.1f}% | {m['wall']:.2f}% | "
                f"{m['cpu']:.2f}% | {m['mean_us']:.0f} / {m['max_us']} | {m['main']:.1f}% |"
            )
    print()
    print(
        "| Run | Error in flight, largest / RMS, over | roll or pitch (deg) | yaw (deg) "
        "| position, one axis (m) | EKF flags from 65 s |"
    )
    print("|---|---|---:|---:|---:|---|")
    for name, log in logs:
        errors = tracking_errors(log)
        if errors:
            print(
                f"| `{name}` | {errors['samples']} | {errors['tilt']} | {errors['yaw']} | "
                f"{errors['position']} | {errors['flags']} |"
            )
    if not any(m["motor"] for _, result in runs for m in result.values()):
        return
    print()
    print(
        "| Phase | Run | Motor frames by | per second | Time at 1 kHz | Frame period min / p50 / "
        "p99 / max (us) | Gyro sample to motor frame mean / p99 / max (us) "
        "| Frames over 500 us | Samples dropped | Rate thread | Timer thread "
        "| Loop period p50 (ms) |"
    )
    print("|---|---|---|---:|---:|---|---|---:|---:|---:|---:|---:|")
    for phase, label in PHASES.items():
        for name, result in runs:
            m = result.get(phase)
            if m is None or m["motor"] is None:
                continue
            motor = m["motor"]
            rate_thread = "" if m["rate_thread"] is None else f"{m['rate_thread']:.1f}%"
            print(
                f"| {label} | `{name}` | {motor['thread']} | {motor['frames']} "
                f"| {motor['at_1khz']} | {motor['period']} | {motor['latency']} "
                f"| {motor['slow']} | {motor['dropped']} | {rate_thread} | {m['timer']:.1f}% | {m['p50']:.2f} |"
            )


if __name__ == "__main__":
    main()
