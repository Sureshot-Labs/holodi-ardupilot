"""Compare the traces of the differential run (run.sh in this directory).

    python3 compare.py <logs-dir>

Reads <bench>-newlib.log, <bench>-fast.log and <bench>-count.log for the
benches ekf3 and control and prints, as markdown: the largest difference
between the run with newlib's libm and the run with the integer replacements,
per flight phase, and the calls whose result differed (LIBM lines of the
counting run).
"""

import math
import re
import struct
import sys
from pathlib import Path

FIELD = re.compile(r"(\w+)=(\S+)")
# Flight phases of harness/benches/ardupilot/common/scenario.h, in seconds.
PHASES = (
    ("start-up, 0-45 s", 0.0, 45.0),
    ("ground, 45-62 s", 45.0, 62.0),
    ("climb, 62-70 s", 62.0, 70.0),
    ("manoeuvres, 70-110 s", 70.0, 110.1),
    ("whole flight", 0.0, 110.1),
)
LOOP_HZ = 400
DEG = 180.0 / math.pi


def floats(words: list[str]) -> list[float]:
    return [struct.unpack("<f", struct.pack("<I", int(word, 16)))[0] for word in words]


def wrap(angle: float) -> float:
    return math.remainder(angle, 2.0 * math.pi)


def largest(pairs: list[tuple[float, float]], angle: bool = False) -> float:
    if angle:
        return max(abs(wrap(a - b)) for a, b in pairs)
    return max(abs(a - b) for a, b in pairs)


def relative(pairs: list[tuple[float, float]]) -> float:
    return max((abs(a - b) / max(abs(a), abs(b)) for a, b in pairs if a != b), default=0.0)


def number(value: float) -> str:
    return "0" if value == 0 else f"{value:.2e}"


def fields(line: str) -> dict[str, str]:
    return dict(FIELD.findall(line))


def table(header: list[str], rows: list[list[str]]) -> list[str]:
    lines = ["| " + " | ".join(header) + " |", "|---|" + "---:|" * (len(header) - 1)]
    return lines + ["| " + " | ".join(row) + " |" for row in rows]


def ekf_trace(path: Path) -> dict[int, tuple[dict[str, str], list[float]]]:
    trace = {}
    for line in path.read_text().splitlines():
        if line.startswith("TRACE "):
            head, _, tail = line.partition(" hash=")
            values = fields(head) | {"hash": tail.split()[0]}
            trace[int(values["t_ms"])] = (values, floats(tail.split()[1:]))
    return trace


def ekf3(logs: Path) -> list[str]:
    old = ekf_trace(logs / "ekf3-newlib.log")
    new = ekf_trace(logs / "ekf3-fast.log")
    if old.keys() != new.keys() or not old:
        sys.exit("error: the two EKF3 traces do not cover the same times")
    times = sorted(old)
    same_hash = [t for t in times if old[t][0]["hash"] == new[t][0]["hash"]]
    first_change = next((t for t in times if old[t][0]["hash"] != new[t][0]["hash"]), None)
    flags_differ = sum(
        any(old[t][0][key] != new[t][0][key] for key in ("status", "faults", "healthy"))
        for t in times
    )
    out = [
        "### EKF3",
        "",
        f"{len(times)} trace samples (10 Hz). The hash over all filter outputs of every frame "
        f"is the same in {len(same_hash)} of them"
        + (f"; it first differs at t = {first_change / 1000:.1f} s" if first_change else "")
        + f". Filter status, fault bits or the healthy flag differ in {flags_differ} samples.",
        "",
        "Largest difference between the two runs, per phase:",
        "",
    ]
    rows = []
    errors = []
    for name, start, end in PHASES:
        span = [t for t in times if start <= t / 1000 < end]

        def both(first: int, count: int, span: list[int] = span) -> list[tuple[float, float]]:
            return [(old[t][1][i], new[t][1][i]) for t in span for i in range(first, first + count)]

        rows.append(
            [
                name,
                number(largest(both(22, 3), angle=True) * DEG),
                number(largest(both(4, 3))),
                number(largest(both(7, 3))),
                number(largest(both(10, 3)) * DEG),
                number(largest(both(13, 3))),
                number(largest(both(16, 6))),
                number(relative(both(25, 24))),
                number(largest(both(58, 6))),
            ]
        )

        def error(run: dict, first: int, truth: int, angle: bool, span: list[int] = span) -> float:
            return largest(
                [(run[t][1][first + i], run[t][1][truth + i]) for t in span for i in range(3)],
                angle,
            )

        errors.append(
            [
                name,
                f"{error(old, 22, 55, True) * DEG:.4f} / {error(new, 22, 55, True) * DEG:.4f}",
                f"{error(old, 4, 52, False):.4f} / {error(new, 4, 52, False):.4f}",
                f"{error(old, 7, 49, False):.4f} / {error(new, 7, 49, False):.4f}",
            ]
        )
    out += table(
        [
            "phase",
            "attitude, deg",
            "velocity, m/s",
            "position, m",
            "gyro bias, deg/s",
            "accel bias, m/s^2",
            "field states, mGauss",
            "covariance diagonal, relative",
            "innovation test ratios",
        ],
        rows,
    )
    out += [
        "",
        "For scale, the filter's largest error against the true trajectory (newlib / fast):",
        "",
    ]
    out += table(["phase", "attitude, deg", "velocity, m/s", "position, m"], errors)

    def lines(path: Path, prefix: str) -> list[str]:
        return [line for line in path.read_text().splitlines() if line.startswith(prefix)]

    rejects = [lines(logs / f"ekf3-{v}.log", "REJECT ") for v in ("newlib", "fast")]
    same_times = [fields(a)["t_ms"] + fields(a)["kind"] for a in rejects[0]] == [
        fields(b)["t_ms"] + fields(b)["kind"] for b in rejects[1]
    ]
    out += [
        "",
        f"Rejected measurements (test ratio >= 1): {len(rejects[0])} with newlib, "
        f"{len(rejects[1])} with the replacements, "
        + ("at the same times and of the same kinds." if same_times else "NOT the same ones."),
        "",
        "Fusion events and rejections per phase (newlib / fast):",
        "",
    ]
    innov = [
        {(f["phase"], f["kind"]): f for f in map(fields, lines(logs / f"ekf3-{v}.log", "INNOV "))}
        for v in ("newlib", "fast")
    ]
    rows = []
    for key, a in innov[0].items():
        b = innov[1][key]
        ratio = [floats([f["ratio_max"]])[0] for f in (a, b)]
        rows.append(
            [
                f"{key[0]} {key[1]}",
                f"{a['events']} / {b['events']}",
                f"{a['rejected']} / {b['rejected']}",
                f"{ratio[0]:.6f} / {ratio[1]:.6f}",
            ]
        )
    out += table(["phase and kind", "events", "rejected", "largest test ratio"], rows)
    return out


def control_trace(path: Path) -> dict[int, tuple[list[int], list[float], str]]:
    trace = {}
    for line in path.read_text().splitlines():
        if line.startswith("TRACE "):
            parts = line.split()
            pwm = [int(v) for v in parts[2].removeprefix("pwm=").split(",")]
            frame = int(parts[1].removeprefix("frame="))
            trace[frame] = (pwm, floats(parts[4:]), parts[3].removeprefix("limit="))
    return trace


def control(logs: Path) -> list[str]:
    old = control_trace(logs / "control-newlib.log")
    new = control_trace(logs / "control-fast.log")
    if old.keys() != new.keys() or not old:
        sys.exit("error: the two control traces do not cover the same frames")
    frames = sorted(old)

    def limited(frame: int) -> bool:
        """A roll, pitch or yaw limit flag is set in either run."""
        return (int(old[frame][2], 16) | int(new[frame][2], 16)) & 7 != 0

    flight = [f for f in frames if f / LOOP_HZ >= 70.0]
    spans = (
        ("spool-up, 68-70 s", [f for f in frames if f / LOOP_HZ < 70.0]),
        ("manoeuvres, 70-110 s", flight),
        ("of these: no roll/pitch/yaw limit flag", [f for f in flight if not limited(f)]),
        ("of these: a limit flag set", [f for f in flight if limited(f)]),
    )
    rows = []
    for name, span in spans:

        def both(first: int, count: int, span: list[int] = span) -> list[tuple[float, float]]:
            return [(old[f][1][i], new[f][1][i]) for f in span for i in range(first, first + count)]

        thrust = sorted(max(abs(old[f][1][i] - new[f][1][i]) for i in range(4, 8)) for f in span)
        rows.append(
            [
                name,
                str(len(span)),
                str(sum(old[f][1] != new[f][1] for f in span)),
                str(sum(old[f][2] != new[f][2] for f in span)),
                str(sum(old[f][0] != new[f][0] for f in span)),
                str(
                    max(abs(a - b) for f in span for a, b in zip(old[f][0], new[f][0], strict=True))
                ),
                f"{number(thrust[-1])} ({number(thrust[len(thrust) // 2])})",
                number(largest(both(0, 4))),
                number(largest(both(17, 3))),
                number(largest(both(8, 3)) * DEG),
                number(largest(both(11, 3), angle=True) * DEG),
            ]
        )
    out = ["### Attitude control and motor mixer", ""]
    out += table(
        [
            "frames",
            "count",
            "any output bit different",
            "limit flags different",
            "a PWM different",
            "largest PWM difference, us",
            "motor thrust 0..1, largest (median)",
            "mixer inputs roll/pitch/yaw/throttle",
            "rate integrators",
            "body rate target, deg/s",
            "attitude target, deg",
        ],
        rows,
    )
    hashes = []
    for variant in ("newlib", "fast"):
        text = (logs / f"control-{variant}.log").read_text()
        hashes.append(re.search(r"OUT motor_pwm_us .*hash=(0x[0-9a-f]+)", text)[1])
    out += [
        "",
        f"Hash over every motor command of the measured flight: {hashes[0]} with newlib, "
        f"{hashes[1]} with the replacements"
        + (" (identical)." if hashes[0] == hashes[1] else " (different)."),
    ]
    return out


def calls(logs: Path) -> list[str]:
    out = [
        "### Calls whose result differs from newlib's on the same argument",
        "",
        "From the runs with the counting wrappers (whole run of each bench, the scenario's own "
        "double-precision calls not included):",
        "",
    ]
    rows = []
    for bench in ("ekf3", "control"):
        for line in (logs / f"{bench}-count.log").read_text().splitlines():
            if not line.startswith("LIBM "):
                continue
            f = fields(line)
            n, differ = int(f["calls"]), int(f["differ"])
            share = f"{100.0 * differ / n:.2f}%" if n else "-"
            rows.append(
                [
                    f"{bench} `{f['fn']}`",
                    f"{n:,}",
                    f"{differ:,}",
                    share,
                    f["max_floats_apart"],
                    f["special_mismatches"],
                    f["errno_mismatches"],
                ]
            )
    out += table(
        [
            "bench and function",
            "calls",
            "different bits",
            "share",
            "largest distance, floats",
            "zero/inf/NaN mismatches",
            "errno mismatches",
        ],
        rows,
    )
    return out


def main() -> None:
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    logs = Path(sys.argv[1])
    print("\n".join(ekf3(logs) + [""] + control(logs) + [""] + calls(logs)))


if __name__ == "__main__":
    main()
