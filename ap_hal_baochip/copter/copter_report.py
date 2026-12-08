#!/usr/bin/env python3
"""Report of the whole-ArduCopter test from its log.

    copter_report.py <dabao/out/ap-hal/copter> [--log twin.log]

Reads board.log (default) or twin.log, and appends size.md, features.md and
the notes on what is simulated. Times in the log are microseconds of the
vehicle's clock, computed from the timer's nominal rate (350 MHz).
"""

import argparse
import re
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "dabao" / "host"))
import report as bench_report  # noqa: E402  (dabao/host/report.py: board log parsing)

sys.path.insert(0, str(HERE))
import profile_report  # noqa: E402  (the `-prof` builds' PROF lines)

FIELD = re.compile(r"(\w+)=(\S+)")
NOMINAL_TIMER_HZ = 350e6
LOOP_US = 2500
MODES = {0: "Stabilize", 2: "AltHold", 3: "Auto", 5: "Loiter", 6: "RTL", 9: "Land"}
MESSAGES = {
    0: "HEARTBEAT",
    1: "SYS_STATUS",
    2: "SYSTEM_TIME",
    22: "PARAM_VALUE",
    24: "GPS_RAW_INT",
    27: "RAW_IMU",
    29: "SCALED_PRESSURE",
    30: "ATTITUDE",
    32: "LOCAL_POSITION_NED",
    33: "GLOBAL_POSITION_INT",
    36: "SERVO_OUTPUT_RAW",
    42: "MISSION_CURRENT",
    62: "NAV_CONTROLLER_OUTPUT",
    65: "RC_CHANNELS",
    74: "VFR_HUD",
    77: "COMMAND_ACK",
    111: "TIMESYNC",
    125: "POWER_STATUS",
    136: "TERRAIN_REPORT",
    147: "BATTERY_STATUS",
    152: "MEMINFO",
    163: "AHRS",
    178: "AHRS2",
    193: "EKF_STATUS_REPORT",
    241: "VIBRATION",
    242: "HOME_POSITION",
    253: "STATUSTEXT",
}
COMMANDS = {
    176: "DO_SET_MODE",
    241: "PREFLIGHT_CALIBRATION",
    400: "COMPONENT_ARM_DISARM",
}
PHASES = {
    "disarmed_no_gps": "15 to 35 s. Disarmed, at rest, EKF3 aligned and not yet using GPS.",
    "disarmed": "45 to 59 s. Disarmed, at rest, EKF3 using GPS: a vehicle waiting on the ground.",
    "climb_stabilize": "63 to 70 s. Armed, Stabilize, climbing to 10 m; logging runs.",
    "flight_stabilize": "71 to 87 s. Armed, Stabilize, circling.",
    "flight_loiter": "90 to 109.5 s. Armed, Loiter, circling: the position controller runs "
    "(against a position the vehicle does not hold, see the notes at the end).",
    "flight_auto": "90 to 109.5 s. Armed, Auto: a waypoint mission of eight waypoints on the "
    "circle the flight flies, repeated; waypoint navigation and the position controller run "
    "(against a position the vehicle does not hold, see the notes at the end).",
}
RESULTS = {0: "accepted", 1: "temporarily rejected", 2: "denied", 3: "unsupported", 4: "failed"}
# RAM that is the test's: port/baochip_port.c and copter/Bench.cpp.
CONSOLE_BUFFER_BYTES = 32768
BENCH_STACK_BYTES = 16384


def fields(line: str) -> dict[str, str]:
    return dict(FIELD.findall(line))


def log_lines(path: Path) -> list[str]:
    """Lines of the log without the capture's time stamps."""
    lines = []
    for raw in path.read_text(errors="replace").splitlines():
        _, tab, line = raw.partition("\t")
        line = line if tab else raw
        # The vehicle's console prints "Init Gyro" without ending the line.
        head, marker, rest = line.partition("COPTER ")
        if marker and head:
            lines.append(head)
            line = marker + rest
        lines.append(line)
    return lines


def records(lines: list[str], prefix: str) -> list[dict[str, str]]:
    return [fields(line) for line in lines if line.startswith(prefix + " ")]


def by_phase(lines: list[str], kind: str) -> dict[str, list[dict[str, str]]]:
    grouped: dict[str, list[dict[str, str]]] = defaultdict(list)
    for record in records(lines, f"COPTER {kind}"):
        grouped[record.get("phase", record.get("name", ""))].append(record)
    return grouped


def test_only_bss(size_md: Path) -> int:
    """The bss of the test's own objects, from the "test only" row of the size table."""
    if not size_md.exists():
        return 0
    for line in size_md.read_text().splitlines():
        if line.startswith("| test only:"):
            return int(line.rstrip(" |").rsplit("|", 1)[1])
    return 0


def seconds(milliseconds: str) -> str:
    return f"{int(milliseconds) / 1000:.2f}"


def timer_rate(board_log: Path) -> str:
    return bench_report.nominal_rate_note(bench_report.parse_board(board_log), NOMINAL_TIMER_HZ)


def events(lines: list[str]) -> list[str]:
    out = [
        "## What happened",
        "",
        "From the simulated ground station's log: every text message the vehicle sent, every "
        "command and its answer, every change of the armed flag or the flight mode.",
        "",
        "| Time (s) | Event |",
        "|---:|---|",
    ]
    last_time = "0"
    for line in lines:
        record = fields(line)
        if "t_ms" in record:
            last_time = record["t_ms"]
        when = seconds(last_time)
        if line.startswith("COPTER text "):
            text = line.split(" ", 4)[4].strip()
            out.append(f'| {when} | vehicle: "{text}" |')
        elif line.startswith("COPTER gcs_command "):
            name = COMMANDS.get(int(record["id"]), record["id"])
            out.append(
                f"| {when} | ground station sends {name} (param1 {record['param1']}, "
                f"param2 {record['param2']}, param5 {record['param5']}) |"
            )
        elif line.startswith("COPTER gcs_stream_request "):
            out.append(
                f"| {when} | ground station asks for all streams at {record['rate_hz']} Hz |"
            )
        elif line.startswith("COPTER gcs_mission "):
            out.append(f"| {when} | ground station uploads a mission of {record['items']} items |")
        elif line.startswith("COPTER mission_ack "):
            result = "accepted" if record["result"] == "0" else f"result {record['result']}"
            out.append(f"| {when} | vehicle answers the mission upload: {result} |")
        elif line.startswith("COPTER ack "):
            name = COMMANDS.get(int(record["command"]), record["command"])
            result = RESULTS.get(int(record["result"]), record["result"])
            out.append(f"| {when} | vehicle answers {name}: {result} |")
        elif line.startswith("COPTER heartbeat "):
            mode = MODES.get(int(record["custom_mode"]), record["custom_mode"])
            armed = "armed" if record["armed"] == "1" else "disarmed"
            out.append(f"| {when} | vehicle reports: {armed}, mode {mode} |")
        elif line.startswith("COPTER forced_arm "):
            out.append(f"| {when} | **arming checks refused; armed past them** |")
        elif not line.startswith(("COPTER", "STATE", "FCBENCH", "HOSTCAL", "HALTEST", "PORT")):
            text = line.strip()
            if text and text != "fcbench rt":
                out.append(f'| {when} | console: "{text}" |')
    out.append("")
    return out


def tracking(lines: list[str]) -> list[str]:
    """The vehicle's own estimate (from its telemetry) against the true flight."""
    rows: dict[str, dict[str, str]] = defaultdict(dict)
    for line in lines:
        if line.startswith("STATE "):
            record = fields(line)
            rows[record["t_ms"]].update(record)
    out = [
        "## The vehicle's estimate against the simulated flight",
        "",
        "Every five seconds: what the vehicle last reported over MAVLink (ATTITUDE, "
        "GLOBAL_POSITION_INT, SERVO_OUTPUT_RAW, sent four times a second over a slow link) "
        "next to the true state. Attitude and position are compared with the truth at the "
        "message's own time stamp (`time_boot_ms`), not at the time of the table row; the "
        "age column says how far back that was. Position is north, east, up of the start.",
        "",
        "| Time (s) | Armed | Mode | EKF flags | Roll, pitch, yaw error (deg) "
        "| Position error (m) | True position (m) | Age of the attitude / position message (ms) "
        "| Motors (us) | Load |",
        "|---:|---|---|---|---|---|---|---|---|---:|",
    ]
    for time_ms, row in rows.items():
        if "attitude_cdeg" not in row or "position_cm" not in row:
            continue
        attitude = [int(v) for v in row["attitude_cdeg"].split(",")]
        true_attitude = [int(v) for v in row["true_cdeg"].split(",")]
        errors = []
        for estimate, truth in zip(attitude, true_attitude, strict=True):
            error = (estimate - truth + 18000) % 36000 - 18000
            errors.append(f"{error / 100:+.1f}")
        position = [int(v) for v in row["position_cm"].split(",")]
        true_position = [int(v) for v in row["true_cm"].split(",")]
        position_error = ", ".join(
            f"{(estimate - truth) / 100:+.1f}"
            for estimate, truth in zip(position, true_position, strict=True)
        )
        if row.get("valid") != "1":
            position_error = "no position yet"
        out.append(
            f"| {seconds(time_ms)} | {'yes' if row['armed'] == '1' else 'no'} "
            f"| {MODES.get(int(row['mode']), row['mode'])} | {row['ekf_flags']} "
            f"| {', '.join(errors)} | {position_error} "
            f"| {', '.join(f'{v / 100:.1f}' for v in true_position)} "
            f"| {row.get('attitude_age_ms', '')} / {row.get('position_age_ms', '')} "
            f"| {row.get('motors_us', '')} | {int(row['load_permille']) / 10:.0f}% |"
        )
    start = records(lines, "COPTER start")
    lags = {row["gps_lag_ms"] for row in rows.values() if row.get("gps_fix") == "3"}
    if start and "gps_fix_age_ms" in start[0]:
        sent = start[0]["gps_fix_age_ms"]
        out += [
            "",
            f"Sensor timing: the simulated receiver sends fixes that are {sent} ms old when "
            f"they arrive, and the barometer's pressure is that of "
            f"{start[0]['baro_age_ms']} ms before (EKF3's `EK3_HGT_DELAY`). The vehicle's "
            f"AP_GPS reports a lag of {', '.join(sorted(lags)) or 'unknown'} ms for the "
            f"receiver, by which EKF3 dates each fix back.",
        ]
        if lags != {sent}:
            out += [
                "",
                f"PROBLEM: the vehicle assumes a GPS lag of {sorted(lags)} ms, the simulated "
                f"fixes are {sent} ms old.",
            ]
    out += [
        "",
        "EKF flags 0x033f: attitude, horizontal and vertical velocity, relative and absolute "
        "horizontal position, vertical position, and predicted positions are all good; 0x00a7 "
        "is the state before GPS is used (constant-position mode). Load is the vehicle's own "
        "figure (SYS_STATUS.load, from AP_Scheduler).",
        "",
    ]
    return out


def accuracy_by_phase(lines: list[str]) -> dict[str, dict[str, list[float]]]:
    """Per phase, the `COPTER accuracy` line: message counts, and largest and RMS error.

    "attitude" is roll, pitch, yaw in degrees and "position" north, east, up in metres, each
    a list of (max, rms) pairs; "n" is the number of ATTITUDE and GLOBAL_POSITION_INT messages.
    """
    result = {}
    for record in records(lines, "COPTER accuracy"):
        entry: dict[str, list] = {"n": [int(record["attitude_n"]), int(record["position_n"])]}
        for key, unit in (("attitude", "cdeg"), ("position", "cm")):
            largest = [int(v) / 100 for v in record[f"{key}_{unit}_max"].split(",")]
            rms = [float(v) / 100 for v in record[f"{key}_{unit}_rms"].split(",")]
            entry[key] = list(zip(largest, rms, strict=True))
        result[record["phase"]] = entry
    return result


def accuracy(lines: list[str]) -> list[str]:
    """The error of every telemetry message of a phase, where the log has it."""
    phases = accuracy_by_phase(lines)
    if not phases:
        return []
    out = [
        "## The estimate's error per phase, from every telemetry message",
        "",
        "Every ATTITUDE and GLOBAL_POSITION_INT message that the ground station received in "
        "the phase (four of each per second), compared with the true state at the message's "
        "own time stamp as in the table above: largest / RMS error. A phase without a GPS "
        "position has no position messages to compare.",
        "",
        "| Phase | Attitude messages | Roll (deg) | Pitch (deg) | Yaw (deg) | Position messages "
        "| North (m) | East (m) | Up (m) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for name, entry in phases.items():
        attitude = " | ".join(f"{largest:.2f} / {rms:.3f}" for largest, rms in entry["attitude"])
        position = " | ".join(f"{largest:.2f} / {rms:.3f}" for largest, rms in entry["position"])
        out.append(f"| {name} | {entry['n'][0]} | {attitude} | {entry['n'][1]} | {position} |")
    out.append("")
    return out


def phase_table(lines: list[str]) -> list[str]:
    phases = records(lines, "COPTER phase")
    periods = by_phase(lines, "loop_period_us")
    late = by_phase(lines, "loop_late")
    sched = by_phase(lines, "sched")
    io = by_phase(lines, "io")
    threads = by_phase(lines, "thread")
    interrupts = by_phase(lines, "interrupts")
    out = [
        "## Main loop and CPU share per phase",
        "",
        "The phases, in seconds of the flight:",
        "",
    ]
    out += [f"- `{name}`: {text}" for name, text in PHASES.items()]
    out += [
        "",
        "The loop period is measured at the start of every main loop (the IMU front end's "
        "update). The nominal period is 2.5 ms (400 Hz). Percentiles are upper edges of "
        "10 us histogram bins, never above the maximum; the maximum is exact. CPU shares are "
        "FreeRTOS run times of the threads over the phase; they contain the interrupt "
        'handlers that ran while the thread did. "Idle without handlers" is the idle '
        "thread's share less the handler time inside it.",
        "",
        "| Phase | Armed | Mode | Length (s) | Loops | Loop rate (Hz) | Period p50 / p99 / "
        "p99.9 / max (ms) | Periods over 3 ms | over 5 ms | Idle | Idle without handlers "
        "| Main thread | Timer thread | Other threads |",
        "|---|---|---|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for phase in phases:
        name = phase["name"]
        if name not in periods:
            continue
        period = periods[name][0]
        elapsed_s = int(phase["elapsed_us"]) / 1e6
        cpu = {t["name"]: int(t["cpu_millipercent"]) / 1000 for t in threads.get(name, [])}
        other = sum(v for k, v in cpu.items() if k not in ("IDLE", "main", "timer", "bench"))
        n = int(period["n"])
        in_idle = sum(int(i["of_that_in_idle_millipercent"]) for i in interrupts.get(name, []))
        out.append(
            f"| {name} | {'yes' if phase['armed'] == '1' else 'no'} "
            f"| {MODES.get(int(phase['custom_mode']), phase['custom_mode'])} | {elapsed_s:.1f} "
            f"| {n} | {n / elapsed_s:.1f} "
            f"| {int(period['p50']) / 1000:.2f} / {int(period['p99']) / 1000:.2f} / "
            f"{int(period['p999']) / 1000:.2f} / {int(period['max']) / 1000:.2f} "
            f"| {late[name][0]['over_3000us']} ({int(late[name][0]['over_3000us']) / n:.2%}) "
            f"| {late[name][0]['over_5000us']} "
            f"| {cpu.get('IDLE', 0):.1f}% | {cpu.get('IDLE', 0) - in_idle / 1000:.1f}% "
            f"| {cpu.get('main', 0):.1f}% "
            f"| {cpu.get('timer', 0):.1f}% | {other:.1f}% |"
        )
    out += [
        "",
        "| Phase | AP_Scheduler extra loop time, max / mean (us) | Vehicle's own load figure "
        "| Log data written (kB/s) | Telemetry sent (kB/s) |",
        "|---|---|---:|---:|---:|",
    ]
    for phase in phases:
        name = phase["name"]
        if name not in sched:
            continue
        elapsed_s = int(phase["elapsed_us"]) / 1e6
        out.append(
            f"| {name} | {sched[name][0]['extra_loop_us_max']} / "
            f"{sched[name][0]['extra_loop_us_mean']} "
            f"| {int(sched[name][0]['load_permille']) / 10:.0f}% "
            f"| {int(io[name][0]['log_pages']) * 256 / 1000 / elapsed_s:.1f} "
            f"| {int(io[name][0]['mavlink_out_bytes']) / 1000 / elapsed_s:.1f} |"
        )
    out += [
        "",
        '"Extra loop time" is what AP_Scheduler adds to a loop\'s budget when tasks do not '
        "get their turn; it stays 0 while every task runs at least at a third of its rate.",
        "",
        "### Threads",
        "",
        "CPU share, and in brackets the stack bytes never used so far.",
        "",
    ]
    names: list[str] = []
    for phase in phases:
        for thread in threads.get(phase["name"], []):
            if thread["name"] not in names:
                names.append(thread["name"])
    shown = [phase["name"] for phase in phases if phase["name"] in threads]
    out.append("| Thread | FreeRTOS level | " + " | ".join(shown) + " |")
    out.append("|---|---:|" + "---:|" * len(shown))
    for thread_name in names:
        cells = []
        level = ""
        for phase_name in shown:
            match = [t for t in threads[phase_name] if t["name"] == thread_name]
            if match:
                level = match[0]["level"]
                cells.append(
                    f"{int(match[0]['cpu_millipercent']) / 1000:.2f}% "
                    f"({match[0]['stack_never_used_bytes']})"
                )
            else:
                cells.append("")
        out.append(f"| {thread_name} | {level} | " + " | ".join(cells) + " |")
    if interrupts:
        rows = {
            "interrupt handlers (inside the rows above)": "cpu_millipercent",
            "of that while the idle thread ran": "of_that_in_idle_millipercent",
        }
        for label, key in rows.items():
            cells = [
                f"{int(interrupts[name][0][key]) / 1000:.2f}%" if name in interrupts else ""
                for name in shown
            ]
            out.append(f"| {label} | | " + " | ".join(cells) + " |")
        cells = [
            f"{int(interrupts[name][0]['mean_ns']) / 1000:.2f}" if name in interrupts else ""
            for name in shown
        ]
        out.append("| time per interrupt (us) | | " + " | ".join(cells) + " |")
    out += [
        "",
        "`main` is ArduCopter's main loop (level 10 while it waits for an IMU sample, 8 "
        "otherwise). `rate`, where there is one, is Copter's rate thread. `timer` runs the simulated sensors' sampling and ArduPilot's IMU front "
        "end at 1 kHz. `log_io` and `io` are AP_Logger's and the HAL's IO threads. `bench` is "
        "the test's own thread; its work is done with the clock stopped, and what it shows "
        "here is its waking up 400 times a second to stop and restart the clock, and the "
        "printing of these tables.",
        "",
        "Interrupt handlers: the 10 kHz tick and the SPI controller's end of transfer, timed "
        "inside the dispatcher from the point where it knows the interrupt's source to its "
        "end. FreeRTOS charges that time to the thread that was interrupted, so it is inside "
        "the thread rows, in proportion to when each ran. Not in the handler figure, and "
        "also charged to the threads: saving and restoring the registers around the "
        "dispatcher, its question for the source and the thread switch after it.",
        "",
    ]
    return out


def parameter_defaults(out_dir: Path) -> dict[str, float]:
    """The parameter defaults embedded into the image; a later line overrides an earlier."""
    path = out_dir / "defaults.parm"
    values = {}
    if path.exists():
        for line in path.read_text().splitlines():
            parts = line.split("#")[0].replace(",", " ").split()
            if len(parts) == 2:
                values[parts[0]] = float(parts[1])
    return values


def first_edge(probe: dict[str, str]) -> str:
    """The first DShot edge of one frame of the phase, after its push returned."""
    if probe["first_edge_known"] != "1":
        return "not known"
    return f"{-int(probe['first_edge_before_return_ticks']) / int(probe['ticks_per_us']):+.1f}"


def distribution(record: dict[str, str], keys: tuple[str, ...], ticks_per_us: int) -> str:
    """Values of a statistics record, timer counts in the log, as microseconds."""
    if int(record["n"]) == 0:
        return ""
    return " / ".join(f"{int(record[key]) / ticks_per_us:.0f}" for key in keys)


def rate_section(lines: list[str], out_dir: Path) -> list[str]:
    """Who runs the rate controller and the motor output, how often, how late."""
    phases = {p["name"]: p for p in records(lines, "COPTER phase")}
    probes = {p["phase"]: p for p in records(lines, "COPTER rate_probe")}
    if not probes:
        return []
    periods = by_phase(lines, "dshot_period_ticks")
    latencies = by_phase(lines, "dshot_latency_ticks")
    slow = by_phase(lines, "slow_frame")
    threads = by_phase(lines, "thread")
    tasks = by_phase(lines, "task")
    defaults = parameter_defaults(out_dir)
    fast_rate = int(defaults.get("FSTRATE_ENABLE", 0))
    divisor = int(defaults.get("FSTRATE_DIV", 1))
    kinds = {0: "off", 1: "on, rate adapted to the load", 2: "on, fixed while armed", 3: "fixed"}
    out = [
        "## Rate controller and motor output",
        "",
        f"`FSTRATE_ENABLE` is {fast_rate} ({kinds.get(fast_rate, '?')}), `FSTRATE_DIV` "
        f"{divisor}. With 0 the main loop runs the rate controller and the motor output once "
        "per loop; otherwise Copter's rate thread takes gyro samples from the IMU front end's "
        "rate buffer, every `FSTRATE_DIV`-th of the 1000 a second, and runs both once per "
        "sample taken.",
        "",
        "Measured by a probe between the vehicle and the HAL's motor output driver "
        "(`copter/RateProbe.cpp`), which sees every push with the thread that made it, and by "
        "the simulated IMU, which reads from the rate buffer what happens to each gyro sample. "
        "The probe's own time is inside the pushing thread's CPU share; the last table says "
        "how much it is.",
        "",
        "| Phase | Motor frames by the rate thread / the main loop / others (per second) "
        "| Rate thread CPU | Gyro samples at divisor 1 / 2 / 3 / more | Queued for the rate "
        "thread | Dropped (buffer full) | Most samples waiting |",
        "|---|---|---:|---|---:|---:|---:|",
    ]
    problems = []
    for name, probe in probes.items():
        if name not in phases:
            continue
        elapsed_s = int(phases[name]["elapsed_us"]) / 1e6
        cpu = {t["name"]: int(t["cpu_millipercent"]) / 1000 for t in threads.get(name, [])}
        pushes = [int(probe[f"pushes_{who}"]) for who in ("rate", "main", "other")]
        samples = int(probe["gyro_samples"])
        shares = " / ".join(
            f"{int(probe[key]) / samples:.1%}" if samples else ""
            for key in ("decimation_1", "decimation_2", "decimation_3", "decimation_more")
        )
        out.append(
            f"| {name} | {' / '.join(f'{count / elapsed_s:.1f}' for count in pushes)} "
            f"| {f'{cpu['rate']:.1f}%' if 'rate' in cpu else 'no such thread'} | {shares} "
            f"| {int(probe['queued']) / elapsed_s:.1f} per second | {probe['dropped']} "
            f"| {probe['most_waiting']} |"
        )
        if fast_rate and (pushes[0] == 0 or pushes[1] != 0 or "rate" not in cpu):
            problems.append(
                f"PROBLEM: `FSTRATE_ENABLE` is {fast_rate} but in `{name}` the rate thread "
                f"sent {pushes[0]} motor frames and the main loop {pushes[1]}."
            )
        if not fast_rate and pushes[0] != 0:
            problems.append(f"PROBLEM: `FSTRATE_ENABLE` is 0 but a rate thread ran in `{name}`.")
    out += [
        "",
        '"Gyro samples at divisor" is the share of the phase that the rate thread spent at '
        "each rate: 1000, 500, 333 Hz, lower. With `FSTRATE_ENABLE 1` ArduPilot raises the "
        "divisor when more than two samples wait for the rate thread or AP_Scheduler adds "
        "extra loop time, and lowers it again after 0.1 s without either; the text messages "
        '"Rate CPU high/normal, rate set to ..." in the event list above are its own record '
        "of that. A sample is dropped when eight already wait.",
        "",
        "Time between two motor frames of the same thread, and time from a gyro sample to "
        "the frame that answers it, both taken when the push returns. The sample's time is "
        "taken in software when the simulated IMU has it, before the front end's filters; for "
        "the main loop it is the newest sample when the loop published its gyro data. "
        "Percentiles are upper edges of 10 us (period) and 5 us (latency) bins; minimum, mean "
        "and maximum are exact. Like every time of this report they are counts of the port's "
        "timer at its nominal rate. The first 5 ms of each phase are left out: the test reads "
        "the threads' run times there, which holds the vehicle's threads up for about a "
        "millisecond.",
        "",
        "| Phase | Thread | Frames | Period min / mean / p50 / p99 / max (us) "
        "| Gyro sample to motor frame: mean / p50 / p99 / p99.9 / max (us) "
        "| First DShot edge after the push returns (us) |",
        "|---|---|---:|---|---|---:|",
    ]
    period_keys = ("min", "mean", "p50", "p99", "max")
    latency_keys = ("mean", "p50", "p99", "p999", "max")
    for name, probe in probes.items():
        per_us = int(probe["ticks_per_us"])
        for period in periods.get(name, []):
            if int(period["n"]) == 0:
                continue
            latency = next(r for r in latencies[name] if r["thread"] == period["thread"])
            out.append(
                f"| {name} | {period['thread']} | {int(period['n']) + 1} "
                f"| {distribution(period, period_keys, per_us)} "
                f"| {distribution(latency, latency_keys, per_us)} | {first_edge(probe)} |"
            )
    out += [
        "",
        "The last column places the first DShot edge: for one frame per phase, the time "
        "from the return of the push to the edge (the driver's send time plus the generator's "
        "own count up to the edge); negative when the edge left before the push returned. "
        "Counted to the edge, the latencies are longer by that much.",
    ]
    out += [
        "",
        "| Phase | `run_rate_controller_main` in the main loop, mean (us) "
        "| `motors_output_main`, mean (us) | Rate-thread pushes without a queued sample "
        "| Probe: per push / per gyro sample (us) |",
        "|---|---:|---:|---:|---|",
    ]
    for name, probe in probes.items():
        means = {}
        for task in tasks.get(name, []):
            runs = int(task["runs"])
            means[task["name"].rstrip("*").split("::")[-1]] = (
                f"{int(task['total_us']) / runs:.1f}" if runs else ""
            )
        out.append(
            f"| {name} | {means.get('run_rate_controller_main', '')} "
            f"| {means.get('motors_output_main', '')} | {probe['unmatched']} "
            f"| {int(probe['probe_ticks_per_push']) / int(probe['ticks_per_us']):.1f} / "
            f"{int(probe['probe_ticks_per_sample']) / int(probe['ticks_per_us']):.1f} |"
        )
    out += [
        "",
        "With the rate thread the two main-loop tasks still run, and return at once "
        "(`Copter::run_rate_controller_main()` sets the controllers' loop time and resets the "
        "rate targets; `motors_output_main()` does nothing).",
        "",
    ]
    out += slow_frames(probes, slow)
    return out + problems + ([""] if problems else [])


def slow_frames(
    probes: dict[str, dict[str, str]], slow: dict[str, list[dict[str, str]]]
) -> list[str]:
    """The frames that left long after their gyro sample, and who ran meanwhile."""
    probes = {name: probe for name, probe in probes.items() if int(probe["pushes_rate"])}
    if not any(int(probe["slow_frames"]) for probe in probes.values()):
        return []
    limit = next(iter(probes.values()))["slow_us"]
    out = [
        f"Frames of the rate thread that left more than {limit} us after their gyro sample, "
        "per phase, and for the first eight of each phase: when in the phase, when the pushing thread reached "
        "the motor output (its `cork()`), and the main thread's FreeRTOS level at the push "
        "(8 is its own; 10 is the boost it has from waiting for its IMU sample until "
        "`AP_AHRS::update()`, the level of the rate thread; 9 is the timer thread's, which it "
        "has while the timer thread waits for a lock it holds).",
        "",
        "| Phase | Slow frames | At (s) | Sample to motor frame (us) | Sample to `cork()` (us) "
        "| Main thread's level |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for name, probe in probes.items():
        per_us = int(probe["ticks_per_us"])
        count = probe["slow_frames"]
        for frame in slow.get(name, []):
            out.append(
                f"| {name} | {count} | {int(frame['at_us']) / 1e6:.3f} "
                f"| {int(frame['latency_ticks']) / per_us:.0f} "
                f"| {int(frame['sample_to_cork_ticks']) / per_us:.0f} | {frame['main_level']} |"
            )
            count = ""
        if not slow.get(name):
            out.append(f"| {name} | 0 | | | | |")
    return [*out, ""]


def task_table(lines: list[str]) -> list[str]:
    phases = {p["name"]: p for p in records(lines, "COPTER phase")}
    tasks = by_phase(lines, "task")
    threads = by_phase(lines, "thread")
    shown = [name for name in phases if name in tasks]
    if not shown:
        return []
    rank_phase = shown[-1]
    out = [
        "## CPU share per AP_Scheduler task",
        "",
        "From AP_Scheduler's own per-task timing (`SCHED_OPTIONS` bit 0, the data behind "
        "`@SYS/tasks.txt`): the time on the clock from the start to the end of each run of a "
        "task. That is wall time inside the task: it contains the timer thread's 1 kHz "
        "sensor sampling, the tick interrupts and every other preemption that fell into the "
        "run, so the tasks add up to more than the main thread ran. Two shares are given:",
        "",
        "- **wall**: the task's total wall time over the length of the phase;",
        "- **CPU (est.)**: the wall share scaled by (main thread's FreeRTOS run time) / (sum "
        "of all tasks' wall time) of the phase, so that the tasks add up to what the main "
        "thread ran. This spreads the preemption over the tasks in proportion to their "
        "time, and it also spreads AP_Scheduler's own cost outside the tasks (waiting for "
        "the IMU sample, the loop's bookkeeping) over them; the walk through the task table "
        "is inside the tasks' wall time already, each task's timer starting where the "
        "previous one's stopped.",
        "",
        "Both are shares of the processor, not of the loop. Mean and max are wall times. "
        "Tasks marked `*` are fast tasks, run in every loop. A max marked `<=` is "
        "ArduPilot's running maximum from before the phase, which no run of the phase "
        "exceeded (the test only reads ArduPilot's counters; it does not clear them). OVR is "
        "ArduPilot's overrun counter: runs that took longer than the task's budget, plus (a "
        "quirk of 4.7.2's `task_slipped()`) runs that came later than twice the task's "
        "interval. Sorted by share in the last phase.",
        "",
    ]
    header = "| Task | Rate (Hz) | Budget (us) |"
    rule = "|---|---:|---:|"
    for name in shown:
        header += f" {name}: wall | CPU (est.) | mean (us) | max (us) | OVR |"
        rule += "---:|---:|---:|---:|---:|"
    out += [header, rule]

    by_index: dict[int, dict[str, dict[str, str]]] = defaultdict(dict)
    for name in shown:
        for task in tasks[name]:
            by_index[int(task["index"])][name] = task

    def share(index: int, phase: str) -> float:
        task = by_index[index].get(phase)
        if task is None:
            return 0.0
        return int(task["total_us"]) / int(phases[phase]["elapsed_us"])

    order = sorted(by_index, key=lambda index: -share(index, rank_phase))
    small: dict[str, float] = defaultdict(float)
    small_count = 0
    sums = {name: sum(share(index, name) for index in by_index) for name in shown}
    main_share = {}
    for name in shown:
        main = [t for t in threads.get(name, []) if t["name"] == "main"]
        main_share[name] = int(main[0]["cpu_millipercent"]) / 100000 if main else 0.0
    # Wall time to run time: what the main thread ran over what the tasks add up to.
    scale = {name: main_share[name] / sums[name] if sums[name] else 0.0 for name in shown}
    for index in order:
        row = by_index[index]
        first = next(iter(row.values()))
        if all(share(index, name) < 0.0005 for name in shown):
            small_count += 1
            for name in shown:
                small[name] += share(index, name)
            continue
        rate = int(first["rate_mhz"]) / 1000
        fast = first["name"].endswith("*")
        line = (
            f"| `{first['name']}` | {'loop' if fast or rate == 0 else f'{rate:g}'} "
            f"| {'' if fast else first['budget_us']} |"
        )
        for name in shown:
            task = row.get(name)
            if task is None or int(task["runs"]) == 0:
                line += " | | | | |"
                continue
            mean = int(task["total_us"]) / int(task["runs"])
            bound = "<= " if task.get("max_is_upper_bound") == "1" else ""
            line += (
                f" {share(index, name):.2%} | {share(index, name) * scale[name]:.2%} "
                f"| {mean:.0f} | {bound}{task['max_us']} | {'' if fast else task['overruns']} |"
            )
        out.append(line)
    line = f"| the other {small_count} tasks, each below 0.05% | | |"
    for name in shown:
        line += f" {small[name]:.2%} | {small[name] * scale[name]:.2%} | | | |"
    out.append(line)
    line = "| **all tasks** | | |"
    for name in shown:
        line += f" **{sums[name]:.2%}** | **{sums[name] * scale[name]:.2%}** | | | |"
    out.append(line)
    line = "| main thread (FreeRTOS run time) | | |"
    for name in shown:
        line += f" | {main_share[name]:.2%} | | | |"
    out.append(line)
    out += [
        "",
        "ArduPilot clears its counters every 10 s and the test adds them up ten times a "
        "second, so what a task did between the test's last look and a clear is missing "
        "from the wall column. Measured per phase, as the runs counted for the fast tasks "
        "against the main loops of the phase:",
        "",
        "| Phase | Counter clears | Main loops | Fast-task runs counted | Missing |",
        "|---|---:|---:|---:|---:|",
    ]
    periods = by_phase(lines, "loop_period_us")
    for name in shown:
        fast_runs = max(
            (int(task["runs"]) for task in tasks[name] if task["name"].endswith("*")), default=0
        )
        # The period statistics have one sample fewer than there were loops.
        loops = int(periods[name][0]["n"]) + 1 if name in periods else 0
        missing = f"{1 - fast_runs / loops:.2%}" if loops else ""
        out.append(
            f"| {name} | {phases[name]['counter_clears']} | {loops} | {fast_runs} | {missing} |"
        )
    out += [
        "",
        "The CPU (est.) column is not affected: it is scaled to the main thread's run time, "
        "which has no such gap.",
        "",
    ]
    return out


def memory(lines: list[str], test_bss: int) -> list[str]:
    memories = records(lines, "COPTER memory")
    threads = records(lines, "COPTER thread")
    if not memories:
        return []
    last = memories[-1]
    stacks = {}
    for thread in threads:
        stacks[thread["name"]] = int(thread["stack_never_used_bytes"])
    scaffolding = CONSOLE_BUFFER_BYTES + BENCH_STACK_BYTES + test_bss
    used = int(last["data_and_bss_bytes"]) + int(last["heap_used_bytes"])
    out = [
        "## RAM at run time",
        "",
        "| | bytes | KiB |",
        "|---|---:|---:|",
        f"| data + bss | {last['data_and_bss_bytes']} "
        f"| {int(last['data_and_bss_bytes']) / 1024:.1f} |",
        f"| heap in use at the end (the C library's break; includes thread stacks and "
        f"freed blocks) | {last['heap_used_bytes']} | {int(last['heap_used_bytes']) / 1024:.1f} |",
        f"| heap largest during the run | "
        f"{max(int(m['heap_used_bytes']) for m in memories)} "
        f"| {max(int(m['heap_used_bytes']) for m in memories) / 1024:.1f} |",
        f"| free below the end of the blob's data region (`Util::available_memory()`) "
        f"| {last['heap_free_bytes']} | {int(last['heap_free_bytes']) / 1024:.1f} |",
        f"| **RAM used: data + bss + heap** "
        f"| {int(last['data_and_bss_bytes']) + int(last['heap_used_bytes'])} "
        f"| {(int(last['data_and_bss_bytes']) + int(last['heap_used_bytes'])) / 1024:.1f} |",
        "",
        "The chip has 2048 KiB of SRAM; the blob's data region is 896 KiB of it (the image "
        "that starts the blob keeps the rest).",
        "",
        f"The RAM figure includes about {scaffolding / 1024:.0f} KiB that belong to the test "
        f"and not to the vehicle: the console buffer of the port ({CONSOLE_BUFFER_BYTES} "
        f"bytes of bss), the bench thread's stack ({BENCH_STACK_BYTES} bytes of heap) and "
        f"the bss of the simulated world, ground station and bench ({test_bss} bytes, from "
        f"the size table). Without them the vehicle uses about "
        f"{(used - scaffolding) / 1024:.0f} "
        f"KiB. Another 16 KiB of bss is the RAM that stands in for parameter storage; a "
        f"real board keeps that in flash.",
        "",
        "Thread stacks, bytes never used at the end of the run: "
        + ", ".join(f"`{name}` {free}" for name, free in stacks.items())
        + ". The main thread's stack is 32768 bytes, the timer thread's 8192, the IO "
        "threads' 4096.",
        "",
    ]
    return out


def traffic(lines: list[str]) -> list[str]:
    totals = records(lines, "COPTER mavlink_out")
    messages = records(lines, "COPTER mavlink_message")
    run = records(lines, "COPTER run")
    logged = records(lines, "COPTER log")
    storage = records(lines, "COPTER storage")
    if not totals:
        return []
    out = [
        "## Telemetry, logging, parameters over the whole run",
        "",
        f"- MAVLink out: {totals[0]['bytes']} bytes in {totals[0]['messages']} messages over "
        f"a link limited to 115200 baud; {totals[0]['bad_frames']} frames failed their "
        f"checksum at the ground station.",
    ]
    telem2 = records(lines, "COPTER telem2_out")
    if telem2:
        out.append(
            f"- Second telemetry port (serial1): {telem2[0]['bytes']} bytes at "
            f"{telem2[0]['baud']} baud, taken by a far end that discards them."
        )
    if logged:
        out.append(
            f"- Log: {logged[0]['pages']} pages of 256 bytes "
            f"({int(logged[0]['pages']) * 256 / 1024:.0f} KiB) went to the data flash model."
        )
    if storage:
        out.append(
            f"- Parameter storage: {storage[0]['bytes_written']} bytes written (the first "
            f"16 KiB of them is the erase of the empty storage at the first start)."
        )
    dshot = records(lines, "COPTER dshot")
    if dshot:
        out.append(
            f"- Motor output: {dshot[0]['frames_sent']} DShot frames sent by the HAL's driver "
            f"({dshot[0]['frames_ended']} reported complete by the generator; "
            f"{dshot[0]['frames_waited']} waited for the frame before to leave the pins, "
            f"{dshot[0]['frames_skipped']} were not sent)."
        )
    fxp = records(lines, "COPTER fxp")
    if fxp:
        kinds = {"0": "float", "2": "rank-one float", "3": "fixed point"}
        counters = ", ".join(f"{key} {value}" for key, value in fxp[0].items() if "_" in key)
        out.append(
            f"- EKF3 kernels of `experiments/fixedpoint`: covariance prediction in "
            f"{kinds[fxp[0]['cov'].replace('1', '3')]}, 3-axis magnetometer fusion in "
            f"{kinds[fxp[0]['mag']]}. Range counters over the run (a refused call falls back "
            f"to ArduPilot's float code): {counters}."
        )
    if run:
        out.append(
            f"- {run[0]['loops']} main loops in {run[0]['frames']} frames of 2.5 ms; the "
            f"world's thread came late to {run[0]['late_frames']} of them."
        )
    out += ["", "| MAVLink message | Count | Bytes |", "|---|---:|---:|"]
    for message in sorted(messages, key=lambda m: -int(m["bytes"])):
        name = MESSAGES.get(int(message["id"]), f"id {message['id']}")
        out.append(f"| {name} | {message['count']} | {message['bytes']} |")
    out.append("")
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("--log", default="board.log", help="board.log (default) or twin.log")
    args = parser.parse_args()

    log = args.out_dir / args.log
    # The profiler's lines are profile_report's.
    lines = [line for line in log_lines(log) if not line.startswith("PROF ")]
    where = "one Dabao board" if args.log == "board.log" else "the QEMU twin"
    print(f"# Whole ArduCopter on AP_HAL_Baochip: `{args.out_dir.name}`, run on {where}")
    print()
    print(f"Source: `{args.log}`. Copter-4.7.2, unmodified, linked with the out-of-tree HAL.")
    print()
    if args.log == "board.log":
        print(timer_rate(log))
    else:
        print(
            "The emulated processor runs 400 million instructions per second of its own "
            "time, about twice a Baochip: the twin's times and CPU shares say nothing about "
            "the board. The twin shows that the image works."
        )
    print()
    finished = any(line == "HALTEST end" for line in lines)
    for line in lines:
        if line.startswith(("PORT", "ERROR")):
            print(f"PROBLEM: {line}")
    if not finished:
        print("PROBLEM: the log has no `HALTEST end` line; the test did not finish.")
        print()
    # The `-micro` cases check their millisecond clock against the microsecond clock.
    for check in records(lines, "COPTER millis_check"):
        if check["failures"] != "0":
            print(
                f"PROBLEM: millis() differed from micros64() / 1000 in {check['failures']} checks."
            )
            print()
    sections = (
        events(lines)
        + tracking(lines)
        + accuracy(lines)
        + phase_table(lines)
        + rate_section(lines, args.out_dir)
        + task_table(lines)
        + profile_report.report(args.out_dir, args.log)
        + memory(lines, test_only_bss(args.out_dir / "size.md"))
        + traffic(lines)
    )
    print("\n".join(sections))
    for extra in ("size.md", "features.md"):
        path = args.out_dir / extra
        if path.exists():
            print(path.read_text())
    print((HERE / "what_is_simulated.md").read_text())
    if not finished:
        sys.exit(1)


if __name__ == "__main__":
    main()
