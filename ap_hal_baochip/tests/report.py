"""Turn the board log of an AP_HAL_Baochip test into a report.

    python3 report.py <dabao/out/ap-hal/<test>>     # reads board.log, twin.log

The tests print times computed from the timer's nominal rate (350 MHz); the
report states what the log's two calibrations measured.
"""

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "dabao" / "host"))
import report as bench_report  # noqa: E402  (dabao/host/report.py: board log parsing)

FIELD = re.compile(r"(\w+)=(\S+)")
NOMINAL_TIMER_HZ = 350e6
DIST_FIELDS = ("n", "min", "mean", "p50", "p99", "p999", "max")


def fields(line: str) -> dict[str, str]:
    return dict(FIELD.findall(line))


def test_lines(path: Path) -> list[str]:
    """Lines of the test itself, without the capture's time stamps."""
    lines = []
    for raw in path.read_text().splitlines():
        _, tab, line = raw.partition("\t")
        lines.append(line if tab else raw)
    kinds = ("HALTEST", "LOOP", "STATE", "OUT", "PORT", "ERROR", "SPI", "DSHOT")
    return [line for line in lines if line.startswith(kinds)]


def us(nanoseconds: str) -> str:
    return f"{int(nanoseconds) / 1000:.2f}"


def dist_row(label: str, values: dict[str, str], scale=us) -> str:
    cells = [values["n"]] + [scale(values[name]) for name in DIST_FIELDS[1:]]
    return f"| {label} | " + " | ".join(cells) + " |"


DIST_HEADER = (
    "| Samples | min | mean | p50 | p99 | p99.9 | max |\n|---|---:|---:|---:|---:|---:|---:|---:|"
)


def check(ok: bool, text: str) -> str:
    return f"- {'PASS' if ok else 'FAIL'}: {text}"


def resolution_note(runs: list[dict[str, str]], scale=us, unit: str = "us") -> str:
    """What the percentiles of these distributions are worth."""
    widths = sorted({int(run["bin"]) for run in runs if "bin" in run})
    if not widths:
        return ""
    steps = ", ".join(scale(str(width)) for width in widths)
    return (
        f"Percentiles are upper edges of histogram bins ({steps} {unit} wide), so up to one "
        "bin above the true value, and never above the maximum; min, mean and max are exact."
    )


def line_checks(
    by_kind: dict[str, list[dict[str, str]]], kind: str, label: str, must_loop: bool
) -> list[str]:
    """One UART line through Baochip::HostUART: the probe and, when it looped
    back, the stream, the full ring and the interrupt path. `must_loop`: the
    wire is a loopback wherever the test ran."""
    wire = by_kind[f"{kind}_wire"][0]
    counters = by_kind[f"{kind}_counters"][0]
    out = [
        check(
            wire["queued"] == "64" and wire["tx_done"] == "1" and wire["actual_baud"] != "0",
            f"{label} opens at {wire['baud']} baud ({wire['actual_baud']} from the divider) and "
            f"sends {wire['queued']} bytes within 20 ms; the wire is {wire['wire']} "
            f"({wire['received']} bytes came back)",
        )
    ]
    if must_loop:
        out.append(check(wire["wire"] == "loopback", f"{label}: RX hears TX"))
    if wire["wire"] != "loopback":
        return out
    stream = by_kind[f"{kind}_stream"][0]
    overrun = by_kind[f"{kind}_overrun"][0]
    sent, received, dropped = (int(overrun[k]) for k in ("sent", "received", "dropped"))
    out += [
        check(
            counters["stream_ok"] == "1" and stream["wrong"] == "0",
            f"{stream['received']} of {stream['bytes']} bytes came back in order through the "
            f"rings, {stream['wrong']} wrong, in {stream['ms']} ms",
        ),
        check(
            dropped > 0 and received + dropped == sent and received < int(overrun["ring_bytes"]),
            f"{sent} bytes into a {overrun['ring_bytes']}-byte receive ring without reading: "
            f"{received} kept, {dropped} counted as dropped",
        ),
        check(
            int(counters["interrupts"]) > 0 and int(counters["interrupt_bytes"]) > 0,
            f"the receive interrupt moved {counters['interrupt_bytes']} bytes in "
            f"{counters['interrupts']} interrupts (the timer thread's poll: "
            f"{counters['poll_bytes']}), {counters['line_errors']} line errors",
        ),
    ]
    return out


def uart_checks(by_kind: dict[str, list[dict[str, str]]], from_twin: bool) -> list[str]:
    """UART2 through Baochip::HostUART. Logs from before the UART tests have none."""
    if "uart_wire" not in by_kind:
        return []
    if by_kind["uart_wire"][0].get("host") == "none":
        return [
            "- UART2: not tested, the image that ran the blob has no UART functions "
            "(rebuild dabao/out/image)."
        ]
    return line_checks(by_kind, "uart", "UART2", from_twin)


def bio_uart_checks(by_kind: dict[str, list[dict[str, str]]]) -> list[str]:
    """The BIO UART (PC7/PC8). Its own loopback needs no wire, so it is checked
    on a board as in the twin; what PC7 hears from PC8 depends on the wiring."""
    if "bio_uart_wire" not in by_kind:
        return []
    if by_kind["bio_uart_wire"][0].get("host") == "none":
        return [
            "- BIO UART: not tested, the image that ran the blob has no BIO UART functions "
            "(rebuild dabao/out/image)."
        ]
    out = line_checks(by_kind, "bio_uart", "BIO UART, RX on its TX pin", True)
    for rate in by_kind.get("bio_uart_rate_stream", []):
        out.append(
            check(
                rate["received"] == rate["bytes"]
                and rate["wrong"] == "0"
                and rate["line_errors"] == "0",
                f"BIO UART at {rate['baud']} baud ({rate['actual_baud']} from the divider): "
                f"{rate['received']} of {rate['bytes']} bytes back, {rate['wrong']} wrong, "
                f"{rate['line_errors']} line errors, in {rate['ms']} ms",
            )
        )
    pins = by_kind["bio_uart_pins_wire"][0]
    meaning = {
        "silent": "nothing on PC7",
        "loopback": "PC8 is joined to PC7",
        "data": "a device sends on PC7",
    }
    out.append(
        f"- BIO UART from PC8 to PC7: {pins['wire']} ({meaning.get(pins['wire'], '?')}, "
        f"{pins['received']} bytes came back)."
    )
    if pins["wire"] == "loopback":
        out += line_checks(by_kind, "bio_uart_pins", "BIO UART through the PC8-PC7 wire", True)
    return out


def selftest(lines: list[str], from_twin: bool) -> list[str]:
    out = ["## Scheduler and locks", ""]
    by_kind: dict[str, list[dict[str, str]]] = {}
    for line in lines:
        parts = line.split()
        if len(parts) >= 2 and parts[0] == "HALTEST":
            by_kind.setdefault(parts[1], []).append(fields(line))

    levels = ", ".join(
        f"{p['base']}{'+' + p['offset'] if p['offset'] != '0' else ''}={p['level']}"
        for p in by_kind.get("priority", [])
    )
    out.append(f"FreeRTOS level of each ArduPilot priority base: {levels}.")
    out.append("")
    before_start = by_kind["pre_scheduler"][0]
    starved = by_kind["timer_starved"][0]
    io_process = by_kind["io_process"][0]
    stops = {run["by"]: run for run in by_kind["clock_stopped"]}
    pause = by_kind["pause_holds"][0]
    delays = by_kind["delay_error_ns"]
    preempt = by_kind["preempt"][0]
    boost = by_kind["boost"][0]
    held, released = by_kind["mutex"]
    inherit = by_kind["pi"][0]
    timeout = by_kind["wait_timeout"][0]
    clock = by_kind["clock"][0]
    masked = by_kind["clock_masked_tick"][0]
    out += [
        check(
            preempt["order"] == preempt["expected"],
            f"a woken higher-priority thread runs at once, a lower one when the main thread "
            f"sleeps (order {preempt['order']})",
        ),
        check(
            preempt["main_in_main_thread"] == "1" and preempt["high_in_main_thread"] == "0",
            "in_main_thread() is true only in the main thread",
        ),
        check(
            (boost["level_before"], boost["level_boosted"], boost["level_after"])
            == ("8", "10", "8"),
            f"delay_microseconds_boost() raises the main thread from level {boost['level_before']} "
            f"to {boost['level_boosted']}, boost_end() returns it to {boost['level_after']}",
        ),
        check(
            held["other_took"] == "0" and int(held["waited_us"]) >= 20000,
            f"a lock held twice and given once stays locked; take(20 ms) from another thread "
            f"failed after {int(held['waited_us']) / 1000:.2f} ms",
        ),
        check(released["other_took"] == "1", "after the second give another thread gets the lock"),
        check(
            released["main_level_after_give"] == released["main_level"],
            f"a waiter that timed out leaves the holder at its own priority once the lock is "
            f"given, with another lock still held (level {released['main_level_after_give']})",
        ),
        check(
            inherit["order"] == inherit["expected"]
            and inherit["low_level_while_held"] == inherit["high_level"],
            f"priority inheritance: the low thread ran at level {inherit['low_level_while_held']} "
            f"while it held the lock (order {inherit['order']})",
        ),
        check(
            inherit["low_level_after_give"] == inherit["low_level"],
            f"the inherited priority ends when the contended lock is given, with another "
            f"lock still held: the low thread is back at level {inherit['low_level_after_give']}",
        ),
        check(
            timeout["got"] == "0" and int(timeout["waited_us"]) >= int(timeout["us"]),
            f"BinarySemaphore::wait({timeout['us']} us) timed out after {timeout['waited_us']} us",
        ),
        check(
            clock["backwards"] == "0" and masked["backwards"] == "0" and masked["stalled"] == "0",
            f"micros64() never went backwards in {int(clock['reads']):,} reads over "
            f"{clock['seconds']} s (largest step {clock['largest_step_us']} us) nor in "
            f"{masked['trials']} reads across a tick with interrupts off",
        ),
        check(
            abs(int(clock["elapsed_us"]) - int(clock["kernel_tick_us"])) <= 200,
            f"micros64() and the kernel tick agree: {clock['elapsed_us']} us against "
            f"{clock['kernel_tick_us']} us",
        ),
        check(any("via=hal.console" in line for line in lines), "hal.console output arrives"),
        *uart_checks(by_kind, from_twin),
        *bio_uart_checks(by_kind),
        check(
            sum(int(run["early"]) for run in delays) == 0,
            f"delay_microseconds() never returned early on micros64() in "
            f"{sum(int(run['n']) for run in delays)} calls of "
            f"{', '.join(run['us'] for run in delays)} us",
        ),
        check(
            int(before_start["delay_ms_took_us"]) >= int(before_start["delay_ms"]) * 1000
            and int(before_start["delay_us_took_us"]) >= int(before_start["delay_us"]),
            f"before the scheduler runs, delay({before_start['delay_ms']}) took "
            f"{before_start['delay_ms_took_us']} us and delay_microseconds("
            f"{before_start['delay_us']}) took {before_start['delay_us_took_us']} us",
        ),
        check(
            before_start["interrupts_on_in_main"] == before_start["interrupts_on_at_entry"],
            f"the constructors of static semaphores leave the interrupt enable as the host "
            f"set it (at entry {before_start['interrupts_on_at_entry']}, in main() "
            f"{before_start['interrupts_on_in_main']})",
        ),
        check(
            int(starved["shortest_interval_us"]) >= 850
            and int(starved["calls"]) <= int(starved["window_ms"]) + 3,
            f"a timer thread kept from running for {starved['starved_ms']} ms does not make up "
            f"the calls it missed: {starved['calls']} calls in the {starved['window_ms']} ms "
            f"after, the shortest interval {starved['shortest_interval_us']} us",
        ),
        check(
            int(io_process["calls"]) >= int(io_process["window_ms"]) // 2,
            f"a process registered with register_io_process() runs: {io_process['calls']} "
            f"calls in {io_process['window_ms']} ms",
        ),
        check(
            all(
                run["backwards"] == "0" and int(run["largest_step_us"]) <= 50
                for run in stops.values()
            )
            and set(stops) == {"console_flush", "world_pause"},
            f"micros64() does not step back or jump across a console flush "
            f"({stops['console_flush']['trials']} flushes, largest step "
            f"{stops['console_flush']['largest_step_us']} us) or a world pause "
            f"({stops['world_pause']['trials']} pauses in the last 15 us of a tick period, "
            f"largest step {stops['world_pause']['largest_step_us']} us)",
        ),
        check(
            pause["interrupts_came_on"] == "0" and pause["clock_moved"] == "0",
            f"inside a world pause a lock's critical section leaves interrupts off and the "
            f"clock stands still ({pause['trials']} pauses)",
        ),
        "",
        "## Timer process at 1 kHz: error of the interval between calls (microseconds)",
        "",
        "| Main thread | Calls per second | Samples | min | mean | p50 | p99 | p99.9 | max |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for run in by_kind["timer_interval_error_ns"]:
        rate = int(run["calls_per_1000s"]) / 1000
        out.append(dist_row(f"{run['main']} | {rate:.2f}", run))
    out += ["", resolution_note(by_kind["timer_interval_error_ns"])]
    out += ["", "## delay_microseconds(): error against the requested time (microseconds)", ""]
    out.append("| Requested | Returned early | Samples | min | mean | p50 | p99 | p99.9 | max |")
    out.append("|---:|---:|---:|---:|---:|---:|---:|---:|---:|")
    for run in delays:
        out.append(dist_row(f"{run['us']} us | {run['early']}", run))
    delay_ms = by_kind["delay_ms"][0]
    out += [
        "",
        'The error is measured in timer ticks from just before the call; "returned early" '
        "counts calls after which micros64() had advanced by less than the request. "
        + resolution_note(delays),
        "",
        f"delay({delay_ms['ms']} ms) took {int(delay_ms['elapsed_us']) / 1000:.2f} ms.",
        "",
        "## signal_ISR() in the tick interrupt to the waiting thread running (microseconds)",
        "",
    ]
    out.append("| Rate | Samples | min | mean | p50 | p99 | p99.9 | max |")
    out.append("|---:|---:|---:|---:|---:|---:|---:|---:|")
    for run in by_kind["isr_to_thread_ns"]:
        out.append(dist_row(f"{run['rate_hz']} Hz", run))
    out += ["", resolution_note(by_kind["isr_to_thread_ns"])]
    return out


def ms(nanoseconds: str) -> str:
    return f"{int(nanoseconds) / 1e6:.3f}"


def loop_lines(lines: list[str], kind: str) -> list[dict[str, str]]:
    return [fields(line) for line in lines if line.startswith(f"LOOP {kind} ")]


def state_check(lines: list[str], reference: Path, what: str) -> str:
    """Compares the STATE lines with those of another run of the same flight."""
    ours = [line for line in lines if line.startswith("STATE")]
    if not reference.exists():
        return (
            f"- NOT CHECKED: {reference} is missing, so EKF3's results have nothing to compare to"
        )
    theirs = [line for line in reference.read_text().splitlines() if line.startswith("STATE")]
    same = ours == theirs
    return check(
        same and len(ours) > 0,
        f"EKF3's {len(ours)} STATE lines are {'identical to' if same else 'DIFFERENT from'} {what}",
    )


def motor_check(lines: list[str], twin: Path) -> str:
    ours = [line for line in lines if line.startswith("OUT motor_pwm_us")]
    if not twin.exists():
        return f"- NOT CHECKED: {twin} is missing"
    theirs = [line for line in twin.read_text().splitlines() if line.startswith("OUT motor_pwm_us")]
    same = ours == theirs and len(ours) == 1
    return (
        f"- Motor outputs {'equal' if same else 'differ from'} this test's emulator run "
        f"({fields(ours[0])['hash'] if ours else 'no hash'}). They depend on which raw gyro "
        "samples arrive before each loop, so a difference is not an error."
    )


def loop_tables(lines: list[str]) -> list[str]:
    out = ["## Main loop (milliseconds)", ""]
    out.append("| Part of the flight | What | Samples | min | mean | p50 | p99 | p99.9 | max |")
    out.append("|---|---|---:|---:|---:|---:|---:|---:|---:|")
    names = {
        "period_ns": "loop period",
        "work_ns": "work per loop",
        "ekf_ns": "EKF3 step",
    }
    for part in ("all", "flight"):
        for kind, name in names.items():
            for run in loop_lines(lines, kind):
                if run["part"] == part:
                    out.append(dist_row(f"{part} | {name}", run, ms))
    out += [
        "",
        "| Part of the flight | Loops | Loops with more than 2.5 ms of work | Share | Work beyond 2.5 ms, mean of those | Periods over 2.6 ms |",
    ]
    out.append("|---|---:|---:|---:|---:|---:|")
    for run in loop_lines(lines, "overruns"):
        over = int(run["work_over_frame"])
        mean_over = int(run["total_over_ns"]) / over / 1e6 if over else 0.0
        out.append(
            f"| {run['part']} | {run['frames']} | {over} | {over / int(run['frames']):.2%} | "
            f"{mean_over:.3f} ms | {run['late_periods']} |"
        )
    out += ["", resolution_note(loop_lines(lines, "period_ns"), ms, "ms")]
    return out


def rate_tables(lines: list[str]) -> list[str]:
    out = ["", "## 1 kHz paths (microseconds)", ""]
    out.append("| What | Samples | min | mean | p50 | p99 | p99.9 | max |")
    out.append("|---|---:|---:|---:|---:|---:|---:|---:|")
    for run in loop_lines(lines, "imu_interval_error_ns"):
        out.append(dist_row("IMU sample interval, error against 1 ms", run))
    for run in loop_lines(lines, "rate_period_error_ns"):
        when = "while EKF3 runs" if run["when"] == "ekf_running" else "whole flight"
        out.append(dist_row(f"rate thread period, error against 1 ms, {when}", run))
    for run in loop_lines(lines, "rate_latency_ns"):
        out.append(dist_row("raw gyro sample ready to rate thread running", run))
    for run in loop_lines(lines, "rate_work_ns"):
        out.append(dist_row("rate controller and motor output, per sample", run))
    shown = [
        run
        for kind in (
            "imu_interval_error_ns",
            "rate_period_error_ns",
            "rate_latency_ns",
            "rate_work_ns",
        )
        for run in loop_lines(lines, kind)
    ]
    out += [
        "",
        "All rows start with the first loop of the flight, after the threads have started. "
        + resolution_note(shown),
    ]
    for run in loop_lines(lines, "rate_backlog"):
        out += [
            "",
            f"Most gyro samples waiting when the rate thread started one: {run['most_samples_waiting']}.",
        ]
    return out


def thread_table(lines: list[str]) -> list[str]:
    out = ["", "## Threads", ""]
    out.append("| Thread | FreeRTOS level | Share of the processor | Stack never used (bytes) |")
    out.append("|---|---:|---:|---:|")
    threads = loop_lines(lines, "thread")
    for thread in sorted(threads, key=lambda t: -int(t["cpu_millipercent"])):
        out.append(
            f"| {thread['name']} | {thread['level']} | {int(thread['cpu_millipercent']) / 1000:.2f}% | "
            f"{thread['stack_never_used_bytes']} |"
        )
    for run in loop_lines(lines, "interrupts"):
        share = int(run["cpu_millipercent"]) / 1000
        in_idle = int(run["of_that_in_idle_millipercent"]) / 1000
        idle = sum(int(t["cpu_millipercent"]) for t in threads if t["name"] == "IDLE") / 1000
        out += [
            f"| interrupt handlers (inside the rows above) | | {share:.2f}% | |",
            "",
            f"Interrupt handlers: {run['count']} interrupts, {int(run['mean_ns']) / 1000:.2f} us "
            f"each inside the dispatcher, from the point where it knows the interrupt's source "
            f"to its end (the tick, and SPI's end of transfer where the test uses it). FreeRTOS "
            f"charges that time to the thread that was interrupted, so the rows above contain "
            f"it: {in_idle:.2f}% of the processor is handler time inside IDLE's {idle:.2f}%, "
            f"which leaves {idle - in_idle:.2f}% idle. The saving and restoring of the "
            f"registers around the dispatcher, its question for the source and the thread "
            f"switch after it are not in this figure; they too are charged to the threads.",
        ]
    for memory in loop_lines(lines, "memory"):
        out += [
            "",
            f"Heap: {memory['heap_used_bytes']} bytes used, {memory['heap_free_bytes']} free.",
        ]
    return out


def dshot_latency_tables(lines: list[str]) -> list[str]:
    """`rate-dshot`: from a gyro sample to the first DShot edge on the pins."""
    runs = loop_lines(lines, "dshot_latency_ns")
    if not runs:
        return []
    out = ["", "## Gyro sample to DShot on the pins (microseconds)", ""]
    out.append("| What | Samples | min | mean | p50 | p99 | p99.9 | max |")
    out.append("|---|---:|---:|---:|---:|---:|---:|---:|")
    for run in runs:
        when = "while EKF3 runs" if run["when"] == "ekf_running" else "whole flight"
        out.append(dist_row(f"gyro sample time stamp to first DShot edge, {when}", run))
    names = {
        "packets_taken_to_first_edge": "of that: generator, packets taken to first edge",
        "frame_length": "DShot600 frame on the pins",
    }
    for run in loop_lines(lines, "dshot_generator_ns"):
        out.append(dist_row(names[run["what"]], run))
    out += [
        "",
        "The path starts at a time stamp that the simulated IMU driver takes in software when "
        "it has its sample (in the timer thread, before it hands the sample to ArduPilot's "
        "front end) and ends at the first edge as the generator reports it. It does not "
        "contain what a real driver does before that point: the sensor's data-ready "
        "interrupt, the SPI read of the sample (17.5 us for 1+14 bytes, see `drivers`) and "
        "the pick-up from the sensor's FIFO. " + resolution_note(runs),
    ]
    for run in loop_lines(lines, "dshot_frames"):
        lost = int(run["lost"]) + int(run["skipped"])
        out += [
            "",
            check(
                lost == 0 and int(run["not_paired"]) == 0,
                f"{run['sent']} frames sent, {run['ended']} reported as ended by the generator "
                f"(the last one's report is not read), {run['waited']} waited for the frame "
                f"before to leave the pins, {run['skipped']} not sent, {run['lost']} lost",
            ),
        ]
    return out


# Polled transfers on bare metal at the same clock, in microseconds: the mean
# of "until finished" and of "copy out" for 15 and 257 bytes at divider 3 in
# dabao/out/io-baremetal/report.md.
RAW_TRANSFER_US = {"15": 9.8, "257": 137.3}
RAW_COPY_OUT_US = {"15": 2.0, "257": 6.6}
# Our own limit for calling a DShot timing good; ESCs accept more.
DSHOT_TOLERANCE = 0.05


def kind_lines(lines: list[str], prefix: str) -> list[dict[str, str]]:
    return [fields(line) for line in lines if line.startswith(prefix + " ")]


def spi_tables(lines: list[str]) -> list[str]:
    names = {
        "call": "whole `transfer()` call",
        "start_to_interrupt": "start to end-of-transfer interrupt",
        "interrupt_to_thread": "interrupt to the calling thread running",
    }
    out = ["## SPI transfers through the HAL (microseconds)", ""]
    for run in kind_lines(lines, "SPI open"):
        out += [
            f"Device `{run['name']}` on bus {run['bus']}, of {run['devices']} in the table.",
            "",
        ]
    out.append("| Bytes | What | Samples | min | mean | p50 | p99 | p99.9 | max |")
    out.append("|---:|---|---:|---:|---:|---:|---:|---:|---:|")
    clocks = set()
    failures = 0
    for run in kind_lines(lines, "SPI transfer"):
        out.append(dist_row(f"{run['bytes']} | {names[run['what']]}", run))
        if "clock_hz" in run:
            clocks.add(int(run["clock_hz"]))
            failures += int(run["failures"])
    raw = ", ".join(
        f"{us} us for {n} bytes plus {RAW_COPY_OUT_US[n]} us to copy the received bytes out"
        for n, us in RAW_TRANSFER_US.items()
    )
    out += [
        "",
        f"SPI clock {', '.join(f'{c / 1e6:.2f} MHz' for c in sorted(clocks))}; "
        f"{failures} failed transfers. Polled on bare metal without the HAL, from the start "
        f"until the controller is finished: {raw}. The HAL's whole call contains the copy "
        f"into the controller's buffer and out of it. "
        + resolution_note(kind_lines(lines, "SPI transfer")),
        "",
        "## SPI data path",
        "",
        "Every form of transfer with distinct bytes: how many bytes the bus clocked and "
        "what ended up in the caller's buffer. The QEMU twin wires MISO to MOSI, so every "
        "byte sent comes back and a wrong offset or length shows; on a Dabao nothing is "
        "connected, every byte reads `ff`, and only the lengths and the untouched bytes "
        "behind the buffer are checked.",
        "",
    ]
    data_cases = kind_lines(lines, "SPI data")
    for run in data_cases:
        out.append(
            check(
                run["ok"] == "1",
                f"`{run['case']}` ({run['wire']} wire): {run['clocked_bytes']} bytes clocked, "
                f"{run['expected_bytes']} expected, buffer afterwards `{run['received']}`",
            )
        )
    if not data_cases:
        out.append(check(False, "the data path test did not run"))
    out += [
        "",
        "## Periodic callback on the bus thread (microseconds)",
        "",
        "The callback reads 1+14 bytes, as an IMU driver does.",
        "",
        "| Rate | Main thread | What | Samples | min | mean | p50 | p99 | p99.9 | max |",
        "|---:|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    what = {"interval_error": "interval, error against the period", "callback_time": "callback"}
    load = {"idle": "asleep", "ekf3": "EKF3 in flight"}
    for run in kind_lines(lines, "SPI periodic"):
        label = f"{run['rate_hz']} Hz | {load[run['load']]} | {what[run['what']]}"
        out.append(dist_row(label, run))
    out += ["", resolution_note(kind_lines(lines, "SPI periodic"))]
    return out


def probe_section(lines: list[str]) -> list[str]:
    out = ["", "## ArduPilot's ICM-4xxxx driver probing the empty bus", ""]
    transfers = [fields(line) for line in lines if line.startswith("SPI probe transfer=")]
    for run in transfers:
        out.append(
            f"- transfer {run['transfer']} at {int(run['clock_hz']) / 1e6:.2f} MHz: "
            f"sent `{run['sent']}`, received `{run['received']}`"
        )
    results = [fields(line) for line in lines if line.startswith("SPI probe result=")]
    for run in results:
        clean = run["result"] == "no_sensor" and run["failed_transfers"] == "0"
        out.append(
            check(
                clean and all(t["ok"] == "1" for t in transfers),
                f"the driver gave up with `{run['result']}` after {run['transfers']} transfers "
                f"and {run['elapsed_us']} us, {run['failed_transfers']} transfers failed",
            )
        )
    if not results:
        out.append(check(False, "the probe did not return"))
    return out


def dshot_section(lines: list[str]) -> list[str]:
    out = ["", "## DShot through RCOutput", ""]
    clock_hz = {
        run["rate_kbit"]: int(run["generator_clock_hz"]) for run in kind_lines(lines, "DSHOT open")
    }
    frames = kind_lines(lines, "DSHOT frame")
    for rate in clock_hz:
        mine = [f for f in frames if f["rate_kbit"] == rate]
        good = [f for f in mine if f["ok"] == "1"]
        out.append(
            check(
                len(good) == len(mine) and len(mine) > 0,
                f"DShot{rate}: {len(good)} of {len(mine)} frames read back from the pins equal "
                "the expected packet, checksum included",
            )
        )
    out += [
        "",
        "| Rate | What | Nominal (ns) | Shortest (ns) | Longest (ns) | Largest deviation | |",
    ]
    out.append("|---|---|---:|---:|---:|---:|---|")
    parts = {"bit_period": 1.0, "high_zero": 0.375, "high_one": 0.75}
    names = {
        "bit_period": "bit period",
        "high_zero": "high time of a 0",
        "high_one": "high time of a 1",
    }
    for run in kind_lines(lines, "DSHOT timing"):
        to_ns = 1e9 / clock_hz[run["rate_kbit"]]
        for part, share in parts.items():
            nominal = share * 1e6 / int(run["rate_kbit"])
            low = int(run[f"{part}_min"]) * to_ns
            high = int(run[f"{part}_max"]) * to_ns
            worst = max(abs(low - nominal), abs(high - nominal)) / nominal
            verdict = "PASS" if worst <= DSHOT_TOLERANCE else "FAIL"
            out.append(
                f"| DShot{run['rate_kbit']} | {names[part]} | {nominal:.0f} | {low:.0f} | {high:.0f} | "
                f"{worst:.1%} | {verdict} |"
            )
    out += [
        "",
        f"PASS means within {DSHOT_TOLERANCE:.0%} of nominal, which is this report's own limit. "
        "The recorder's resolution is 15 generator clocks (21 ns).",
        "",
        "| Rate | What | Samples | min | mean | p50 | p99 | p99.9 | max |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for run in kind_lines(lines, "DSHOT push"):
        out.append(
            dist_row(f"DShot{run['rate_kbit']} | cork, 4 writes, push: processor time (us)", run)
        )
    names = {
        "prepare": "generator: packets taken to first edge (us)",
        "frame": "frame on the pins (us)",
    }
    for run in kind_lines(lines, "DSHOT generator"):
        to_us = 1e6 / clock_hz[run["rate_kbit"]]
        out.append(
            dist_row(
                f"DShot{run['rate_kbit']} | {names[run['what']]}",
                run,
                lambda clocks, to_us=to_us: f"{int(clocks) * to_us:.2f}",
            )
        )
    out += [
        "",
        resolution_note(kind_lines(lines, "DSHOT push"))
        + " The generator rows are in generator clocks (1.43 ns), with bins of 8 and 100 clocks.",
    ]
    for run in kind_lines(lines, "DSHOT frames"):
        out += [
            "",
            check(
                run["skipped"] == "0" and int(run["ended"]) >= int(run["sent"]) - 1,
                f"DShot{run['rate_kbit']} at 1 kHz: {run['sent']} frames sent, {run['ended']} "
                f"reported as ended by the generator, {run['waited']} waited for the frame "
                f"before, {run['skipped']} not sent",
            ),
        ]
    out += [
        "",
        "Commands that come while the frame before is still on the pins (four writes without "
        "cork; two pushes one right after the other), read back from one motor's pin:",
        "",
    ]
    cases = kind_lines(lines, "DSHOT no_loss")
    for run in cases:
        out.append(
            check(
                run["ok"] == "1",
                f"DShot{run['rate_kbit']} `{run['case']}`: {run['sent']} frames sent of "
                f"{run['frames_wanted']} commands, {run['waited']} waited for the frame "
                f"before, {run['skipped']} not sent; {run['frames_recorded']} frames on the "
                f"pin of motor {run['motor']}, the last `{run['last_decoded']}` (expected "
                f"`{run['last_expected']}`)",
            )
        )
    if not cases:
        out.append(check(False, "the test of early commands did not run"))
    return out


def drivers(lines: list[str]) -> list[str]:
    return spi_tables(lines) + probe_section(lines) + dshot_section(lines)


def vehicle(lines: list[str], out_dir: Path, from_board: bool) -> list[str]:
    flight = loop_lines(lines, "flight")
    out = []
    if flight:
        elapsed = int(flight[0]["elapsed_us"]) / 1e6
        simulated = int(flight[0]["simulated_us"]) / 1e6
        out += [
            f"The flight of {simulated:.1f} s ({flight[0]['frames']} loops) took {elapsed:.1f} s: "
            f"{elapsed / simulated - 1:+.2%} against real time.",
            "",
        ]
    ekf_reference = out_dir.parents[1] / "ekf3-rvfplib" / "twin.log"
    out.append(state_check(lines, ekf_reference, "the ekf3 benchmark's emulator run"))
    if from_board:
        out.append(state_check(lines, out_dir / "twin.log", "this test's emulator run"))
        out.append(motor_check(lines, out_dir / "twin.log"))
    out.append("")
    return (
        out
        + loop_tables(lines)
        + rate_tables(lines)
        + dshot_latency_tables(lines)
        + thread_table(lines)
    )


def timer_rate(board_log: Path) -> str:
    return bench_report.nominal_rate_note(bench_report.parse_board(board_log), NOMINAL_TIMER_HZ)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("--log", default="board.log", help="board.log (default) or twin.log")
    args = parser.parse_args()

    log = args.out_dir / args.log
    lines = test_lines(log)
    print(f"# AP_HAL_Baochip test `{args.out_dir.name}`, from {args.log}")
    print()
    if args.log == "board.log":
        print(timer_rate(log))
        print()
    problems = [line for line in lines if line.startswith(("PORT", "ERROR"))]
    for line in problems:
        print(f"PROBLEM: {line}")
    if not any(line == "HALTEST end" for line in lines):
        print("PROBLEM: the log has no `HALTEST end` line; the test did not finish.")
    if args.out_dir.name == "selftest":
        print("\n".join(selftest(lines, args.log == "twin.log")))
    elif args.out_dir.name == "drivers":
        print("\n".join(drivers(lines)))
    else:
        print("\n".join(vehicle(lines, args.out_dir, args.log == "board.log")))


if __name__ == "__main__":
    main()
