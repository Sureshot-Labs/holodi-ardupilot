# /// script
# requires-python = ">=3.13"
# dependencies = ["pyserial==3.5"]
# ///
"""Send `fcbench` to a Dabao running the benchmark image and save its output.

Every line is stored as `<seconds>\\t<text>`, with the host's monotonic clock
read when the line arrived.

The board times the benchmarks in ticks of its TIMER0 and relates those ticks
to its RTC counter, whose rate is neither documented nor stable. So this
script measures that rate against the computer's clock, once before and once
after the run, and stores it as `HOSTCAL rtc_hz=<rate>` lines for report.py.
"""

import argparse
import glob
import re
import sys
import time
from pathlib import Path

import serial

DONE_MARKER = "FCBENCH done"
RTC_COUNTER_ADDRESS = "40061000"
PEEK_REPLY = re.compile(rb"40061000: ([0-9a-f]{8})")


def find_port() -> str:
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if len(ports) != 1:
        found = ", ".join(ports) or "none"
        sys.exit(f"error: expected exactly one /dev/cu.usbmodem* port, found: {found}. Use --port.")
    return ports[0]


def capture(
    port: serial.Serial, command: str, silence_s: float
) -> tuple[list[tuple[float, str]], str]:
    """Returns the lines and why the capture ended early ("" = complete)."""
    port.reset_input_buffer()
    port.write(command.encode() + b"\r")
    lines: list[tuple[float, str]] = []
    pending = b""
    last_data = time.monotonic()
    while True:
        try:
            chunk = port.read(4096)
        except serial.SerialException:
            # The moment the port went away, for runs that time a reset.
            lines.append((time.monotonic(), "HOST disconnected"))
            return lines, "the board disconnected (it reset itself)"
        now = time.monotonic()
        if not chunk:
            if now - last_data > silence_s:
                return lines, f"no output for {silence_s:.0f} s"
            continue
        last_data = now
        pending += chunk
        while b"\n" in pending:
            raw, pending = pending.split(b"\n", 1)
            text = raw.decode("ascii", errors="replace").rstrip("\r")
            lines.append((now, text))
            print(text)
            if text.startswith(DONE_MARKER):
                return lines, ""


def read_rtc_counter(port: serial.Serial) -> tuple[float, int]:
    """Returns the RTC counter and the host time at which the reply arrived."""
    port.reset_input_buffer()
    port.write(f"peek {RTC_COUNTER_ADDRESS} 1\r".encode())
    reply = b""
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        reply += port.read(256)
        match = PEEK_REPLY.search(reply)
        if match:
            return time.monotonic(), int(match.group(1), 16)
    sys.exit(f"error: no reply to peek {RTC_COUNTER_ADDRESS}; got {reply!r}")


def measure_rtc_rate(port: serial.Serial, seconds: float) -> tuple[float, str]:
    """Measures the RTC counter rate over `seconds`; returns a log line for it."""
    start_time, start_count = read_rtc_counter(port)
    time.sleep(seconds)
    end_time, end_count = read_rtc_counter(port)
    elapsed = end_time - start_time
    rate = ((end_count - start_count) & 0xFFFFFFFF) / elapsed
    line = f"HOSTCAL rtc_hz={rate:.3f} seconds={elapsed:.3f}"
    print(line)
    return end_time, line


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="serial device (default: the only /dev/cu.usbmodem*)")
    parser.add_argument("--out", type=Path, required=True, help="log file to write")
    parser.add_argument("--command", default="fcbench", help="REPL command to send")
    parser.add_argument("--silence", type=float, default=60.0, help="give up after this many s")
    parser.add_argument(
        "--rtc-seconds",
        type=float,
        default=10.0,
        help="length of each of the two RTC rate measurements",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=115_200,
        help="ignored by the USB console; use 1000000 for the PB13/PB14 UART",
    )
    args = parser.parse_args()

    device = args.port or find_port()
    # A short read timeout keeps arrival times close to when the bytes came in.
    problem = ""
    try:
        with serial.Serial(device, baudrate=args.baud, timeout=0.002) as port:
            lines = [measure_rtc_rate(port, args.rtc_seconds)]
            run, problem = capture(port, args.command, args.silence)
            lines += run
            if not problem:
                lines.append(measure_rtc_rate(port, args.rtc_seconds))
    except serial.SerialException:
        problem = problem or "the board disconnected (it reset itself)"
    # What arrived is worth keeping also when the run did not finish.
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text("".join(f"{stamp:.6f}\t{text}\n" for stamp, text in lines))
    print(f"saved {len(lines)} lines to {args.out}", file=sys.stderr)
    if problem:
        sys.exit(f"error: {problem}; {len(lines)} lines received")


if __name__ == "__main__":
    main()
