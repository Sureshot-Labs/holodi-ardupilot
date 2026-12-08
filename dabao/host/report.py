"""Parsing of a board log (capture.py) that the report scripts share.

The calibration lines of the bare-metal image give the rate of its timer; the
reports of ardupilot_report.py, ../io, ../freertos and ../../ap_hal_baochip
turn timer ticks into time with it.
"""

import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

FIELD = re.compile(r"(\w+)=(\S+)")
# The calibration before the run and the one after it may differ by this much.
MAX_CALIBRATION_SPREAD = 0.01


def fields(line: str) -> dict[str, str]:
    return dict(FIELD.findall(line))


@dataclass
class Run:
    """One blob's output: mean per stage and the result hashes."""

    name: str = ""
    placement: str = ""
    means: dict[str, int] = field(default_factory=dict)
    hashes: dict[str, str] = field(default_factory=dict)
    pid_period_us: dict[str, int] = field(default_factory=dict)
    exit_code: int | None = None

    def add(self, line: str) -> None:
        values = fields(line)
        if line.startswith("MEAN "):
            self.means[values["name"]] = int(values["insn_mean"])
        elif line.startswith("HASH "):
            self.hashes[values["name"]] = values["fnv"]
        elif line.startswith("INFO ") and "pid_looptime_us" in values:
            self.pid_period_us[values["scenario"]] = int(values["pid_looptime_us"])


@dataclass
class Calibration:
    """TIMER0 ticks that the board counted over a number of RTC counts."""

    ticks: int
    rtc_counts: int

    @property
    def ticks_per_count(self) -> float:
        return self.ticks / self.rtc_counts


@dataclass
class Board:
    runs: dict[str, Run] = field(default_factory=dict)
    calibrations: list[Calibration] = field(default_factory=list)
    rtc_rates_hz: list[float] = field(default_factory=list)
    configured_cpu_hz: int = 0
    errors: list[str] = field(default_factory=list)


def parse_board(path: Path) -> Board:
    board = Board()
    current: Run | None = None
    for raw in path.read_text().splitlines():
        _, _, line = raw.partition("\t")
        values = fields(line)
        if line.startswith("FCBENCH start"):
            board.configured_cpu_hz = int(values["configured_cpu_hz"])
        elif line.startswith("HOSTCAL"):
            board.rtc_rates_hz.append(float(values["rtc_hz"]))
        elif line.startswith("FCBENCH cal end"):
            # The first image called the RTC counts "seconds"; they never were.
            counts = values.get("rtc_counts") or values["rtc_seconds"]
            board.calibrations.append(Calibration(int(values["ticks"]), int(counts)))
        elif line.startswith("FCBENCH begin"):
            current = Run(name=values["name"], placement=values["placement"])
            board.runs[values["slot"]] = current
        elif line.startswith("FCBENCH end") and current is not None:
            current.exit_code = int(values["rc"])
            current = None
        elif "error" in line and line.startswith(("FCBENCH", "ERROR")):
            board.errors.append(line)
        elif current is not None:
            current.add(line)
    return board


def timer_rates(board: Board) -> list[float]:
    """TIMER0 rate from each calibration of the log, in Hz; empty when they do not pair up.

    Ticks per RTC count (board) times RTC counts per second (host). The RTC
    rate drifts, so each board calibration is paired with the host
    measurement taken next to it: first with first, last with last.
    """
    if not board.calibrations or len(board.rtc_rates_hz) != len(board.calibrations):
        return []
    return [
        cal.ticks_per_count * rtc_hz
        for cal, rtc_hz in zip(board.calibrations, board.rtc_rates_hz, strict=True)
    ]


def nominal_rate_note(board: Board, nominal_hz: float) -> str:
    """For reports whose times assume the nominal rate: what the log's calibrations say."""
    rates = timer_rates(board)
    if not rates:
        return "Timer rate: no calibration in the log."
    values = " and ".join(f"{rate / 1e6:.2f}" for rate in rates)
    spread = (max(rates) - min(rates)) / nominal_hz
    worst = max(abs(rate / nominal_hz - 1) for rate in rates)
    return (
        f"Timer rate measured against the computer's clock before and after the run: {values} "
        f"MHz (they differ by {spread:.2%}; the furthest is {worst:.2%} from nominal). The "
        f"on-chip RTC counter that the calibration counts over drifts, so a single value is "
        f"good to about half a percent (dabao/README.md). The test's times assume "
        f"{nominal_hz / 1e6:.0f} MHz, the clock the image configures; a difference of this "
        f"size is the calibration's noise, not a measured error of the times."
    )


def tick_rate(board: Board) -> float:
    """Mean of timer_rates(); stops when there is none or they disagree."""
    if not board.calibrations:
        sys.exit("error: the board log has no completed calibration (FCBENCH cal end)")
    if len(board.rtc_rates_hz) != len(board.calibrations):
        sys.exit(
            f"error: {len(board.calibrations)} board calibrations but "
            f"{len(board.rtc_rates_hz)} HOSTCAL lines; capture again or pass --tick-hz"
        )
    rates = timer_rates(board)
    for rate, rtc_hz in zip(rates, board.rtc_rates_hz, strict=True):
        print(f"timer rate: {rate / 1e6:.3f} MHz (RTC counter at {rtc_hz:.1f} Hz)")
    mean = sum(rates) / len(rates)
    if (max(rates) - min(rates)) / mean > MAX_CALIBRATION_SPREAD:
        sys.exit(
            f"error: the calibrations differ by more than {MAX_CALIBRATION_SPREAD:.0%}; "
            "times below would not be trustworthy"
        )
    return mean
