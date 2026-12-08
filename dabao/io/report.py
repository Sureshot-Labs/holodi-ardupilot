"""Turn the board log of `fcbench io` (dabao/io/iobench.rs) into tables.

    python3 report.py <out-dir>      # reads <out-dir>/board.log

The board prints TIMER0 ticks (one CPU clock cycle each) and BIO clock cycles.
The tick rate comes from the board's calibration against its RTC counter and
the host's measurement of that counter's rate (HOSTCAL lines of capture.py),
exactly as in dabao/host/report.py.
"""

import argparse
import re
import sys
from pathlib import Path

FIELD = re.compile(r"(\w+)=(\S+)")
MAX_CALIBRATION_SPREAD = 0.01
QUANTA_PER_BIT = 8
# Share of the bit period that the line is high (DShot specification).
DSHOT_HIGH_SHARE = {"0": 0.375, "1": 0.75}
EDGES_PER_FRAME = 32


def fields(line: str) -> dict[str, str]:
    return dict(FIELD.findall(line))


def read_lines(path: Path) -> list[str]:
    lines = []
    for raw in path.read_text().splitlines():
        _, tab, text = raw.partition("\t")
        lines.append(text if tab else raw)
    return lines


def tick_rate(lines: list[str]) -> float:
    """TIMER0 ticks per second, from each board calibration and the host's RTC rate."""
    calibrations = []
    rtc_rates = []
    for line in lines:
        values = fields(line)
        if line.startswith("FCBENCH cal end"):
            calibrations.append(int(values["ticks"]) / int(values["rtc_counts"]))
        elif line.startswith("HOSTCAL"):
            rtc_rates.append(float(values["rtc_hz"]))
    if not calibrations or len(calibrations) != len(rtc_rates):
        sys.exit(
            f"error: {len(calibrations)} board calibrations and {len(rtc_rates)} HOSTCAL lines; "
            "capture with dabao/host/capture.py or pass --tick-hz"
        )
    rates = [ticks * rtc_hz for ticks, rtc_hz in zip(calibrations, rtc_rates, strict=True)]
    mean = sum(rates) / len(rates)
    if (max(rates) - min(rates)) / mean > MAX_CALIBRATION_SPREAD:
        sys.exit(f"error: the calibrations differ by more than {MAX_CALIBRATION_SPREAD:.0%}")
    return mean


def select(lines: list[str], tag: str) -> list[dict[str, str]]:
    return [fields(line) for line in lines if line.startswith(f"IOBENCH {tag} ")]


def interrupts(lines: list[str], tick_hz: float) -> None:
    def microseconds(ticks: str) -> str:
        return f"{int(ticks) / tick_hz * 1e6:.2f}"

    print("\n## Timer interrupt: time from expiry to the start of the Rust handler\n")
    print(
        "| Rate | Main loop | Interrupts | Min (us) | Mean (us) | Median (us) | p99 (us) "
        "| p99.9 (us) | Max (us) | Other interrupts |"
    )
    print("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|")
    for row in select(lines, "irq"):
        # Percentiles are upper edges of 4-tick histogram bins; none can exceed the maximum.
        for key in ("lat_p50", "lat_p99", "lat_p999"):
            row[key] = str(min(int(row[key]), int(row["lat_max"])))
        cells = [microseconds(row[key]) for key in ("lat_min", "lat_mean", "lat_p50")]
        cells += [microseconds(row[key]) for key in ("lat_p99", "lat_p999", "lat_max")]
        print(
            f"| {row['rate_hz']} Hz | {row['load']} | {row['count']} | "
            + " | ".join(cells)
            + f" | {row['foreign']} |"
        )
        if int(row["over_range"]) > 0:
            print(f"\n{row['over_range']} interrupts were beyond the histogram's range.\n")

    costs = select(lines, "irq_cost")
    if costs:
        print("\n## Timer interrupt: CPU time taken from the interrupted loop\n")
        print("| Rate | Interrupts | Per interrupt (us) | Longest single pause (us) | CPU share |")
        print("|---|---:|---:|---:|---:|")
    for row in costs:
        count = int(row["interrupts"])
        stolen = int(row["stolen_ticks"]) / count
        share = stolen * int(row["rate_hz"]) / tick_hz
        print(
            f"| {row['rate_hz']} Hz | {count} | {stolen / tick_hz * 1e6:.2f} | "
            f"{microseconds(row['gap_max'])} | {share:.2%} |"
        )
    for row in select(lines, "irq_load"):
        if "error" in row:
            print(f"\nLoad run at {row['rate_hz']} Hz failed: {row['error']}")


def decode_frame(edges: list[tuple[int, str]]) -> tuple[list[int], list[int], str]:
    """High times, bit periods and the bit string of one recorded frame."""
    highs = []
    periods = []
    for i in range(0, len(edges) - 1, 2):
        highs.append(edges[i + 1][0] - edges[i][0])
        if i + 2 < len(edges):
            periods.append(edges[i + 2][0] - edges[i][0])
    threshold = (min(highs) + max(highs)) / 2
    bits = "".join("1" if high > threshold else "0" for high in highs)
    return highs, periods, bits


def dshot(lines: list[str], tick_hz: float) -> None:
    clock = select(lines, "bio_clock")
    if not clock or "error" in clock[0]:
        print("\n## DShot from BIO\n\nThe recorder core did not answer; no waveform data.")
        return
    bio_hz = int(clock[0]["clocks"]) / int(clock[0]["ticks"]) * tick_hz
    print("\n## DShot from BIO: waveform seen by a second BIO core\n")
    print(f"BIO clock, measured against TIMER0: {bio_hz / 1e6:.2f} MHz.\n")
    print(
        "| Rate | Motor | Packet read back | Bit period (ns) | High time of a 0 (ns) "
        "| High time of a 1 (ns) | Frame (us) |"
    )
    print("|---|---:|---|---:|---:|---:|---:|")

    def span(values: list[int]) -> str:
        low, high = min(values) / bio_hz * 1e9, max(values) / bio_hz * 1e9
        return f"{low:.0f} to {high:.0f}"

    for row in select(lines, "dshot_wave"):
        edges = [(int(item[:-1]), item[-1]) for item in row["edges"].strip(",").split(",") if item]
        if len(edges) != EDGES_PER_FRAME or edges[0][1] != "h":
            print(f"| DShot{row['rate_kbit']} | {row['motor']} | only {len(edges)} edges | | | | |")
            continue
        highs, periods, bits = decode_frame(edges)
        verdict = "matches" if int(bits, 2) == int(row["packet"], 16) else f"DIFFERS ({bits})"
        zeros = [high for high, bit in zip(highs, bits, strict=True) if bit == "0"]
        ones = [high for high, bit in zip(highs, bits, strict=True) if bit == "1"]
        print(
            f"| DShot{row['rate_kbit']} | {row['motor']} | {verdict} | {span(periods)} | "
            f"{span(zeros) if zeros else '-'} | {span(ones) if ones else '-'} | "
            f"{int(row['frame_clocks']) / bio_hz * 1e6:.2f} |"
        )
    for rate in sorted({row["rate_kbit"] for row in select(lines, "dshot_wave")}):
        bit_ns = 1e9 / (int(rate) * 1000)
        print(
            f"\nDShot{rate} nominal: bit {bit_ns:.0f} ns, 0 high {bit_ns * DSHOT_HIGH_SHARE['0']:.0f} ns, "
            f"1 high {bit_ns * DSHOT_HIGH_SHARE['1']:.0f} ns."
        )

    print("\n## DShot from BIO: cost on the main CPU\n")
    print(
        "| Rate | Loop | Frames | CPU per frame, mean (us) | CPU per frame, max (us) "
        "| Frame length (us) | Frames without end mark |"
    )
    print("|---|---|---:|---:|---:|---:|---:|")
    for row in select(lines, "dshot_loop"):
        low = int(row["frame_clocks_min"]) / bio_hz * 1e6
        high = int(row["frame_clocks_max"]) / bio_hz * 1e6
        print(
            f"| DShot{row['rate_kbit']} | {row['loop_hz']} Hz | {row['frames']} | "
            f"{int(row['cpu_mean']) / tick_hz * 1e6:.2f} | {int(row['cpu_max']) / tick_hz * 1e6:.2f} | "
            f"{low:.2f} to {high:.2f} | {row['missing']} |"
        )


def spi(lines: list[str], tick_hz: float) -> None:
    times = select(lines, "spi_time")
    if not times:
        return
    perclk = int(select(lines, "spi")[0]["perclk_hz"])
    print("\n## SPI (SPIM2, mode 3, MISO floating)\n")
    print(f"Peripheral clock reported by the clock setup: {perclk / 1e6:.2f} MHz.\n")
    print(
        "| Divider | Clock by formula (MHz) | Bytes | CPU to start (us) | Until finished (us) "
        "| Slowest (us) | Copy out (us) | Bytes/s if back to back |"
    )
    print("|---:|---:|---:|---:|---:|---:|---:|---:|")
    by_divider: dict[str, dict[int, dict[str, str]]] = {}
    for row in times:
        if "error" in row:
            print(f"| {row['divider']} | | {row.get('bytes', '')} | {row['error']} | | | | |")
            continue
        by_divider.setdefault(row["divider"], {})[int(row["bytes"])] = row
        divider = int(row["divider"])
        formula = perclk / (2 * divider) if divider else perclk
        total = int(row["total_mean"]) / tick_hz
        print(
            f"| {divider} | {formula / 1e6:.2f} | {row['bytes']} | "
            f"{int(row['queue_mean']) / tick_hz * 1e6:.2f} | {total * 1e6:.2f} | "
            f"{int(row['total_max']) / tick_hz * 1e6:.2f} | "
            f"{int(row['copy_mean']) / tick_hz * 1e6:.2f} | {int(row['bytes']) / total:,.0f} |"
        )

    print("\n### Bit rate on the wire, from the extra time of longer transfers\n")
    print(
        "| Divider | Clock by formula (MHz) | Time per extra byte (ns) | Effective bit rate (MHz) |"
    )
    print("|---:|---:|---:|---:|")
    for divider, rows in by_divider.items():
        lengths = sorted(rows)
        if len(lengths) < 2:
            continue
        short, long = lengths[-2], lengths[-1]
        ticks = int(rows[long]["total_mean"]) - int(rows[short]["total_mean"])
        per_byte = ticks / (long - short) / tick_hz
        formula = perclk / (2 * int(divider)) if int(divider) else perclk
        print(
            f"| {divider} | {formula / 1e6:.2f} | {per_byte * 1e9:.1f} | {8 / per_byte / 1e6:.2f} |"
        )

    print("\n### Pins read back through the GPIO input register\n")
    print("| Divider | Bytes | Chip select low (us) | Clock edges seen | Clock edges expected |")
    print("|---:|---:|---:|---:|---:|")
    for row in select(lines, "spi_wire"):
        poll = int(row["poll_ticks"]) / int(row["polls"]) / tick_hz
        print(
            f"| {row['divider']} | {row['bytes']} | {int(row['select_low_polls']) * poll * 1e6:.2f} | "
            f"{row['clock_edges']} | {row['clock_edges_wanted']} |"
        )
        last_poll = poll
    print(f"\nOne read of the GPIO input register takes {last_poll * 1e9:.0f} ns, loop included;")
    print("clock edges closer together than that are missed.")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out_dir", type=Path)
    parser.add_argument("--tick-hz", type=float, help="TIMER0 rate when the log has no HOSTCAL")
    args = parser.parse_args()

    lines = read_lines(args.out_dir / "board.log")
    tick_hz = args.tick_hz or tick_rate(lines)
    print(f"timer rate used: {tick_hz / 1e6:.3f} MHz (one tick is one CPU clock cycle)")
    for line in lines:
        if line.startswith("IOBENCH") and "error=" in line:
            print(f"board reported: {line}")
    interrupts(lines, tick_hz)
    dshot(lines, tick_hz)
    spi(lines, tick_hz)


if __name__ == "__main__":
    main()
