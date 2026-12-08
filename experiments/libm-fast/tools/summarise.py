"""Summarise the logs of run.sh as markdown tables.

Usage: summarise.py <logs-dir>

Reads host.log and host-range.log (HOST lines of test/host_unary.c and
test/host_binary.c), resolved.log and resolved-range.log (RESOLVED lines of
tools/resolve.py) and qemu.log (QEMU lines of test/qemu_main.c) and prints the
accuracy and instruction-count tables.
"""

import sys
from pathlib import Path


def fields(line: str) -> dict[str, str]:
    """The key=value fields of a result line."""
    return dict(item.split("=", 1) for item in line.split()[1:] if "=" in item)


def lines(path: Path, prefix: str) -> list[dict[str, str]]:
    """The fields of every line of a log that starts with the prefix."""
    if not path.exists():
        return []
    return [fields(line) for line in path.read_text().splitlines() if line.startswith(prefix)]


def accuracy(host_log: Path, resolved_log: Path) -> list[str]:
    """One row per routine: inputs, largest error, results that are not the nearest float."""
    resolved = {row["function"]: row for row in lines(resolved_log, "RESOLVED ")}
    totals: dict[str, dict[str, float]] = {}
    for row in lines(host_log, "HOST "):
        if "max_ulp" not in row:
            continue
        total = totals.setdefault(row["function"], {"inputs": 0, "max_ulp": 0.0, "wrong": 0})
        total["inputs"] += int(row.get("inputs", row.get("pairs", "0")))
        total["max_ulp"] = max(total["max_ulp"], float(row["max_ulp"]))
        total["wrong"] += int(row["not_nearest"])
    out = [
        "| Routine | inputs | largest error, ulp | not the nearest float | share |",
        "|---|---:|---:|---:|---:|",
    ]
    for function, total in totals.items():
        settled = resolved.get(function, {"not_nearest": "0", "max_ulp": "0"})
        wrong = int(total["wrong"]) + int(settled["not_nearest"])
        max_ulp = max(total["max_ulp"], float(settled["max_ulp"]))
        share = 100.0 * wrong / total["inputs"]
        inputs = int(total["inputs"])
        out.append(f"| `{function}` | {inputs:,} | {max_ulp:.4f} | {wrong:,} | {share:.4f}% |")
    return out


def instructions(logs: Path) -> list[str]:
    """One row per routine and class: instructions per call, newlib's and the replacement's."""
    out = [
        "| Routine | class | inputs | newlib: min | mean | max | new: min | mean | max "
        "| results that differ | largest difference, floats |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in lines(logs / "qemu.log", "QEMU "):
        differ = 100.0 * int(row["differ"]) / int(row["inputs"])
        out.append(
            f"| `{row['function']}` | {row['class']} | {int(row['inputs']):,} "
            f"| {row['orig_min']} | {int(row['orig_mean_x100']) / 100:.1f} | {row['orig_max']} "
            f"| {row['new_min']} | {int(row['new_mean_x100']) / 100:.1f} | {row['new_max']} "
            f"| {differ:.2f}% | {row['max_steps']} |"
        )
    return out


def main() -> None:
    """Print the tables for the logs directory given on the command line."""
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    logs = Path(sys.argv[1])
    print("## Accuracy on the host, against the exact result\n")
    print("\n".join(accuracy(logs / "host.log", logs / "resolved.log")))
    print("\n## The same for 2^-12 <= |x| < pi (asinf, acosf: |x| < 1)\n")
    print("\n".join(accuracy(logs / "host-range.log", logs / "resolved-range.log")))
    print("\n## Instructions per call in QEMU rv32, and results against newlib's\n")
    print("\n".join(instructions(logs)))


if __name__ == "__main__":
    main()
