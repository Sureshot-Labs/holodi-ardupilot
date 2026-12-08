#!/usr/bin/env python3
"""List the feature macros that a whole-vehicle build sets, as Markdown.

    features.py <ardupilot> <copter/hwdef.h> <hwdef_minimize.h> <minimize: 0|1>

Three sources: the board's hwdef.h, ArduPilot's minimize_*.inc files (as
build.sh turned them into hwdef_minimize.h), and the defaults in ArduPilot's
headers that depend on HAL_PROGRAM_SIZE_LIMIT_KB.
"""

import re
import sys
from pathlib import Path

DEFINE = re.compile(r"^#define\s+(\w+)\s+(.+?)\s*$")
SIZE_DEFAULT = re.compile(r"^\s*#\s*define\s+(\w+)\s+(.*HAL_PROGRAM_SIZE_LIMIT_KB.*?)\s*$")


def defines(path: Path) -> list[tuple[str, str]]:
    found = []
    for line in path.read_text().splitlines():
        match = DEFINE.match(line)
        if match and "(" not in match.group(1):
            found.append((match.group(1), match.group(2)))
    return found


def size_defaults(ardupilot: Path) -> list[tuple[str, str, str]]:
    found = []
    for root in (ardupilot / "libraries", ardupilot / "ArduCopter"):
        for path in sorted(root.rglob("*.h")):
            relative = path.relative_to(ardupilot)
            if relative.parts[1].startswith("AP_HAL_") or "examples" in relative.parts:
                continue
            for line in path.read_text(errors="replace").splitlines():
                match = SIZE_DEFAULT.match(line)
                if match and match.group(1) != "HAL_PROGRAM_SIZE_LIMIT_KB":
                    found.append((match.group(1), match.group(2), str(relative)))
    return found


def main() -> None:
    if len(sys.argv) != 5:
        sys.exit(__doc__)
    ardupilot, hwdef, minimized = (Path(arg) for arg in sys.argv[1:4])
    minimize = sys.argv[4] == "1"

    out = ["# Feature macros of this build", ""]
    out += [
        "## Set by the board (`ap_hal_baochip/copter/hwdef.h`), in both feature sets",
        "",
        "| Macro | Value |",
        "|---|---|",
    ]
    skip = ("HAL_PROGRAM_SIZE_LIMIT_KB", "HAL_INS_PROBE_LIST", "HAL_BARO_PROBE_LIST")
    for name, value in defines(hwdef):
        if name not in skip and not value.endswith("\\"):
            out.append(f"| `{name}` | `{value}` |")
    out.append("")
    if not minimize:
        out += [
            "`HAL_PROGRAM_SIZE_LIMIT_KB` is 2048 and nothing else is switched off: every "
            "other feature has ArduPilot's default for a 2 MiB board.",
            "",
        ]
        print("\n".join(out))
        return

    listed = defines(minimized)
    off = [(name, value) for name, value in listed if value == "0"]
    other = [(name, value) for name, value in listed if value != "0"]
    out += [
        "## Turned off by ArduPilot's `minimize_common.inc` and `minimize_fpv_osd.inc`",
        "",
        ", ".join(f"`{name}`" for name, _ in off),
        "",
        "Set to something else by the same files (mostly a reduced set of drivers switched "
        "back on after `..._BACKEND_DEFAULT_ENABLED 0`):",
        "",
        "| Macro | Value |",
        "|---|---|",
    ]
    out += [f"| `{name}` | `{value}` |" for name, value in other]
    out += [
        "",
        "## Defaults that follow from `HAL_PROGRAM_SIZE_LIMIT_KB 1024`",
        "",
        "ArduPilot's headers derive these from the program size limit when the board does "
        "not set them. With 1024, a plain `> 1024` or `>= 2048` test is 0.",
        "",
        "| Macro | Default | Header |",
        "|---|---|---|",
    ]
    explicit = {name for name, _ in listed} | {name for name, _ in defines(hwdef)}
    for name, expression, header in size_defaults(ardupilot):
        note = " (set explicitly above)" if name in explicit else ""
        out.append(f"| `{name}`{note} | `{expression}` | `{header}` |")
    out.append("")
    print("\n".join(out))


if __name__ == "__main__":
    main()
