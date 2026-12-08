#!/usr/bin/env python3
"""Size of a linked ArduCopter blob, from the linker's map file.

    size_report.py <blob.map> <blob.bin> [--title NAME]

Prints Markdown: the output sections, and what each library and each object
file contributes to them. Only sections that the linker kept are counted
(the link uses --gc-sections).
"""

import argparse
import re
from collections import defaultdict
from pathlib import Path

# Memory of a Baochip-1x as this project uses it (see dabao/README.md and
# third_party/xous-core/libs/bao1x-api/src/offsets/common.rs).
RRAM_START = 0x6000_0000
RRAM_BYTES = 0x40_0000
RRAM_STORAGE_END = RRAM_START + 0x3D_A000
BAREMETAL_START = 0x6006_0000
BLOB_START = 0x600A_0000
RAM_BYTES = 0x20_0000

OUTPUT_SECTION = re.compile(r"^(\.[\w.]+)\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)")
OUTPUT_SECTION_NAME = re.compile(r"^(\.[\w.]+)$")
INPUT_SECTION = re.compile(r"^ (\S+)\s+0x([0-9a-f]+)\s+0x([0-9a-f]+) (\S.*)$")
INPUT_NAME_ONLY = re.compile(r"^ (\S+)$")
CONTINUATION = re.compile(r"^\s+0x([0-9a-f]+)\s+0x([0-9a-f]+) (\S.*)$")
FILL = re.compile(r"^ \*fill\*\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)")

KINDS = ("text", "rodata", "data", "bss")


def kind_of(output_section: str) -> str | None:
    """Which column an output section counts in; None for debug information."""
    if output_section == ".text":
        return "text"
    if output_section in (".data", ".sdata"):
        return "data"
    if output_section in (".bss", ".sbss"):
        return "bss"
    if output_section.startswith((".debug", ".comment", ".riscv", ".twin")):
        return None
    return "rodata"


# Sections whose contents the linker merges across files: identical strings
# and identical constants are kept once. In the map the first input of such a
# section carries the merged size of all of them, and the others are listed
# with the size they had before merging at an address that does not advance.
MERGED_STRINGS = re.compile(r"^\.s?rodata(\..*)?\.str\d+\.\d+$")
MERGED_CONSTANTS = re.compile(r"^\.s?rodata(\..*)?\.cst\d+$")
STRINGS = "string literals of all files (merged by the linker)"
CONSTANTS = "numeric constants of all files (merged by the linker)"
UNATTRIBUTED = "not attributed (section size minus its inputs)"


def owner_of(path: str) -> tuple[str, str]:
    """Group (library) and object name of an input file from the map."""
    archive = re.match(r".*/lib([\w+]+)\.a\((.+)\)$", path)
    if archive:
        toolchain = {
            "c": "newlib libc",
            "m": "newlib libm",
            "gcc": "libgcc",
            "stdc++": "libstdc++",
            "gloss": "newlib libgloss",
        }
        library = archive.group(1)
        if library in toolchain:
            return toolchain[library], archive.group(2)
        return library, f"{library}/{archive.group(2)}"
    name = Path(path).name
    parent = Path(path).parent.name
    if "/ap-obj/" in path:
        return parent, f"{parent}/{name}"
    if parent == "rtos":
        group = "AP_HAL_Baochip port" if name == "baochip_port.o" else "FreeRTOS kernel"
        return group, name
    if name.startswith("softfloat_"):
        return "RVfplib (soft float)", name
    if name.startswith("AP_HAL_Baochip_"):
        return "AP_HAL_Baochip", name
    if name.startswith(("copter_", "common_scenario")):
        return "test only: simulated world, ground station, bench", name
    if name.startswith("AP_HAL_Empty_"):
        return "AP_HAL_Empty", name
    if name.startswith(("AP_HAL_", "utility_")):
        return "AP_HAL", name
    return "blob start-up and console", name


def attribute(
    inputs: list[tuple[str, int, int, str]],
    span: tuple[int, int],
    kind: str,
    sizes: dict[tuple[str, str, str], int],
) -> None:
    """Adds the inputs of one output section, which spans `span`, to `sizes`.

    `inputs` are (section name, address, size, file) in the map's order. A
    merged section counts with the bytes up to the next input, which is the
    merged size for the first of its kind and nothing for the others.
    """
    start, end = span
    accounted = 0
    for index, (name, address, size, path) in enumerate(inputs):
        following = inputs[index + 1][1] if index + 1 < len(inputs) else end
        if MERGED_STRINGS.match(name):
            group = obj = STRINGS
            size = min(size, max(following - address, 0))
        elif MERGED_CONSTANTS.match(name):
            group = obj = CONSTANTS
            size = min(size, max(following - address, 0))
        elif name == "*fill*":
            group = obj = "alignment padding"
        else:
            group, obj = owner_of(path)
        sizes[(group, obj, kind)] += size
        accounted += size
    if end - start != accounted:
        sizes[(UNATTRIBUTED, UNATTRIBUTED, kind)] += end - start - accounted


def parse(map_text: str):
    """Return (output sections, bytes per (group, object, kind))."""
    lines = map_text.splitlines()
    start = next(
        i for i, line in enumerate(lines) if line.startswith("Linker script and memory map")
    )
    sections: list[tuple[str, int, int]] = []
    sizes: dict[tuple[str, str, str], int] = defaultdict(int)
    kind = None
    span = (0, 0)
    inputs: list[tuple[str, int, int, str]] = []
    pending_output = None
    pending_input = None

    def begin_output(name: str, address: int, size: int) -> None:
        nonlocal kind, span, inputs
        if kind is not None:
            attribute(inputs, span, kind, sizes)
        inputs = []
        kind = kind_of(name) if size != 0 else None
        span = (address, address + size)
        if kind is not None:
            sections.append((name, address, size))

    for line in lines[start:]:
        match = OUTPUT_SECTION.match(line)
        if match is None and pending_output is not None:
            head = re.match(r"^\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)", line)
            if head:
                begin_output(pending_output, int(head.group(1), 16), int(head.group(2), 16))
                pending_output = None
                continue
        pending_output = None
        if match:
            begin_output(match.group(1), int(match.group(2), 16), int(match.group(3), 16))
            pending_input = None
            continue
        name_only = OUTPUT_SECTION_NAME.match(line)
        if name_only:
            pending_output = name_only.group(1)
            continue
        if kind is None:
            continue
        fill = FILL.match(line)
        if fill:
            inputs.append(("*fill*", int(fill.group(1), 16), int(fill.group(2), 16), ""))
            pending_input = None
            continue
        entry = INPUT_SECTION.match(line)
        if entry is None and pending_input is not None:
            continued = CONTINUATION.match(line)
            if continued:
                inputs.append(
                    (
                        pending_input,
                        int(continued.group(1), 16),
                        int(continued.group(2), 16),
                        continued.group(3),
                    )
                )
            pending_input = None
            continue
        pending_input = None
        if entry:
            inputs.append(
                (entry.group(1), int(entry.group(2), 16), int(entry.group(3), 16), entry.group(4))
            )
        elif INPUT_NAME_ONLY.match(line):
            pending_input = line.strip()
    if kind is not None:
        attribute(inputs, span, kind, sizes)
    return sections, sizes


def kib(size: int) -> str:
    return f"{size / 1024:.1f}"


def table(title: str, rows: dict[str, dict[str, int]], limit: int) -> list[str]:
    def flash(row: dict[str, int]) -> int:
        return row["text"] + row["rodata"] + row["data"]

    ordered = sorted(rows.items(), key=lambda item: (-flash(item[1]), item[0]))
    out = [
        title,
        "",
        "| | text | rodata | data | flash (sum) | bss |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for name, row in ordered[:limit]:
        out.append(
            f"| {name} | {row['text']} | {row['rodata']} | {row['data']} | {flash(row)} "
            f"| {row['bss']} |"
        )
    if len(ordered) > limit:
        rest = {kind: sum(row[kind] for _, row in ordered[limit:]) for kind in KINDS}
        out.append(
            f"| the other {len(ordered) - limit} | {rest['text']} | {rest['rodata']} "
            f"| {rest['data']} | {flash(rest)} | {rest['bss']} |"
        )
    out.append("")
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--title", default="blob")
    args = parser.parse_args()

    sections, sizes = parse(args.map.read_text())
    totals = dict.fromkeys(KINDS, 0)
    for name, _, size in sections:
        totals[kind_of(name)] += size
    image = args.binary.stat().st_size
    flash = totals["text"] + totals["rodata"] + totals["data"]
    ram = totals["data"] + totals["bss"]
    blob_room = RRAM_STORAGE_END - BLOB_START
    standalone_room = RRAM_STORAGE_END - BAREMETAL_START

    out = [f"# Size of {args.title}", ""]
    out += [
        "Bytes, from the linker map; `--gc-sections` has removed what nothing refers to. "
        "String literals and numeric constants that the linker merges across files are "
        "counted once, at their merged size, in rows of their own: the map does not say "
        "which file a merged byte came from.",
        "",
        "| | bytes | KiB |",
        "|---|---:|---:|",
        f"| text (code) | {totals['text']} | {kib(totals['text'])} |",
        f"| rodata (constants, tables, init arrays) | {totals['rodata']} | {kib(totals['rodata'])} |",
        f"| data (initialised variables, stored in flash, copied to RAM) | {totals['data']} "
        f"| {kib(totals['data'])} |",
        f"| **flash image** (text + rodata + data) | {flash} | {kib(flash)} |",
        f"| image file as flashed (`blob.bin`) | {image} | {kib(image)} |",
        f"| bss (zeroed variables, RAM only) | {totals['bss']} | {kib(totals['bss'])} |",
        f"| **static RAM** (data + bss) | {ram} | {kib(ram)} |",
        "",
        "Against the chip:",
        "",
        "| | bytes | KiB | image uses |",
        "|---|---:|---:|---:|",
        f"| RRAM, whole | {RRAM_BYTES} | {kib(RRAM_BYTES)} | {100 * image / RRAM_BYTES:.1f}% |",
        f"| RRAM from the bare-metal slot (0x60060000) to the end of storage (0x603DA000): "
        f"what a stand-alone image can use | {standalone_room} | {kib(standalone_room)} "
        f"| {100 * image / standalone_room:.1f}% |",
        f"| RRAM from 0x600A0000 to the end of storage: where this blob sits, above the "
        f"256 KiB slot of the image that starts it | {blob_room} | {kib(blob_room)} "
        f"| {100 * image / blob_room:.1f}% |",
        f"| SRAM, whole (static RAM only; heap and stacks are in the run's report) "
        f"| {RAM_BYTES} | {kib(RAM_BYTES)} | {100 * ram / RAM_BYTES:.1f}% |",
        "",
        f"Where the image goes: it is flashed at 0x{BLOB_START:08x} and ends at "
        f"0x{BLOB_START + image:08x}. Below it lie boot0 (0x60000000), boot1 (0x60020000) and "
        f"the signed bare-metal image that starts the blob (0x60060000, linked to end below "
        f"0x6009fc00); none of them is touched. boot1 accepts UF2 blocks for addresses from "
        f"0x60060000 to 0x{RRAM_STORAGE_END:08x} (`bao1x-boot/boot1/src/platform/bao1x/usb/"
        f"handlers.rs`), and the 152 KiB above that are reserved for the chip's security "
        f"data. The region that used to hold the Xous kernel and applications is overwritten. "
        f"The linker script gives the blob all of 0x{BLOB_START:08x} to "
        f"0x{RRAM_STORAGE_END:08x} for code and 0x61100000 to 0x611e0000 (896 KiB) for data, "
        f"bss and heap, and fails the build if either overflows.",
        "",
        "Output sections:",
        "",
        "| section | address | bytes |",
        "|---|---|---:|",
    ]
    for name, address, size in sections:
        out.append(f"| `{name}` | 0x{address:08x} | {size} |")
    out.append("")

    by_group: dict[str, dict[str, int]] = defaultdict(lambda: dict.fromkeys(KINDS, 0))
    by_object: dict[str, dict[str, int]] = defaultdict(lambda: dict.fromkeys(KINDS, 0))
    for (group, obj, kind), size in sizes.items():
        by_group[group][kind] += size
        by_object[obj if group == obj else f"{obj} ({group})"][kind] += size
    out += table("## By library", by_group, 60)
    out += table("## Largest object files", by_object, 40)
    print("\n".join(out))


if __name__ == "__main__":
    main()
