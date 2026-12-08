#!/usr/bin/env python3
"""Write a parameter defaults file into a linked ArduPilot image, in place.

Does what ArduPilot's Tools/scripts/apj_tool.py --set-file does to an .apj:
finds AP_Param's param_defaults_data by its magic and fills in the text and
its length. Works on any file that holds the structure byte for byte (ELF,
raw binary).

    embed_defaults.py <defaults.parm> <image>...
"""

import struct
import sys
from pathlib import Path

MAGIC = b"PARMDEF\x00" + bytes([0x55, 0x37, 0xF4, 0xA0, 0x38, 0x5D, 0x48, 0x5B])


def defaults_text(path: Path) -> bytes:
    """Return the file without comments and blank lines."""
    lines = []
    for line in path.read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if line:
            lines.append(line)
    return ("\n".join(lines) + "\n").encode("ascii")


def embed(image: Path, text: bytes) -> None:
    data = bytearray(image.read_bytes())
    offset = data.find(MAGIC)
    if offset < 0:
        sys.exit(f"error: {image} has no embedded parameter area (PARMDEF magic not found)")
    if data.find(MAGIC, offset + 1) >= 0:
        sys.exit(f"error: {image} has more than one embedded parameter area")
    (max_length,) = struct.unpack_from("<H", data, offset + 16)
    if len(text) > max_length:
        sys.exit(f"error: defaults are {len(text)} bytes, the image has room for {max_length}")
    struct.pack_into("<H", data, offset + 18, len(text))
    data[offset + 20 : offset + 20 + len(text)] = text
    image.write_bytes(data)


def main() -> None:
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    text = defaults_text(Path(sys.argv[1]))
    for image in sys.argv[2:]:
        embed(Path(image), text)


if __name__ == "__main__":
    main()
