"""Wrap a binary in UF2 blocks for boot1's UF2 drive.

    python3 uf2.py <input.bin> <address> <output.uf2>

Same block layout as the UF2 files of the xous-core build: 256 payload bytes
per block, family 0xa7d76373. boot1 writes each block to the RRAM address it
names; anything from the bare-metal slot to the end of storage is accepted.
"""

import argparse
import struct
from pathlib import Path

MAGIC_START = (0x0A324655, 0x9E5D5157)
MAGIC_END = 0x0AB16F30
FLAG_FAMILY_ID_PRESENT = 0x2000
FAMILY_BAOCHIP = 0xA7D76373
PAYLOAD = 256


def to_uf2(data: bytes, address: int) -> bytes:
    count = (len(data) + PAYLOAD - 1) // PAYLOAD
    blocks = []
    for number in range(count):
        chunk = data[number * PAYLOAD : (number + 1) * PAYLOAD].ljust(PAYLOAD, b"\xff")
        header = struct.pack(
            "<8I",
            *MAGIC_START,
            FLAG_FAMILY_ID_PRESENT,
            address + number * PAYLOAD,
            PAYLOAD,
            number,
            count,
            FAMILY_BAOCHIP,
        )
        blocks.append(header + chunk.ljust(476, b"\x00") + struct.pack("<I", MAGIC_END))
    return b"".join(blocks)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("address", type=lambda text: int(text, 0))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_bytes(to_uf2(args.input.read_bytes(), args.address))


if __name__ == "__main__":
    main()
