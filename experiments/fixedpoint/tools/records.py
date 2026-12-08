#!/usr/bin/env python3
"""Pack the record lines of a capture run into a stand-alone harness's input.

    records.py <capture.log> <records.bin> [<prefix> <words>]

Each line starting with <prefix> (default CAP) holds one record of <words> 32-bit
words in hex (default 1192: the covariance-prediction records of src/fxp_hook.cpp;
the magnetometer-fusion records of src/fxm_hook.cpp are MAG, 1202). They are
written little-endian, one after another.
"""

import struct
import sys
from pathlib import Path


def main() -> None:
    if len(sys.argv) not in (3, 5):
        sys.exit(__doc__)
    log = Path(sys.argv[1])
    prefix, words_per_record = (
        (sys.argv[3], int(sys.argv[4])) if len(sys.argv) == 5 else ("CAP", 1192)
    )
    start = prefix + " "
    out = bytearray()
    records = 0
    for line in log.read_text(errors="replace").splitlines():
        if not line.startswith(start):
            continue
        payload = line[len(start) :].strip()
        if len(payload) != words_per_record * 8:
            sys.exit(f"error: {log}: {prefix} line with {len(payload)} hex digits")
        words = [int(payload[i : i + 8], 16) for i in range(0, len(payload), 8)]
        out += struct.pack(f"<{words_per_record}I", *words)
        records += 1
    if records == 0:
        sys.exit(f"error: {log} has no {prefix} lines")
    Path(sys.argv[2]).write_bytes(bytes(out))
    print(f"{records} records, {len(out)} bytes")


if __name__ == "__main__":
    main()
