# /// script
# requires-python = ">=3.13"
# dependencies = ["pyserial==3.5"]
# ///
"""Send commands to a Baochip serial console and print what it answers.

    uv run console.py <port> <command> [<command> ...]

Works with boot1's console (UF2 mode) and with the bare-metal image's REPL.
A command that resets the board ends the connection; that is not an error.
"""

import argparse
import time

import serial


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("commands", nargs="+")
    parser.add_argument("--wait", type=float, default=2.0, help="seconds to listen per command")
    args = parser.parse_args()

    with serial.Serial(args.port, 115_200, timeout=0.2) as port:
        for command in args.commands:
            port.write(command.encode() + b"\r")
            reply = b""
            deadline = time.monotonic() + args.wait
            try:
                while time.monotonic() < deadline:
                    reply += port.read(4096)
            except serial.SerialException:
                print(f"(the board disconnected after {command!r})")
                return
            finally:
                print(reply.decode("ascii", errors="replace"))


if __name__ == "__main__":
    main()
