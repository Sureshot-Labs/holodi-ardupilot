# /// script
# requires-python = ">=3.13"
# dependencies = ["pymavlink==2.4.50"]
# ///
"""A ground station for the QEMU twin of a live case (build.sh copter-ramwide-gcs).

The twin's UART2 is QEMU's serial port (port/twin_io_host.c, TWIN_UART_STDIO):
the vehicle's MAVLink leaves as "~U <hex>" lines between the console's lines,
and what is written to QEMU's input is what UART2 receives. This script
starts QEMU on twin-live.elf and is the other end of that wire.

    twin_gcs.py <directory of dabao/out/ap-hal>            flies the demo of copter/DEMO.md
    twin_gcs.py <directory> --serve 5760                   a TCP port for a real ground station

Without --serve it is the ground station itself: it sends what MAVProxy sends
for the commands of copter/DEMO.md (heartbeat, stream request, RC override,
mode, arm, take-off) and checks what the vehicle reports after each step. No
command is forced: the arming checks are ArduPilot's. It exits with status 1
when a check fails. Times are the vehicle's (time_boot_ms): the twin does not
run in real time.

With --serve a ground station connects to tcp:127.0.0.1:<port> and flies by
hand, e.g. `mavproxy.py --master=tcp:127.0.0.1:5760`. The twin's clock is not
the wall clock, so what is seen there is slower or faster than a board.

Run inside the pinned toolchain shell (for QEMU), from the repository root:
    nix develop -c uv run ap_hal_baochip/copter/live/twin_gcs.py \\
        dabao/out/ap-hal/copter-ramwide-gcs-fxp-fastsf-fastm-micro
Writes <directory>/twin-flight.log (the console's lines) and, without
--serve, <directory>/twin-flight.md (the steps and the report of the run).
"""

import argparse
import queue
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from pymavlink.dialects.v20 import ardupilotmega as mavlink

import live_report

QEMU = [
    "qemu-system-riscv32", "-M", "virt", "-cpu", "rv32,f=off,d=off,zfa=off", "-m", "64M",
    "-bios", "none", "-nographic", "-monitor", "none", "-serial", "stdio", "-icount", "shift=0",
]  # fmt: skip
WIRE_PREFIX = b"~U "
GCS_SYSTEM = 255
MODE_GUIDED, MODE_LOITER, MODE_LAND = 4, 5, 9
# How long the twin may take for the whole flight, on the wall clock.
WALL_LIMIT_S = 1500
# EKF_STATUS_REPORT: horizontal position (absolute) is good.
EKF_POS_HORIZ_ABS = 16


class Twin:
    """QEMU with the twin: console lines to a log, UART bytes to a queue."""

    def __init__(self, image: Path, log: Path) -> None:
        self.process = subprocess.Popen(
            [*QEMU, "-kernel", str(image)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
        )
        self.from_vehicle: queue.Queue[bytes | None] = queue.Queue()
        self.console: list[str] = []
        self._log = log.open("w")
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self) -> None:
        assert self.process.stdout is not None
        for raw in self.process.stdout:
            line = raw.rstrip(b"\r\n")
            if line.startswith(WIRE_PREFIX):
                try:
                    self.from_vehicle.put(
                        bytes.fromhex(line[len(WIRE_PREFIX) :].decode())
                    )
                except ValueError:
                    self.console.append(line.decode(errors="replace"))
                continue
            text = line.decode(errors="replace")
            self.console.append(text)
            self._log.write(text + "\n")
            self._log.flush()
        self.from_vehicle.put(None)

    def send(self, data: bytes) -> None:
        assert self.process.stdin is not None
        try:
            self.process.stdin.write(data)
            self.process.stdin.flush()
        except (BrokenPipeError, ValueError):
            pass

    def close(self) -> int:
        try:
            status = self.process.wait(timeout=30)
        except subprocess.TimeoutExpired:
            self.process.kill()
            status = self.process.wait()
        self._reader.join(timeout=5)
        self._log.close()
        return status


class Wire:
    """What pymavlink writes its messages to."""

    def __init__(self, twin: Twin) -> None:
        self.twin = twin

    def write(self, data: bytes) -> None:
        self.twin.send(bytes(data))


class CheckFailed(Exception):
    pass


@dataclass
class Vehicle:
    """The vehicle as its telemetry shows it."""

    boot_ms: int = 0
    armed: bool = False
    mode: int = -1
    relative_alt_m: float = 0.0
    lat_e7: int = 0
    lon_e7: int = 0
    speed_ms: float = 0.0
    ekf_flags: int = 0
    load_permille: int = 0
    acks: dict[int, int] = field(default_factory=dict)
    texts: list[str] = field(default_factory=list)
    # Messages received, by name.
    seen: dict[str, int] = field(default_factory=dict)


class GroundStation:
    def __init__(self, twin: Twin) -> None:
        self.twin = twin
        self.mav = mavlink.MAVLink(Wire(twin), srcSystem=GCS_SYSTEM, srcComponent=190)
        self.parser = mavlink.MAVLink(None)
        self.parser.robust_parsing = True
        self.vehicle = Vehicle()
        self.rc = [0] * 8
        self.steps: list[str] = []
        self.home: tuple[int, int] | None = None
        self.streams_wanted = False
        self._last_heartbeat_ms = -10_000
        self._last_rc_ms = -10_000
        self._deadline = time.monotonic() + WALL_LIMIT_S

    def note(self, text: str) -> None:
        line = f"{self.vehicle.boot_ms / 1000:7.1f} s  {text}"
        self.steps.append(line)
        print(line, flush=True)

    def _handle(self, message: mavlink.MAVLink_message) -> None:
        v = self.vehicle
        kind = message.get_type()
        v.seen[kind] = v.seen.get(kind, 0) + 1
        if hasattr(message, "time_boot_ms"):
            v.boot_ms = max(v.boot_ms, message.time_boot_ms)
        if kind == "HEARTBEAT" and message.get_srcSystem() != GCS_SYSTEM:
            v.armed = bool(message.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            v.mode = message.custom_mode
        elif kind == "GLOBAL_POSITION_INT":
            v.relative_alt_m = message.relative_alt / 1000
            v.lat_e7, v.lon_e7 = message.lat, message.lon
            v.speed_ms = (message.vx**2 + message.vy**2) ** 0.5 / 100
        elif kind == "EKF_STATUS_REPORT":
            v.ekf_flags = message.flags
        elif kind == "SYS_STATUS":
            v.load_permille = message.load
        elif kind == "COMMAND_ACK":
            v.acks[message.command] = message.result
        elif kind == "STATUSTEXT":
            v.texts.append(message.text)
            self.note(f"vehicle says: {message.text}")

    def _periodic(self) -> None:
        """What MAVProxy sends all the time: heartbeat 1 Hz, RC override 10 Hz.

        By the wall clock, as a ground station does. (The twin runs at about
        the wall clock's pace; a vehicle that hears no override for a second
        of its own time declares a radio failsafe.)
        """
        now = int(time.monotonic() * 1000)
        if now - self._last_heartbeat_ms >= 1000:
            self._last_heartbeat_ms = now
            self.mav.heartbeat_send(
                mavlink.MAV_TYPE_GCS,
                mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                mavlink.MAV_STATE_ACTIVE,
            )
            if self.streams_wanted:
                self.mav.request_data_stream_send(
                    1, 1, mavlink.MAV_DATA_STREAM_ALL, 4, 1
                )
        if now - self._last_rc_ms >= 100:
            self._last_rc_ms = now
            if any(self.rc):
                self.mav.rc_channels_override_send(1, 1, *self.rc)

    def pump(self) -> None:
        """Takes what arrived (waits up to 50 ms for it) and sends what is due."""
        if time.monotonic() > self._deadline:
            raise CheckFailed("the twin took too long")
        try:
            data = self.twin.from_vehicle.get(timeout=0.05)
        except queue.Empty:
            data = b""
        if data is None:
            raise CheckFailed("the twin ended")
        for message in self.parser.parse_buffer(data) or []:
            if message.get_type() != "BAD_DATA":
                self._handle(message)
        self._periodic()

    def wait(self, what: str, condition, timeout_s: float) -> None:
        """Until `condition()` holds, at most `timeout_s` of the vehicle's time."""
        start = self.vehicle.boot_ms
        while not condition():
            if self.vehicle.boot_ms - start > timeout_s * 1000:
                raise CheckFailed(f"not within {timeout_s:.0f} s: {what}")
            self.pump()
        self.note(f"ok: {what}")

    def hold(self, seconds: float) -> None:
        start = self.vehicle.boot_ms
        while self.vehicle.boot_ms - start < seconds * 1000:
            self.pump()

    def command(self, name: str, command: int, *params: float) -> None:
        """COMMAND_LONG; the vehicle must accept it."""
        padded = [*params, *([0.0] * (7 - len(params)))]
        self.vehicle.acks.pop(command, None)
        self.mav.command_long_send(1, 1, command, 0, *padded)
        self.note(f"sent: {name}")
        self.wait(f"{name} acknowledged", lambda: command in self.vehicle.acks, 5)
        if self.vehicle.acks[command] != mavlink.MAV_RESULT_ACCEPTED:
            raise CheckFailed(
                f"{name} refused, MAV_RESULT {self.vehicle.acks[command]}"
            )

    def set_mode(self, name: str, mode: int) -> None:
        self.mav.set_mode_send(1, mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)
        self.note(f"sent: mode {name}")
        self.wait(f"mode is {name}", lambda: self.vehicle.mode == mode, 5)

    def north_east_m(self) -> tuple[float, float]:
        assert self.home is not None
        north = (self.vehicle.lat_e7 - self.home[0]) * 0.0111319
        east = (self.vehicle.lon_e7 - self.home[1]) * 0.0111319 * 0.714
        return north, east


def fly(gcs: GroundStation) -> None:
    """The sequence of copter/DEMO.md."""
    v = gcs.vehicle
    gcs.wait("heartbeat from the vehicle", lambda: v.mode >= 0, 30)
    # MAVProxy's default: every stream at 4 Hz, asked again until it comes
    # (the vehicle does not listen while it starts up).
    gcs.streams_wanted = True
    gcs.wait("telemetry arrives", lambda: "GLOBAL_POSITION_INT" in v.seen, 30)
    gcs.streams_wanted = False
    gcs.rc = [1500, 1500, 1000, 1500, 1500, 1500, 1500, 1500]
    gcs.note("sent: rc all 1500, rc 3 1000 (from here on, 10 Hz)")
    gcs.wait(
        "EKF3 has a GPS position",
        lambda: v.ekf_flags & EKF_POS_HORIZ_ABS and v.lat_e7 != 0,
        90,
    )
    gcs.hold(3)
    gcs.home = (v.lat_e7, v.lon_e7)

    gcs.set_mode("GUIDED", MODE_GUIDED)
    gcs.command("arm throttle", mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
    gcs.wait("armed", lambda: v.armed, 5)
    gcs.command("takeoff 10", mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 10)
    gcs.wait("height above 9.5 m", lambda: v.relative_alt_m > 9.5, 25)

    gcs.rc[2] = 1500
    gcs.note("sent: rc 3 1500")
    gcs.hold(1)
    gcs.set_mode("LOITER", MODE_LOITER)
    gcs.hold(10)
    north, east = gcs.north_east_m()
    gcs.note(
        f"after 10 s of Loiter: height {v.relative_alt_m:.2f} m, {north:.2f} m north, {east:.2f} m east"
    )
    if abs(v.relative_alt_m - 10) > 1.0 or abs(north) > 2.0 or abs(east) > 2.0:
        raise CheckFailed("Loiter did not hold the position")

    gcs.rc[1] = 1300
    gcs.note("sent: rc 2 1300 (pitch forward)")
    gcs.hold(6)
    gcs.rc[1] = 1500
    gcs.note("sent: rc 2 1500")
    gcs.wait("stopped again", lambda: v.speed_ms < 0.3, 15)
    north, east = gcs.north_east_m()
    gcs.note(
        f"moved: {north:.2f} m north, {east:.2f} m east, height {v.relative_alt_m:.2f} m"
    )
    if north < 5.0 or abs(east) > 3.0:
        raise CheckFailed("the vehicle did not move north")

    gcs.rc[2] = 1700
    gcs.note("sent: rc 3 1700 (climb)")
    gcs.wait("height above 13 m", lambda: v.relative_alt_m > 13.0, 15)
    gcs.rc[2] = 1500
    gcs.note("sent: rc 3 1500")
    gcs.hold(4)

    gcs.set_mode("LAND", MODE_LAND)
    gcs.wait("landed and disarmed", lambda: not v.armed, 90)
    gcs.note(
        f"on the ground: height {v.relative_alt_m:.2f} m, load {v.load_permille / 10:.0f}%"
    )
    if abs(v.relative_alt_m) > 0.5:
        raise CheckFailed("disarmed above the ground")
    gcs.hold(5)
    gcs.rc[7] = 2000
    gcs.note("sent: rc 8 2000 (ends the run)")
    while True:
        gcs.pump()


def serve(twin: Twin, port: int) -> None:
    """A TCP port whose bytes are UART2's, for a real ground station."""
    server = socket.create_server(("127.0.0.1", port))
    print(f"ground station: connect to tcp:127.0.0.1:{port}", flush=True)
    connection, _ = server.accept()
    connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def to_vehicle() -> None:
        while data := connection.recv(4096):
            twin.send(data)

    threading.Thread(target=to_vehicle, daemon=True).start()
    while (data := twin.from_vehicle.get()) is not None:
        try:
            connection.sendall(data)
        except OSError:
            break


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("directory", type=Path)
    parser.add_argument("--serve", type=int, metavar="PORT")
    arguments = parser.parse_args()
    image = arguments.directory / "twin-live.elf"
    if not image.is_file():
        sys.exit(f"error: {image} is missing; build the case first")
    log = arguments.directory / "twin-flight.log"
    twin = Twin(image, log)
    if arguments.serve is not None:
        try:
            serve(twin, arguments.serve)
        finally:
            twin.process.kill()
        return
    gcs = GroundStation(twin)
    failure = ""
    try:
        fly(gcs)
    except CheckFailed as error:
        # "the twin ended" after the run was told to end is the good ending.
        if not (str(error) == "the twin ended" and gcs.rc[7] == 2000):
            failure = str(error)
            gcs.note(f"FAILED: {failure}")
            gcs.note(f"messages received: {dict(sorted(gcs.vehicle.seen.items()))}")
            gcs.note(
                f"EKF flags 0x{gcs.vehicle.ekf_flags:04x}, latitude {gcs.vehicle.lat_e7}"
            )
            twin.process.kill()
    twin.close()
    report = live_report.report(
        arguments.directory.name, log.name, log.read_text(errors="replace")
    )
    if any(line.startswith("PROBLEM") for line in report) and not failure:
        failure = "the run's report has problems"
    document = [
        f"# Demo flight of `{arguments.directory.name}` in the QEMU twin",
        "",
        "Ground station: `copter/live/twin_gcs.py` (pymavlink) on the twin's UART2. Times are "
        "the vehicle's; the twin's times say nothing about the board.",
        "",
        f"Result: {'FAILED: ' + failure if failure else 'every check passed'}.",
        "",
        "```",
        *gcs.steps,
        "```",
        "",
        *report,
    ]
    (arguments.directory / "twin-flight.md").write_text("\n".join(document) + "\n")
    print(f"report: {arguments.directory / 'twin-flight.md'}")
    if failure:
        sys.exit(1)


if __name__ == "__main__":
    main()
