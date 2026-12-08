# Demo: a ground station on the Mac flies ArduCopter on the Dabao

Case `copter-ramwide-gcs-fxp-fastsf-fastm-micro`: ArduCopter 4.7.2 runs on the Baochip-1x,
its MAVLink port (serial0) is UART2 on the header, and nothing on the chip plays pilot. The
vehicle sits disarmed until a ground station arms it and flies it. The sensors are simulated
on the chip, by a quadcopter model that ArduPilot's own motor outputs drive (a closed loop),
so what the ground station shows is what ArduPilot's controllers make the model do.

Status 2026-12-05:

| What | Where it ran |
|---|---|
| The command sequence below, sent by a pymavlink script (`live/twin_gcs.py`) | QEMU twin: every check passes |
| The same commands fed to MAVProxy 1.8.75 (by a timed script, not checked step by step) | QEMU twin, through `twin_gcs.py --serve`: mode changes, arming and takeoff acknowledged, flew, landed, `DISARMED` |
| The command sequence below, typed by hand into MAVProxy 1.8.75 | **a Dabao**, CP2102 USB-UART adapter on UART2, 2026-12-05: one run, every step answered as in the table below, landed and disarmed by itself |
| `HostUART` (the UART2 driver) on a board | that one run: 68,678 bytes received (all but 57 by interrupt), 395,585 sent, 1 byte dropped with a line error, none to a full ring |

The twin runs the same machine code as the board but models the UART as an ideal one and
counts time in instructions, so its load figures are not the board's. The board result is
one run on one board; MAVProxy's `--console`/`--map` and QGroundControl were not tried.

## What is real and what is simulated

| Shot or claim | Label | Why |
|---|---|---|
| ArduCopter 4.7.2 running on the Baochip-1x (Dabao) | REAL | unmodified ArduPilot sources, built for rv32imac without an FPU, on FreeRTOS and AP_HAL_Baochip |
| MAVLink over UART2 (PB13/PB14) at 115200 baud to the Mac | REAL | the HAL's UART driver, a USB-UART adapter, an ordinary ground station |
| Arming, mode changes, takeoff, stick inputs, Land | REAL commands | typed in the ground station, executed by ArduPilot's own MAVLink handlers; nothing on the chip is scripted |
| Arming checks | REAL | ArduPilot's defaults (`ARMING_CHECK` 1); see "Arming checks" |
| EKF3, attitude and position control, flight modes, motor mixer | REAL code, SIMULATED inputs | the estimator and controllers run on the chip; what they sense comes from the model |
| Motor outputs | REAL signals, nothing connected | DShot frames leave PB1 to PB4; no ESC, motor or propeller |
| Motors, thrust, airframe, gravity, drag | SIMULATED | rigid-body model on the chip (`live/QuadModel.cpp`), driven by the four motor outputs |
| IMU, barometer, compass | SIMULATED | sensor backends that read the model's state; no sensor chip is fitted |
| GPS | SIMULATED | u-blox NAV-PVT messages made from the model's position, parsed by ArduPilot's u-blox driver |
| Position, height, attitude on the ground station's display | SIMULATED flight, REAL estimate | ArduPilot's estimate of where the model is |
| Map location | SIMULATED | a fixed start point; the board is on a desk |
| RC transmitter | none | the sticks are the ground station's RC override messages |
| Battery, log storage | none / SIMULATED | no battery monitor; logs go to a flash model that keeps nothing |
| CPU idle and loop rate | REAL when measured on the board | the model's cost is included and reported separately |

No wind, no sensor noise beyond what the model produces, no vibration, no propeller effects.
Do not present the flight as a flight test of a vehicle.

## Arming checks

None is switched off: `ARMING_CHECK` is ArduPilot's default (all checks), as in the scripted
cases. Two things stand in for work a person does once on a new board:

| What | How | Same as the scripted cases? |
|---|---|---|
| Accelerometer and compass calibration | the offsets come from `defaults.parm`; 8 s after start the firmware accepts them (`force_save_calibration()`, what `MAV_CMD_PREFLIGHT_CALIBRATION` with the "force" value does). Without it: "PreArm: 3D Accel calibration needed" | yes in effect; there the simulated ground station sends the command, here the firmware does it itself so that the demo needs no extra step |
| RC input | RC override messages from the ground station (`rc ...` in MAVProxy). Without them: "PreArm: RC not found" | yes; there the simulated ground station sends them |

Parameters that differ from Copter's defaults are those of `defaults.parm` (frame, DShot,
`GPS_AUTO_CONFIG 0`, `GPS1_DELAY_MS 220`, one EKF3 core, the calibration results).

## Wiring

A USB-UART adapter with **3.3 V logic** (the Dabao's pins are not 5 V tolerant).

| Adapter | Dabao | Header pin |
|---|---|---|
| TX | PB13 (UART2 RX) | 16 |
| RX | PB14 (UART2 TX) | 15 |
| GND | GND | 13 (or 3, 8, 25, 28, 38) |
| VCC / 5V / 3V3 | not connected | |

- Check the pin numbers against the silkscreen before the first power-up (they were read
  from the Dabao schematic).
- Wire with both USB cables unplugged. Never connect PB13 to PB14, and never the adapter's
  supply pin to the Dabao.
- UART2 is also boot1's console at 1,000,000 baud. A ground station that sends at 115200
  baud cannot form a command there. Do not open
  the adapter's port at a higher baud rate while it is wired.
- The Dabao keeps its own USB cable to the Mac: power, flashing and the run's report.

## Ground station

MAVProxy 1.8.75, without installing it system-wide:

```bash
uvx --from MAVProxy==1.8.75 --with gnureadline mavproxy.py --master=/dev/cu.usbserial-XXXX --baudrate 115200
```

`/dev/cu.usbserial-XXXX` is the adapter's port (`ls /dev/cu.usb*`; not the Dabao's
`/dev/cu.usbmodem...`). MAVProxy's `--console` and `--map` windows need wxPython and more;
they were not tried. QGroundControl on a 115200 baud serial link should work
the same way (it is an ordinary ArduCopter on MAVLink 2) but was not tried.

## The run

1. Start the vehicle (flashes the image, starts it, then waits for the run to end):

   ```bash
   nix develop -c ap_hal_baochip/build.sh copter-ramwide-gcs-fxp-fastsf-fastm-micro
   ```

   The board image `dabao/out/image/fcbench.uf2` must exist too (`dabao/build.sh`).
   Instead of building both, `just release-install` copies the prebuilt images of
   `release/` into place.

   Outside the nix shell (the script uses macOS's `diskutil` and `ioreg`):

   ```bash
   dabao/host/cycle.sh ap-hal/copter-ramwide-gcs-fxp-fastsf-fastm-micro /dev/cu.usbmodem<serial>1
   ```

   The Dabao's USB console prints nothing while the vehicle runs (output is held back
   so that printing cannot disturb the UART); the report comes at the end. The run lasts
   600 s (`LIVE_SECONDS=<n>` at build time changes that) or until `rc 8 2000`.

2. Start MAVProxy (above). It may already be running when the vehicle starts.

3. Type the sequence. Times are from the twin; `EKF3 IMU0 is using GPS` comes about 45 s
   after the vehicle starts and nothing before it can be hurried.

| # | Type | Expected in MAVProxy | What it shows |
|---|---|---|---|
| 1 | (nothing) | `Detected vehicle 1:1 on link 0`, prompt `STABILIZE>`, `AP: ArduCopter V4.7.2`, `AP: Frame: QUAD/X`, `Received 850 parameters (ftp)`, `AP: EKF3 IMU0 origin set` | the link works; the vehicle is ArduCopter and is disarmed |
| 2 | `rc all 1500` then `rc 3 1000` | no answer | sticks centred, throttle low; MAVProxy now sends RC overrides 10 times a second |
| 3 | (wait) | `AP: EKF3 IMU0 is using GPS` | the estimator has a position; arming checks can pass |
| 4 | `mode guided` | `Got COMMAND_ACK: DO_SET_MODE: ACCEPTED`, `Mode GUIDED`, prompt `GUIDED>` | mode change by command |
| 5 | `arm throttle` | `Got COMMAND_ACK: COMPONENT_ARM_DISARM: ACCEPTED`, `ARMED` | all arming checks passed |
| 6 | `takeoff 10` (within 10 s of arming, or the vehicle disarms itself again) | `Taking off to 10.0 meters`, `Got COMMAND_ACK: NAV_TAKEOFF: ACCEPTED`; height rises to 10 m in about 8 s (MAVProxy announces heights now and then, for example `height 15` at 10 m; do not read them as the altitude, use `status GLOBAL_POSITION_INT`) | ArduPilot flies the model up |
| 7 | `rc 3 1500` then `mode loiter` | `Mode LOITER`, prompt `LOITER>`; height stays at 10 m, position within about 0.2 m | position hold; throttle stick at mid means "hold height" |
| 8 | `rc 2 1300`, 6 s later `rc 2 1500` | the vehicle moves north about 24 m, then stops | pitch stick forward, then centred |
| 9 | `rc 3 1700`, 4 s later `rc 3 1500` | height rises to about 14 m, then holds | throttle stick above mid means "climb" |
| 10 | `mode land` | `Mode LAND`, prompt `LAND>`; height falls; about 28 s later `DISARMED` | landing, land detection, automatic disarm |
| 11 | `rc 8 2000` | the link goes quiet | ends the run: the Dabao prints its report over USB |

To watch height and position without a map: `status GLOBAL_POSITION_INT` (`relative_alt` in
mm) or `watch GLOBAL_POSITION_INT`; MAVProxy's prompt line also shows the mode.

If something refuses: `arm throttle` before step 3 answers with the failing check
("PreArm: ..."), which is itself a real arming check on screen. If the overrides stop for
more than a second while armed (MAVProxy closed), ArduPilot declares a radio failsafe and
lands or disarms: also its real behaviour.

After the run `cycle.sh` writes `dabao/out/ap-hal/<case>/report.md`: the vehicle's states
with their times, CPU idle and main loop rate per state, the model's share of the processor,
and UART2's counters (bytes by interrupt and by poll, bytes dropped).

## Load

Board, 2026-12-05, the sequence above typed by hand (one run, 386 s; `report.md`):

| State | Time (s) | Idle | Main loop (Hz) | Loops over 3 ms | Longest loop (ms) | Model's share | One model step |
|---|---:|---:|---:|---:|---:|---:|---:|
| disarmed, on the ground | 253 | 58.3% | 399.5 | 0.0% | 2.59 | 1.0% | 10 us |
| armed, Guided (takeoff) | 22 | 44.8% | 398.4 | 0.9% | 4.27 | 3.3% | 33 us |
| armed, Loiter | 58 | 41.2% | 397.6 | 1.3% | 4.26 | 3.6% | 37 us |
| armed, Land | 31 | 43.8% | 397.8 | 1.3% | 4.13 | 3.5% | 35 us |

The model steps once per IMU sample (1 kHz) in single-precision soft float, in the vehicle's
own time, so its cost is inside the idle figure: 3.6 points of processor in flight, load
that a board with real sensors does not have. The vehicle's estimate stayed within 0.3 m
(north, east), 0.35 m (down) and 1.4 degrees (yaw) of the model's true state at the segment
ends. For scale, the scripted case with the same optimisations measured 40.6% idle in
Loiter on 2026-11-26 (another board, simulated ground station, a world that costs the vehicle
nothing).

Twin, 2026-12-04, for comparison (it counts instructions and charges nothing for slow
memory): idle 80.9% disarmed, 71.7% in Loiter, model 2.1%, no loop over 3 ms.

## Rehearsal without a board

```bash
nix develop -c uv run ap_hal_baochip/copter/live/twin_gcs.py dabao/out/ap-hal/copter-ramwide-gcs-fxp-fastsf-fastm-micro
```

flies the sequence against the twin with checks at every step and writes `twin-flight.md`.
With `--serve 5760` the twin's UART2 is a TCP port instead, for a real ground station:

```bash
uvx --from MAVProxy==1.8.75 --with gnureadline mavproxy.py --master=tcp:127.0.0.1:5760
```

The twin's clock is not the wall clock: on an Apple-silicon Mac it ran between about 1 and 2 times as
fast, so stick commands held "for 6 s" move the vehicle further than on a board.

## Files

| File | What |
|---|---|
| `live/QuadModel.cpp` | the quadcopter model; host test and mutants in `live/test/run.sh` |
| `live/LiveWorld.cpp` | steps the model from the motor outputs and feeds the simulated sensors |
| `live/LiveBench.cpp` | GPS fixes, the calibration acceptance, the measurements and the report lines |
| `live/LivePorts.cpp` | serial0 is UART2, serial3 the simulated GPS receiver |
| `live/live_report.py`, `live/twin_gcs.py` | the report; the twin's ground station and TCP bridge |
