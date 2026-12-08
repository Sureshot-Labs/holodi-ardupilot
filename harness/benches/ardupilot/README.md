# ArduCopter's flight loop on RV32IMAC soft-float

Runs the three most expensive parts of ArduCopter's 400 Hz loop (Copter-4.7.2,
sources unmodified) in the emulator on the Baochip-1x instruction set, without
an FPU, and counts their instructions:

| Benchmark | ArduPilot code | Fed with |
|---|---|---|
| `ekf3` | state estimator `NavEKF3`, one core | simulated IMU, GPS, barometer, compass |
| `control` | attitude controller `AC_AttitudeControl_Multi`, rate PIDs, quad X mixer `AP_MotorsMatrix`, servo output | true attitude and gyro of the simulated flight |
| `imu` | inertial sensor front end and backend filters `AP_InertialSensor` | raw gyro and accelerometer samples at 1 kHz |

This is not ArduCopter running. These are its libraries, each driven on its
own with simulated inputs. Nothing here has run on a board.

## Result

Flight phase of the simulated flight (40 s, 16,000 loop frames). Instruction
counts are exact. CPU share is an estimate for a 350 MHz CPU at 1.2 to 2.0
cycles per instruction.

All three benchmarks have since run on a Dabao with RVfplib (2026-11-11,
`dabao/ardupilot.sh`), with results identical to the emulator's:
EKF3 21.8% of the CPU in flight, attitude control and motor output 22.4%, IMU
processing 3.6%, 47.8% together, at 1.54 to 1.72 cycles per instruction.
The longest EKF update takes 6.5 ms.

Instructions per second, millions:

| Part | libgcc soft-float | RVfplib | CPU share with RVfplib (est.) |
|---|---:|---:|---:|
| EKF3, one core | 95.5 | 49.5 | 17-28% |
| Attitude control and motor output | 79.5 | 47.3 | 16-27% |
| IMU sample processing at 1 kHz | 13.1 | 7.4 | 3-4% |
| Sum | 188.1 | 104.2 | 36-60% |

With libgcc the sum is 64 to 107% of the CPU.

Per call, RVfplib:

| Function | Calls per second | Instructions, mean | maximum |
|---|---:|---:|---:|
| `NavEKF3::UpdateFilter` | 400 | 123,778 | 1,578,497 |
| attitude view update | 400 | 6,757 | 7,044 |
| stabilize mode: attitude target and throttle | 400 | 77,063 | 79,364 |
| rate controller | 400 | 15,013 | 15,414 |
| motor mixer and output | 400 | 19,465 | 19,752 |
| one raw gyro sample | 1000 | 3,008 | 3,813 |
| one raw accelerometer sample | 1000 | 4,033 | 5,464 |
| `AP_InertialSensor::update` | 400 | 908 | 6,112 |

What the numbers say:

- On average the measured parts fit, with RVfplib: about a third to
  three fifths of the CPU. One loop frame averages 260,000 instructions; the
  2.5 ms period has room for 437,000 to 729,000.
- The EKF peaks do not fit a 400 Hz loop. 640 of the 16,000 EKF updates (4%)
  cost more than 788,000 instructions and the longest costs 1.58 million, an
  estimated 5 to 9 ms. A port would have to run the EKF in a lower-priority
  thread, spread its fusion steps, or lower the loop rate.
- Attitude control costs as much as the EKF on average. Most of it is the
  attitude-target step, which is heavy in trigonometry and quaternion maths.
- ArduPilot runs one EKF core per IMU by default (two on most boards). A
  second core adds another 49.5 M instructions per second.
- A double-precision EKF, which ArduPilot uses on boards with a
  double-precision FPU, costs 1.85 times the single-precision one.
- For comparison, Betaflight's whole loop at 4 kHz gyro / 2 kHz PID is
  41 to 101 M instructions per second with RVfplib (our earlier benchmark,
  not part of this repository).

Checks that the code does its job on soft-float: the EKF follows the true
trajectory in flight (sampled every 5 s: roll and pitch within 0.13 degrees,
yaw within 0.42 degrees, velocity within 0.07 m/s, position within 0.9 m with
0.3 m GPS noise; the position error is 0.6 to 0.8 m on the ground already);
the IMU
front end reports healthy and its filtered gyro matches the true rates; the
mixer drives the four motors between 1150 and 1950 us. These are plausibility
checks, not a validation.

## Not covered

- The rest of ArduCopter: the DCM attitude fallback that runs beside the EKF,
  position control and navigation, radio input, logging, MAVLink, GPS,
  barometer and compass drivers, the task scheduler. Their cost is unknown.
- The harmonic notch filter on the gyro. It is off by default, but most
  tuned multicopters enable it.
- A hardware layer for the Baochip (`AP_HAL`): threads, UART, SPI, I2C, motor
  output, storage. None exists.
- Cycles per instruction on the real core.

## Method

- `common/scenario.cpp` simulates a quadcopter: 60 s at rest, arm, climb to
  10 m, 40 s of circling with altitude and heading changes. The thrust axis
  follows the commanded acceleration, so gyro and accelerometer are
  consistent with the path. The generator runs in double precision and is
  not measured.
- `ekf3`: ArduPilot's replay mode, in which EKF3 receives all sensor data
  through its data abstraction layer (`AP_DAL`) as plain structures. IMU at
  400 Hz, compass at 100 Hz, barometer at 50 Hz, GPS at 5 Hz, with noise.
  A GPS fix holds the position and velocity of 0.1 s before it arrives, the
  lag that EKF3 is told and dates the fix back by. (Until 2026-11-12 the
  fixes held the state of the moment they arrived; the filter then put the
  heading 2.2 to 3.3 degrees off and the velocity 0.19 to 0.29 m/s off in
  the turns. The cost of the filter is the same to 0.03%.) Barometer and
  compass samples are not delayed, although EKF3 assumes 60 ms for both.
  `UpdateFilter()` runs once per frame, as in ArduCopter. All optional EKF3
  features are compiled in (replay builds enable them); GPS, barometer and
  compass are fused.
- `control`: the calls that ArduCopter's stabilize mode, rate controller and
  motor output make each frame, in the same order. The loop is open: the
  attitude comes from the scenario, not from a vehicle reacting to the
  motors, so the controller sees persistent errors and the mixer saturates
  at times.
- `imu`: a sensor driver written for the benchmark registers one gyro and one
  accelerometer and hands samples to ArduPilot's backend base class, as a
  real driver does. ArduPilot's default filters apply. 1 kHz is ArduPilot's
  rate for common SPI IMUs without fast sampling; the cost scales with it.
- Parameters are ArduCopter's defaults. Compiler flags are those of
  ArduPilot's build; ground station link, logging and scripting are compiled
  out. The EKF and maths sources force `-O2` themselves.
- Nothing in `third_party/ardupilot` is changed. Where a benchmark needs a
  vehicle part that is outside it (estimator, scheduler, battery monitor),
  `*/stubs.cpp` provides a zero-filled object or a constant, and says so.

## Run

```sh
nix develop -c just ardupilot                # everything, about two minutes
nix develop -c just ardupilot ekf3           # one benchmark: ekf3, control, imu
nix develop -c just ardupilot ekf3 rvfplib   # variants whose name contains the word
```

Logs: `harness/build/ardupilot/logs/<benchmark>-<variant>.log`.

ArduPilot is expected in `third_party/ardupilot` at tag `Copter-4.7.2`, with
the `modules/mavlink` submodule (and its `pymavlink` submodule) checked out.

## Files

| Path | Purpose |
|---|---|
| `run.sh` | builds every benchmark and variant and runs it in QEMU |
| `common/scenario.cpp`, `scenario.h` | simulated flight and sensors |
| `common/hal.cpp`, `bench_hal.h` | the hardware-layer parts the code reaches: memory, clock, scheduler, motor outputs, error hooks |
| `common/shim/AP_HAL/board/empty.h` | board header (ArduPilot's own "empty" board no longer compiles) |
| `ekf3/`, `control/`, `imu/` | one `main.cpp` with the measured calls and one `stubs.cpp` per benchmark |
