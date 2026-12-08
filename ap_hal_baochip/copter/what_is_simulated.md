# What is real, what is simulated, what is missing

This describes the scripted cases. The live case (`copter-ramwide-gcs`: a real ground
station on UART2 and a closed loop through a quadcopter model) differs in the flight, the
ground station and the time; its own table is in `DEMO.md`.

## Real

- ArduCopter 4.7.2 (`third_party/ardupilot`, unmodified): every source file that waf builds
  for the vehicle, compiled for rv32imac with soft float (RVfplib) and linked as waf links
  it (the vehicle's objects plus one static library per ArduPilot library, `--gc-sections`).
  `Copter::setup()` and `AP_Scheduler::loop()` run in the HAL's main thread; nothing in the
  vehicle is stubbed or bypassed.
- AP_HAL_Baochip on FreeRTOS: scheduler, semaphores, clock, the SPI bus (the ICM-42688 probe
  runs against the empty bus and finds nothing) and the DShot motor outputs (the armed
  vehicle's motor commands leave pins PB1 to PB4 as DShot frames; nothing is connected).
- EKF3 (one core), AHRS, attitude and position control, the flight modes, arming checks,
  the motor mixer, AP_Logger with its block backend and IO thread, the MAVLink stack with
  parameters, streams and command handling, the u-blox GPS driver's parser.

## Simulated

- **The flight.** The trajectory of `harness/benches/ardupilot/common/scenario.cpp` (60 s at
  rest, climb to 10 m, 40 s of circling with altitude and heading changes) is prescribed.
  The sensors read what a vehicle on that trajectory would read. **The loop is open:**
  nothing the vehicle does to its motors changes what the sensors see. The pilot's sticks
  are the trajectory's roll, pitch and yaw rate put through the inverse of Copter's stick
  mapping (20 us dead zone either side of trim, `ANGLE_MAX` 30 degrees, `PILOT_Y_RATE`
  202.5 deg/s), so in Stabilize the pilot asks for the attitude the trajectory has at
  that moment. What the attitude controller makes of it is not a closed loop: its target
  follows the sticks through ArduPilot's input shaping and the 20 Hz stick updates, so it
  lags the trajectory; its yaw target is the integral of the commanded rate, and nothing
  pulls it back to the true heading when it drifts; the rate controller's corrections
  change nothing, so its integrators can wind up. How large these errors are was not
  measured. In Loiter the position controller chases a position the vehicle does not
  hold, so its outputs saturate. The CPU cost of the controllers is real; their commands
  are not those of a real flight.
- **IMU, barometer, compass**: backends at driver level (`SimSensors.cpp`), added through
  the board's probe lists after the real drivers. They sample in the HAL's timer thread
  (IMU 1 kHz, compass 100 Hz, barometer 50 Hz) and feed ArduPilot's front ends, which do
  their filtering, calibration at start-up and health checks. The barometer's pressure
  is the one that ArduPilot's own altitude formula (`get_altitude_difference_simple()`,
  scaled by the 25 degrees C the sensor reports) turns back into the true height of
  60 ms before, the delay EKF3 assumes for the barometer (`EK3_HGT_DELAY`). IMU and
  compass samples are those of the current 2.5 ms frame; EKF3 assumes 60 ms for the
  compass too, which is not simulated. One IMU, unless a case sets `EK3_IMU_MASK` 3:
  then a second simulated IMU of the same kind is probed and EKF3 runs a core on each
  (`defaults.parm` sets the mask to 1; ArduPilot's own default is 3). Not
  exercised: any real sensor driver beyond its failed probe, SPI or I2C transfers for
  sensor data, FIFO handling, a data-ready interrupt.
- **GPS**: a serial port (serial3) on which a u-blox NAV-PVT message arrives every
  `GPS1_RATE_MS` (200 ms, five times a second, unless a case sets it). ArduPilot's
  AP_GPS detects the receiver and parses the messages. `GPS_AUTO_CONFIG` is 0 because nothing answers configuration messages. Each fix holds the position and
  velocity of 0.22 s before it arrives: the lag that the u-blox driver assumes for a
  receiver it could not identify, by which EKF3 dates the fix back. `GPS1_DELAY_MS` is set
  to the same 220 ms, because EKF3 sizes its sample buffer when it first starts, with the
  lag AP_GPS reports at that moment, and before a receiver is detected that is 100 ms: a
  fix can then never be dated back further than that, whatever the driver says later.
  (Measured in the twin: without the parameter the heading is 3 to 5 degrees off in the
  turns and the position 0.8 m behind; with it, in the twin and on the board, under one
  degree and under 0.3 m.)
- **Ground station and pilot**: a MAVLink peer on serial0 (`SimGCS.cpp`) behind a link that
  carries 115200 baud. It sends a heartbeat every second, asks for all telemetry streams at
  4 Hz, tells the vehicle to accept the stored accelerometer and compass calibration
  (ArduPilot's procedure after a parameter erase), sends RC_CHANNELS_OVERRIDE at 20 Hz from
  50 s, arms at 60 s with an ordinary arm command (all arming checks on), raises the
  throttle at 62 s and switches to Loiter at 88 s. In the `-auto` cases it uploads a
  mission at 40 s (eight waypoints 10 m up on the flight's circle and a jump back to the
  first, for ever) and switches to Auto at 88 s instead. serial1 is a second telemetry
  port whose far end discards what the port's baud rate carries; it is off
  (`SERIAL1_PROTOCOL -1`) unless a case turns it on. The test knows the vehicle's state only
  from the telemetry it receives. There is no RC receiver: `RCInput` is AP_HAL_Empty's.
- **Log storage**: AP_Logger_Block writes to a data flash model that takes every page and
  keeps nothing. Front end, block backend and IO thread run; SPI transfers and the chip's
  write times are missing.
- **Parameter storage**: 16 KiB of RAM. AP_Param and StorageManager run as on a board;
  nothing survives a reset, so every start is a first start ("Firmware change: erasing
  EEPROM").
- **Parameter defaults** (`defaults.parm`), embedded into the image with ArduPilot's own
  mechanism for board defaults: frame class and type (a fresh Copter has none and will not
  run its motors), `MOT_PWM_TYPE 6` (DShot600, the HAL's only motor output),
  `SCHED_OPTIONS 1` (per-task timing), `GPS_AUTO_CONFIG 0`, `GPS1_DELAY_MS 220` (see
  GPS above), and the result of an accelerometer and compass calibration.
- **Time**: the test's thread computes the next frame of the world, in double precision,
  with the vehicle's clock stopped (`port_world_pause`), so the world costs the vehicle
  nothing. A run of 110 s of vehicle time therefore takes longer on the wall clock.

## Empty or missing in the HAL, and what that leaves unexercised

- `AnalogIn`, `GPIO`, `RCInput`, `OpticalFlow`, `Flash` are AP_HAL_Empty's; there is no I2C
  bus (every I2C probe gets no device), no CAN, no USB, no UART driver for a real port.
  So: no battery monitor (the battery failsafe never runs), no RC protocol decoding, no
  LEDs or buzzer on pins, no external compass or barometer found.
- `Util` has no RTC, no system ID, no `get_system_load()`, no persistent data across
  resets, no thread or memory info for `@SYS`.
- The scheduler's monitor thread feeds the watchdog while the main loop, the timer thread
  and the IO thread make progress and resets the system when one of them stops (README,
  "Hang guard, watchdog and faults"); it does not log a slow loop or break a stuck lock. The failsafe is called every millisecond regardless of
  the period asked for.
- No file system: no terrain data, no logging to files, no mission or parameter files,
  no scripting.
- Not built at all: Lua scripting (needs waf's generated bindings), DroneCAN, networking,
  DDS, `AP_BLHeli` (`HAL_SUPPORT_RCOUT_SERIAL` reads an STM32 address).

## How the numbers are taken

- CPU share per thread: FreeRTOS run-time counters (TIMER0 ticks at 350 MHz), read at the
  start and end of each phase. A thread's time contains the interrupt handlers that ran
  while it did; the handlers' own time is measured in the port and listed beside them.
- Per-task times: AP_Scheduler's own PerfInfo counters, which are wall time inside each
  task. The test only reads them from memory, ten times a second, and reports what they
  gained since the phase began; it does not go through `@SYS/tasks.txt` and does not
  write them.
- Loop period: time stamps taken in the simulated IMU backend's `update()`, which the
  vehicle calls first thing in every loop.
- Motor frames and their latency: a probe (`RateProbe.cpp`) stands between the vehicle and
  the HAL's motor output driver, passes every call on and notes each push with the thread
  that made it. The simulated IMU stamps every gyro sample when it has it and reads from
  AP_InertialSensor's rate buffer whether the sample is queued for Copter's rate thread,
  left out by the thread's divisor, or dropped. The rate thread answers the queued samples
  in order, one motor frame each; the main loop answers the newest sample at the loop's
  start. A frame's latency ends when its push returns; where the first DShot edge lies
  relative to that is checked once per phase against the generator's own count for one
  frame, and stated. The probe costs each push and each sample some time, which the
  report states; it is inside the CPU share of the threads that push and sample.
- The vehicle's estimate against the truth: each telemetry message against the true
  state at the message's own `time_boot_ms`.
- The world advances one frame of 2.5 ms per wake-up of the test's thread, which counts
  them; the report says how many wake-ups came late (none should).
- Size: the linker's map file of the image that ran. The image contains the test (about
  18 KiB of objects, listed as "test only", plus the double-precision functions of libm
  that only the simulated world calls).
