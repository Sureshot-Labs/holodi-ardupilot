# ArduCopter on the Baochip-1x

ArduCopter 4.7.2, unmodified, running on the Baochip-1x (a 350 MHz RV32IMAC core with no
FPU) on a Dabao board: bare metal, FreeRTOS, and a new ArduPilot hardware abstraction layer,
`AP_HAL_Baochip`. The whole vehicle runs: scheduler, EKF3, attitude and position control,
flight modes, arming checks, MAVLink, logging front end, DShot motor output.

It is a proof of concept, not a flight controller. **No sensor, receiver, ESC or motor is
connected. The sensors, the world and the motors are simulated on the chip itself**, and
nothing here has flown. What the work shows is that the complete ArduCopter code runs on
this chip at its normal 400 Hz loop rate with processor time to spare, and how much.

## What is in this repository

| Path | What |
|---|---|
| `ap_hal_baochip/` | the HAL (`AP_HAL_Baochip/`), the FreeRTOS port (`port/`), the whole-vehicle cases with their simulated world (`copter/`), the smaller tests (`tests/`), the build script |
| `ap_hal_baochip/copter/DEMO.md` | the ground-station demo, step by step |
| `ap_hal_baochip/copter/what_is_simulated.md` | exactly what is real, simulated and missing |
| `dabao/` | what runs a build on a board: the bare-metal image that starts it, the flash-and-run scripts, the QEMU twin |
| `experiments/` | the three CPU optimisations of the recommended build, each with its own tests: fixed-point EKF3 kernels, faster soft-float division and square root, integer libm trigonometry |
| `harness/` | the scripted flight, the instruction-count runtime, and ArduCopter's EKF3, attitude control and IMU processing as separate benchmarks |
| `research/` | the measurements behind the numbers below, with method |
| `release/` | prebuilt images for a Dabao: the board image and the two cases below, with `SHA256SUMS` |
| `scripts/fetch-sources.sh` | fetches ArduPilot, FreeRTOS and xous-core at pinned commits |

Upstream sources are not copied here. `scripts/fetch-sources.sh` puts them in `third_party/`:

| Source | Version | Commit |
|---|---|---|
| ArduPilot | tag `Copter-4.7.2` | `fb773567896014da007bca58358704d4a0d8516f` |
| FreeRTOS-Kernel | tag `V11.3.3` | `89592801dd8b73329a7583719b7e3567b50910e5` |
| xous-core | | `0b8b7b8d51e24314f04461e7865869506c1cdf63` |

ArduPilot and FreeRTOS are compiled as they are. Three ArduPilot files are compiled from
patched copies that the build generates (never written into `third_party/`) when a case
asks for it: the two EKF3 files of the fixed-point kernels (`-fxp`) and `AP_Scheduler.cpp`
(`-micro`).

## Status

"Board" means measured on a Dabao. "Twin" means the same machine code run in QEMU
(`qemu-system-riscv32`), which gives exact results and instruction counts but no timing.
In every row the sensors, the world and the motors are simulated.

| Item | Status | How it was tested |
|---|---|---|
| Whole ArduCopter 4.7.2 vehicle on the chip, scripted 110 s flight (ground, Stabilize, Loiter), simulated ground station | works | board and twin |
| Recommended build `copter-ramwide-fxp-fastsf-fastm-micro` | 58.5 / 53.6 / 44.9% of the processor idle (ground / Stabilize / Loiter), main loop 400 / 398 / 398 Hz | board, one Dabao, 2026-11-26; repeated 2026-11-28 to 0.1 point |
| Ground-station demo: MAVProxy on a Mac arms, takes off, flies and lands the vehicle over UART2, closed loop through a quadcopter model on the chip | works | board: one run on one Dabao, typed by hand, 2026-12-05. Twin: scripted, every check passes |
| Scheduler, semaphores, clock, watchdog and fault handling of the HAL | works | board and twin (`selftest`, 19 checks) |
| SPI bus driver | transfers and callbacks work; no device answered | board, nothing connected to the pins; twin with MISO looped to MOSI |
| DShot300/600 output for four motors | frames correct | board, read back by a second BIO core on the same pins; no ESC, no independent instrument |
| UART2 driver | works at 115200 baud | board, in the demo run above; twin |
| BIO soft-UART driver | loopback passes | twin only |
| Real IMU, barometer, compass, GPS | not done | simulated backends only |
| RC receiver input, battery monitor, I2C, CAN, GPIO, analog inputs | not done | empty in the HAL |
| Parameter storage | RAM only | nothing survives a reset |
| Stand-alone boot | not done | a separate bare-metal image loads and starts the build (see `dabao/README.md`) |
| Flight with real hardware | not done | |

## What is simulated

Scripted cases (all `copter*` cases without `gcs`): a prescribed trajectory. Simulated IMU,
barometer and compass backends and a simulated u-blox GPS on a serial port feed ArduPilot's
own front ends and drivers; a simulated MAVLink ground station arms and flies. The loop is
open: what the vehicle does to its motors changes nothing the sensors see. The world is
computed with the vehicle's clock stopped, so it costs the vehicle no time.

Ground-station demo (`copter-ramwide-gcs*`): the ground station and its commands are real.
A rigid-body quadcopter model on the chip is driven by ArduPilot's four motor outputs and
feeds the simulated sensors, so the loop is closed through the model. The model runs in the
vehicle's time; its cost (3.6% of the processor in flight) is inside the measured figures.

In both: no wind, no vibration, no sensor noise beyond the model's. The simulated home
position is a fixed constant, 44.4268 N, 26.1025 E (central Bucharest); it is a placeholder
for the map, not a place where anything was flown or measured, and a ground station shows
the vehicle there. Details:
`ap_hal_baochip/copter/what_is_simulated.md` and the table in `ap_hal_baochip/copter/DEMO.md`.

## What you need

- macOS on Apple silicon. The nix flake is written for `aarch64-darwin` and the board
  scripts use `ioreg` and `diskutil`. Linux was not tried.
- [Nix](https://nixos.org/download/) with flakes enabled. It provides the pinned
  `riscv32-none-elf` GCC, QEMU, Python, `uv`, `just`, shellcheck and shfmt. The first
  `nix develop` builds the cross toolchain and takes a while.
- `git`, and about 2 GB of disk for the sources and one build.
- For the board only: a Dabao **already in developer mode**, a Rust toolchain with the
  `riscv32imac-unknown-none-elf` target, and for the demo a USB-UART adapter with 3.3 V
  logic.

## Quick start: build and run in the twin

No board needed.

```bash
scripts/fetch-sources.sh twin
```

```bash
nix develop -c ap_hal_baochip/build.sh copter-ramwide-fxp-fastsf-fastm-micro
```

The build compiles ArduCopter (860 source files), links the image for the board and a twin
of it for QEMU, checks that the two have the same instructions, then flies the 110 s
scripted flight in the twin. It ends with

```text
freertos-aphal-copter-ramwide-fxp-fastsf-fastm-micro: <n> bytes, twin finished
```

and fails if the twin does not finish or one of the report's checks fails. Results are in
`dabao/out/ap-hal/copter-ramwide-fxp-fastsf-fastm-micro/`:

| File | Content |
|---|---|
| `blob.uf2` | the image for the board |
| `twin-report.md` | the twin run: events, the vehicle's estimate against the true flight, instruction shares per thread and task. Its times mean nothing for the board |
| `size.md`, `features.md` | size per section and library; the feature set of the build |

`COPTER_TWIN_FRAMES=4000` in the environment shortens the twin flight to 10 s. On an
Apple-silicon Mac the fetch took about a minute and a half, and the build with its twin
flight about two minutes once the toolchain is in the nix store.

## Run on a Dabao

Read `dabao/README.md` first: the image is signed with the xous-core developer key, which
is only safe on a board that is already in developer mode, and it overwrites the Xous
loader and kernel regions of the board.

The prebuilt images of `release/` need no build. This checks them against `SHA256SUMS` and
copies them to `dabao/out/`, where the scripts look for images:

```bash
just release-install
```

(`just` is in the nix shell; without it, run the three commands of that recipe in the
`justfile`.) To build the board image yourself instead, with Rust:

```bash
scripts/fetch-sources.sh
```

```bash
dabao/build.sh
```

With the board in boot1 (volume `BAOCHIP` mounted, `bootwait` enabled), pass its console
port; the port name contains the board's USB serial:

```bash
dabao/host/cycle.sh ap-hal/copter-ramwide-fxp-fastsf-fastm-micro /dev/cu.usbmodem<serial>1
```

This flashes, runs the flight (about three minutes), writes
`dabao/out/ap-hal/<case>/report.md` (CPU share per thread and per ArduPilot task, loop rate
and period, the estimate against the true flight, RAM) and leaves the board in boot1.

## The ground-station demo

`ap_hal_baochip/copter/DEMO.md` has the wiring, the MAVProxy command line, the eleven-step
command sequence with what to expect at each step, and the measured load. In short:

```bash
nix develop -c ap_hal_baochip/build.sh copter-ramwide-gcs-fxp-fastsf-fastm-micro
```

Rehearsal in the twin, no board: a pymavlink script flies the sequence and checks every
step,

```bash
nix develop -c uv run ap_hal_baochip/copter/live/twin_gcs.py dabao/out/ap-hal/copter-ramwide-gcs-fxp-fastsf-fastm-micro
```

or with `--serve 5760` appended the twin's UART is a TCP port for a real ground station:

```bash
uvx --from MAVProxy==1.8.75 --with gnureadline mavproxy.py --master=tcp:127.0.0.1:5760
```

On a board: wire the adapter to UART2 (PB13/PB14), flash with `cycle.sh` as above, start
MAVProxy on the adapter's port at 115200 baud and type the sequence.

## Measured results

All on a Dabao unless a row says twin. One board per measurement; figures are single runs
unless stated. Method and full tables: `research/cpu-optimisations.md`.

Recommended build, scripted flight (2026-11-26, repeated 2026-11-28):

| | Ground (disarmed, EKF3 using GPS) | Stabilize | Loiter |
|---|---:|---:|---:|
| Processor idle | 58.5% | 53.6% | 44.9% |
| Main loop rate (nominal 400 Hz) | 400 Hz | 398 Hz | 398 Hz |
| Loop period, 99th percentile | | | 3.42 ms |

- The vehicle's estimate against the simulated truth, over every telemetry message of the
  flight: tilt within 0.20 degrees, yaw within 0.95 degrees, position within 0.30 m.
- Where it started: the same vehicle without the optimisations (`copter-ramwide`) had
  40.4 / 30.1 / 19.1% idle and 400 / 376 / 370 Hz.
- With `SCHED_LOOP_RATE` raised, 500 Hz is held within 1% in every phase (35.5% idle in
  Loiter); 550 Hz is not.
- With the load a real quadcopter adds (second IMU and EKF3 core, harmonic notch, fast
  logging, full telemetry, 10 Hz GPS; all still simulated), the build without the `-micro`
  items kept 15.9% idle in Loiter at 384 Hz.
- Size (`copter-ramwide`, before the optimisations): 728 KiB of RAM in use at the end of
  the flight, of which 485 KiB is code copied to RAM and 85 KiB belongs to the test; the
  chip has 2048 KiB. The `copter` image is 1025 KiB of the 3560 KiB of flash a bare-metal
  image can use.

Ground-station demo (2026-12-05, one run of 386 s, flown by hand from MAVProxy):

| State | Idle | Main loop |
|---|---:|---:|
| disarmed, on the ground | 58.3% | 399.5 Hz |
| armed, Guided (takeoff) | 44.8% | 398.4 Hz |
| armed, Loiter | 41.2% | 397.6 Hz |
| armed, Land | 43.8% | 397.8 Hz |

UART2 in that run: 68,678 bytes received, 395,585 sent, 1 byte dropped with a line error.
The twin of the same case shows 80.9% / 71.7% idle (disarmed / Loiter); the twin counts
instructions and is not a timing result.

## Limits

- No real sensor has been read. The drivers that need hardware (IMU over SPI above all) are
  estimated, not measured, to cost another 11 to 20 points of processor.
- No closed-loop flight with real hardware; the demo's closed loop is through a model.
- No RC input, no battery monitor, no persistent parameters, no file system, no Lua
  scripting, DroneCAN or networking.
- The build is started by a separate bare-metal image signed with the developer key. There
  is no stand-alone image, no production signing, and no use of the chip's security
  features.
- The figures come from one board each; nothing was measured over temperature or supply
  voltage.
- One core reset by the watchdog (a hang with interrupts off) can leave the board dead
  until its power is removed; every other abnormal end is a system reset that returns to
  boot1 (`ap_hal_baochip/README.md`, "Hang guard, watchdog and faults").
- MAVProxy's map and console windows and QGroundControl were not tried.

## What was checked from this repository

On 2026-12-08, from a fresh checkout on macOS (Apple silicon), following this README:

- `scripts/fetch-sources.sh` fetched the three sources at the pinned commits.
- `just release` built the board image (rustc 1.98.1) and the two cases,
  `copter-ramwide-fxp-fastsf-fastm-micro` and `copter-ramwide-gcs-fxp-fastsf-fastm-micro`;
  each case finished its twin run with every check of its report passing. The files in
  `release/` are the output of that build.
- `twin_gcs.py` flew the demo's command sequence against the twin of that build: armed,
  took off to 10 m, held position in Loiter, moved 24 m north, climbed, landed and
  disarmed, every check ok.
- `just lint` and `just test` passed.
- The images in `release/` were searched for paths of the build machine and hold none
  (`-ffile-prefix-map` for the cases, `--remap-path-prefix` for the board image). We did
  not check that a rebuild is bit-identical.

The same day the images of `release/` ran on one Dabao (`just release-install`, then
`cycle.sh`), one run each:

- `copter-ramwide-fxp-fastsf-fastm-micro`, the scripted flight: finished with exit code 0;
  idle 58.4% / 53.5% / 44.7% (ground / Stabilize / Loiter), main loop 399.9 / 398.3 /
  397.8 Hz, loop period 99th percentile in Loiter 3.42 ms. These agree with the figures
  above, which were measured with images built from our development tree.
- `copter-ramwide-gcs-fxp-fastsf-fastm-micro`, with **no ground station connected**: the
  vehicle stayed disarmed for the 600 s the case runs without one, idle 58.2%, main loop
  399.8 Hz, exit code 0. This shows that the image starts and runs on the board. The demo
  flight itself (arm, take off, Loiter, land from a ground station) was not repeated with
  this image on a board; the demo figures above are from the 2026-12-05 run.

## Checks

```bash
nix develop -c just lint
```

```bash
nix develop -c just test
```

`just test` runs the host test of the quadcopter model with its mutants and the
bit-for-bit checks of the `-micro` replacements (host and QEMU). The experiments have their
own, longer test scripts (`experiments/*/run.sh`, see each README).

## Licence

GPL-3.0-or-later, see `LICENSE`: the HAL is written against ArduPilot, contains code
derived from it and is linked with it. Third-party components and their licences are
listed in `NOTICE.md`.
