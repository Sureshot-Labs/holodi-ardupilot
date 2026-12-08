# Runtime for an ArduCopter port to Baochip-1x: bare metal + RTOS, or Xous

Date: 2026-11-11. Scope: facts for choosing between (A) bare metal with a small RTOS and
(B) a Xous userspace process. Nothing here was run on a board.

Sources:

- `AP:` = `third_party/ardupilot` (Copter-4.7.2, commit fb773567), paths relative to it.
- `XC:` = `third_party/xous-core` (xous-core, commit 0b8b7b8d), paths relative to it.
- `NOTE` = our own reading notes on the Xous and bare-metal run-time environments
  (2026-11-10, checked against xous-core at 0b8b7b8d; not part of this repository).
- URLs = fetched 2026-11-11.

Statements marked **(estimate)** are not measured.

## Summary

- ArduPilot needs a preemptive, fixed-priority RTOS with a microsecond clock and microsecond
  sleeps. It creates at least 7 threads at boot plus one per SPI/I2C bus and one per UART.
- Xous has no thread priorities, a 10 ms round-robin quantum, 1 ms sleep resolution with
  deliberately added jitter, no libc, and 872 KiB of flash for an app. The smallest
  ArduCopter 4.7.2 build for an STM32F405 is 856 KiB of Thumb-2 code with an FPU.
- Recommendation: (A), FreeRTOS on bare metal, using `AP_HAL_ESP32` as the template for the
  OS-facing classes. Main risk: bare metal has no key isolation, and an image signed with the
  developer key erases the chip secrets.

## 1. What AP_HAL requires from the OS

### Threads created by AP_HAL_ChibiOS

Priorities are ChibiOS levels (higher number wins). Stack sizes are bytes.

| Thread | Priority | Stack | Rate / wake-up | Source |
|---|---:|---:|---|---|
| monitor (watchdog, deadlock check) | 183 | 1024 | 10 ms sleep | `AP:libraries/AP_HAL_ChibiOS/Scheduler.h:25,84`, `Scheduler.cpp:109,418` |
| main, boosted while waiting for the IMU sample | 182 | 0x1C00 = 7168 (default `PROCESS_STACK`) | loop rate, 400 Hz for Copter | `Scheduler.h:42`, `Scheduler.cpp:182-213`, `hwdef/scripts/chibios_hwdef.py:972-977` |
| timer (1 kHz timer procs) | 181 | 1536 | 1000 us sleep | `Scheduler.h:27,64`, `Scheduler.cpp:118,355-365` |
| rcout | 181 | 512 | event driven | `Scheduler.h:28,68`, `Scheduler.cpp:127,376` |
| SPI bus thread, one per bus (IMU sampling runs here) | 181 | 1024 | per-device period in us | `Scheduler.h:52`, `Device.cpp:29-30,104-135` |
| UART thread, one per UART (unbuffered writes) | 60, or 181 | per driver | 1 kHz and events | `Scheduler.h:30,32`, `UARTDriver.cpp:113-138` |
| main, normal | 180 | as above | | `Scheduler.h:26` |
| CAN | 178 | | | `Scheduler.h:56` |
| rcin | 177 | 1024 | 1 ms / 20 ms sleeps | `Scheduler.h:46,72`, `Scheduler.cpp:136,525-530` |
| I2C bus thread, one per bus | 176 | 1024 | per-device period | `Scheduler.h:60`, `Device.cpp:104-135` |
| storage | 59 | 1024 | 10 ms / 1 ms sleeps | `Scheduler.h:33,80`, `Scheduler.cpp:153,622-630` |
| io (1 kHz io procs) | 58 | 2048 | 1000 us sleep | `Scheduler.h:34,76`, `Scheduler.cpp:144,559-573` |
| scripting | LOWPRIO | | | `Scheduler.h:36` |

Library code creates more threads through `hal.scheduler->thread_create()`; the mandatory one
for a logging build is `log_io` (`AP:libraries/AP_Logger/AP_Logger.cpp:1501`). The priority
classes the HAL must map are listed in `AP:libraries/AP_HAL_ChibiOS/Scheduler.cpp:684-703`.

### Which parts are hard real time

- **IMU sampling.** Each IMU backend registers a periodic callback with a period in
  microseconds on its bus thread (`Device.cpp:104-135`). The bus thread sleeps with
  microsecond resolution and runs at priority 181, above the main thread.
- **Main loop.** `AP_Scheduler::loop()` blocks in `AP::ins().wait_for_sample()`
  (`AP:libraries/AP_Scheduler/AP_Scheduler.cpp:353`); the wait uses
  `delay_microseconds_boost()`, which raises the main thread to 182 so that it runs as soon as
  the sample is ready (`Scheduler.cpp:201-213`).
- **Timer thread** at 1 kHz and **rcout** (DShot/PWM timing) at 181.
- Everything else (io, storage, UART at 60, logging) is best effort.

### How the EKF is scheduled today

- The EKF runs inside the main loop. `read_AHRS` is a fast task
  (`AP:ArduCopter/Copter.cpp:127,883-886`), it calls `ahrs.update()`, which calls
  `update_EKF3()` and `EKF3.UpdateFilter()` (`AP:libraries/AP_AHRS/AP_AHRS.cpp:505-510,731-754`),
  which loops over all cores (`AP:libraries/AP_NavEKF3/AP_NavEKF3.cpp:910-930`).
- There is no option to run the EKF in its own thread: no `thread` reference exists in
  `libraries/AP_NavEKF3` or `AP_AHRS.cpp` (grep, 2026-11-11).
- What does exist is the opposite split: Copter 4.7 can move the **rate controller** into its
  own thread at priority `PRIORITY_RCOUT` (`AP:ArduCopter/Copter.cpp:824-834`,
  `AP:ArduCopter/rate_thread.cpp:167`, parameter `FSTRATE_ENABLE`,
  `AP:ArduCopter/Parameters.cpp:1084-1094`). With it, the gyro-to-motor path keeps its timing
  while the main loop (EKF included) overruns. This is the existing mechanism that answers
  the "EKF update takes 6.5 ms" finding; it needs a preemptive priority scheduler.

### Other OS services

| Need | ChibiOS implementation | Source |
|---|---|---|
| Recursive mutex | `chMtxLock`, recursive enabled | `AP:libraries/AP_HAL_ChibiOS/Semaphores.cpp:25-73`, `hwdef/common/chconf.h:304,316` |
| Priority inheritance | Provided by ChibiOS mutexes; Linux HAL sets `PTHREAD_PRIO_INHERIT` explicitly | `AP:libraries/AP_HAL_Linux/Semaphores.cpp:12-15` |
| Binary semaphore, signal from ISR | `chBSemSignalI` | `Semaphores.cpp:97-134` |
| Microsecond clock | `AP_HAL::micros64()` from a 1 MHz, 32-bit, tickless system timer | `AP:libraries/AP_HAL_ChibiOS/system.cpp:352-387`, `hwdef/common/chconf.h:105,115` |
| Microsecond sleep | `chThdSleep` in 1 us ticks | `Scheduler.cpp:162-174` |
| Parameter storage | 15360 or 16384 bytes, flash pages or FRAM, written from the storage thread | `Storage.h:23-111`, `hwdef/scripts/chibios_hwdef.py:861-865,1228` |
| Dynamic threads | heap-allocated working areas | `Scheduler.cpp:716-730` |

The HAL object itself is 9 UARTs, I2C, SPI, AnalogIn, Storage, GPIO, RCInput, RCOutput,
Scheduler, Util, Flash and optional DSP/CAN (`AP:libraries/AP_HAL/HAL.h:24-57`).

## 2. Existing HALs as porting templates

| HAL | Lines (top dir / all) | OS it sits on | Notes |
|---|---:|---|---|
| AP_HAL_ChibiOS | 19657 / 32435 | ChibiOS RT + STM32 LLD | Reference implementation; tied to STM32 peripherals and the hwdef generator |
| AP_HAL_Linux | 17920 / 18337 | pthreads, `SCHED_FIFO` | `AP:libraries/AP_HAL_Linux/Scheduler.cpp:26-78` |
| AP_HAL_SITL | 8560 | host process | simulation only |
| AP_HAL_ESP32 | 7440 / 8195 | FreeRTOS via ESP-IDF | Scheduler 724 lines, Semaphores 173, Storage 299, UART 352, SPI 375, I2C 341, RCOutput 773 |
| AP_HAL_QURT | 3695 / 4286 | pthreads on QuRT | `AP:libraries/AP_HAL_QURT/Scheduler.cpp:13-44`; sensors and I/O are remote on another processor |
| AP_HAL_Empty | 876 | none | stubs; the skeleton to copy |

Line counts: `find <dir> -name '*.cpp' -o -name '*.h' -o -name '*.c' | xargs cat | wc -l`.

- **AP_HAL_ESP32 is the closest template.** Its OS use is small: 43 FreeRTOS calls in 10
  files, against 56 ESP-IDF driver includes in 23 files (grep counts). Thread set and
  priorities: `AP:libraries/AP_HAL_ESP32/Scheduler.h:76-97`, `Scheduler.cpp:84-123`. Mutexes
  are FreeRTOS recursive mutexes (`Semaphores.cpp:30-64`). The clock is `esp_timer_get_time()`
  (`system.cpp:48-50`). Sleeps shorter than one tick busy-wait (`Scheduler.cpp:217-224`).
  All peripheral classes call ESP-IDF drivers and would be rewritten for Baochip.
- **AP_HAL_ESP32 does not run on RISC-V ESP32 parts in 4.7.** The board list is
  `esp32*` and `esp32s3*` only (`AP:libraries/AP_HAL_ESP32/hwdef/`), both Xtensa; the only
  RISC-V mention is one `CONFIG_IDF_TARGET_ESP32C3` guard in `SdCard.cpp:37`. A pull request
  that adds C3/C6/P4 build support was closed without merging
  (https://api.github.com/repos/ArduPilot/ardupilot/pulls/32245: state closed, merged_at null).
  So there is no upstream precedent for ArduPilot on RV32.
- **ChibiOS has no RISC-V port in the main tree.** `os/common/ports` holds ARM, AVR, e200 and
  simulators only (https://api.github.com/repos/ChibiOS/ChibiOS/contents/os/common/ports).
  ChibiOS-Contrib has `RISCV-CLIC` and `RISCV-ECLIC`
  (https://api.github.com/repos/ChibiOS/ChibiOS-Contrib/contents/os/common/ports), written for
  the GD32VF103 interrupt controller, which Baochip does not have. Reusing AP_HAL_ChibiOS would
  also require a ChibiOS low-level driver set for every Baochip peripheral.
- **FreeRTOS has an official RV32 port that does not require a CLINT.**
  `configMTIME_BASE_ADDRESS` is set to 0 when the chip has no memory-mapped `mtime`, and the
  port then expects the application to supply `vPortSetupTimerInterrupt()` (weak symbol) and
  `freertos_risc_v_application_interrupt_handler`
  (https://raw.githubusercontent.com/FreeRTOS/FreeRTOS-Kernel/main/portable/GCC/RISC-V/port.c
  lines 45-46, 85, 127-183; `portASM.S` lines 74-75, 96-97, 305-336).
- **What the Baochip CPU provides.** The bare-metal runtime sets `mtvec` directly and enables
  only the machine external interrupt (`XC:baremetal/src/platform/bao1x/irq.rs:18,27`); the
  handler reads a pending mask and dispatches in software, TIMER0 being bit
  `utra::timer0::TIMER0_IRQ` (`irq.rs:188-190`). There is no CLINT/`mtime` in that code path
  and no hardware interrupt priorities or vectoring (`NOTE`). TIMER0 runs at the CPU
  clock, 350 MHz (measured, `dabao/README.md`). Consequence for FreeRTOS: tick and microsecond
  clock come from TIMER0 through the external-interrupt handler; the context switch itself
  uses `ecall`, which the port already handles. No RTOS port for Baochip exists today
  (`NOTE`).

## 3. Xous as host

| Need (section 1) | Xous on bao1x | Source |
|---|---|---|
| Fixed thread priorities | None; next thread is chosen round-robin | `XC:kernel/src/services.rs:1109,1299`; `NOTE` |
| Preemption | Timer0 forces a switch every 10 ms, and is off at boot | `XC:libs/bao1x-api/src/lib.rs:43`; `NOTE` |
| Sleep resolution | 1 ms (`TICKS_PER_MS = 1`) | `XC:services/xous-ticktimer/src/platform/bao1x/implementation.rs:1` |
| Sleep accuracy | The ticktimer adds random jitter to every sleep call on bao1x, as a glitch-attack countermeasure | `XC:services/xous-ticktimer/src/main.rs:161-165` |
| Mutex with priority inheritance | Mutexes are messages to the ticktimer server; no priorities exist to inherit | `XC:services/xous-ticktimer/src/main.rs:96-112` |
| Interrupts in userspace | `claim_interrupt`, one owner per line, all IRQs masked while a handler runs, no nesting | `XC:xous-rs/src/syscall.rs:198`; `NOTE` |
| Peripherals | UDMA (UART/SPI/I2C) and pins are owned by `bao1x-hal-service`, reached over IPC | `NOTE` |
| C/C++ runtime | No libc or newlib for the Xous target; the only C example (`services/ffi-test`) uses a hand-written mini-libc | `XC:services/ffi-test/Cargo.toml:18`; `NOTE` |
| Flash for the app | 0xDA000 = 872 KiB at RRAM offset 0x300000 | `XC:libs/bao1x-api/src/offsets/dabao.rs:25-27` |
| RAM for the app | Not documented; Xous free RAM on Dabao is unmeasured | `NOTE` |

Consequences:

- The ArduPilot thread model cannot be mapped onto Xous threads: a ready IMU or main thread
  can wait one or more 10 ms quanta, against a 2.5 ms loop period and a 1 ms sampling period.
- The only low-jitter execution context is a claimed interrupt handler, which cannot block
  or be preempted. Running the 400 Hz loop there would hold all interrupts masked for up to
  6.5 ms per EKF update (measured on the board) and leaves no way to preempt the EKF with the
  rate controller. This is an architectural mismatch, not a tuning problem (assessment).
- C++ ArduPilot would need its own libc, libm and libstdc++ subset built for the Xous target
  and linked into a Rust process, with `malloc` redirected to the Rust allocator
  (`NOTE`). No example of C++ in a Xous process exists in the tree.
- The 872 KiB app region is smaller than the expected image (section 4), so the Xous RRAM
  layout would have to change.

## 4. Memory fit

ArduCopter 4.7.2 official builds (same commit as our tree, fb773567), from the `image_size`
and `flash_total` fields of `arducopter.apj`
(https://firmware.ardupilot.org/Copter/stable-4.7.2/<board>/arducopter.apj):

| Board | MCU | Image | Flash available | Free |
|---|---|---:|---:|---:|
| KakuteF4 | STM32F405, 192 KiB RAM | 856 472 | 983 040 | 126 568 |
| MatekF405 | STM32F405 | 871 932 | 983 040 | 111 108 |
| Pixhawk1-1M | STM32F427, 1 MB limit | 965 264 | 1 032 192 | 66 928 |
| MatekH743 | STM32H743 | 1 550 452 | 1 703 936 | 153 484 |
| CubeOrangePlus | STM32H757 | 1 713 612 | 1 966 080 | 252 468 |

- The 1 MB boards get there with `minimize_fpv_osd.inc` / `minimize_features.inc` /
  `minimize_common.inc` (`AP:libraries/AP_HAL_ChibiOS/hwdef/KakuteF4/hwdef.dat:20,156`,
  `hwdef/include/`), and features gated on `HAL_PROGRAM_SIZE_LIMIT_KB`
  (`AP:libraries/AP_HAL/AP_HAL_Boards.h:153-158,211,402`). They keep EKF3 and one compiled
  baro/compass set.
- RAM: the F405 runs this build in 128 KiB + 64 KiB CCM
  (`AP:libraries/AP_HAL_ChibiOS/hwdef/scripts/STM32F405xx.py:20-22`). Baochip has 2 MiB.
- RV32IMAC soft-float size, our own data points: the benchmark blobs built from the same
  sources are 225 KiB (EKF3 + AP_DAL + AP_Math + RVfplib), 108 KiB (attitude control +
  motors) and 98 KiB (IMU front end) of payload (`dabao/out/*/blob.uf2`, payload = half the
  UF2 size). They share libraries, so they do not add up.
- **(estimate)** A minimized ArduCopter for rv32imac with soft-float is 1.0-1.4 MiB: the
  857 KiB Thumb-2 image, plus soft-float call sequences and library, plus lower code density.
  Not measured; a full link needs the HAL first.

| Runtime | Flash available | Fits a 1.0-1.4 MiB image (estimate) | RAM |
|---|---:|---|---|
| Bare metal | 0x60060000 to 0x603DA000 = 3.48 MiB (3560 KiB) (`XC:libs/bao1x-api/src/offsets/common.rs:10-16`) | Yes | 2 MiB, all usable |
| Xous app region | 872 KiB | No, without changing the layout | Unknown remainder of 2 MiB |

Not verified: whether boot1 limits the length of a signed bare-metal image (`NOTE`).
Our benchmark images already place code at 0x600A0000, beyond the 256 KiB default.

## 5. Security

No new primary source found.

- Bare metal is a single machine-mode address space: flight code and any keys share it
  (`NOTE`).
- Images signed with the developer key cause the chip secrets to be erased; real keys under
  bare metal need a boot chain signed for production (`NOTE`).

## Recommendation

(A) bare metal with FreeRTOS, with a new `AP_HAL_Baochip` that copies the OS-facing classes
from `AP_HAL_ESP32` (Scheduler, Semaphores, thread creation: about 900 lines) and writes the
peripheral classes against the Baochip registers, using the Rust `bao1x-hal` and the
community C SDK (https://github.com/armstrongsubero/dabao-sdk) as references.

Reasons, in order: ArduPilot's scheduling model needs fixed priorities and microsecond
sleeps, which Xous does not have; the existing fast-rate thread solves the EKF peak problem
only on a preemptive priority scheduler; the image does not fit the Xous app region; there is
no C++ runtime for Xous.

Main risk: no key isolation on the flight chip. If keys must stay isolated, the fallback is
the two-chip split (a Baochip running Xous as the secure element next to the flight
processor), not ArduPilot inside Xous.

Second risk: the size and cost of the peripheral drivers (UDMA SPI/UART/I2C, DShot on BIO,
RRAM parameter storage) are unmeasured; this is the bulk of the port.

## Measurements on the board and decision (2026-11-11)

One Dabao board, CPU 350 MHz. The Xous figures come from a test app that takes over TIMER0; that app and the
I/O timing report scripts are not part of this repository.

| Measurement | Bare metal | Xous userspace |
|---|---:|---:|
| Timer expiry to interrupt handler, idle (mean / max) | 0.55 / 0.63 us | 5.3 / 29 us |
| Same, with a soft-float load running (mean / max) | 0.72 / 0.97 us | 5.6 / 33 us |
| Timer expiry to a woken thread running, idle (mean / max) | 2.0-2.2 / 2.2 us (FreeRTOS) | 23 / 119 us |
| Same under load (mean / max) | 2.0-5.1 / 6.9 us (FreeRTOS, EKF3 + main-loop stand-in below; 2.0-4.9 / 7.2 us in the first run of 2026-11-11, the EKF workload's GPS data has changed since) | stock 10 ms preemption: 4.7-5.8 ms / 9.5-19.4 ms; reschedule at every interrupt: 31-42 us / 0.12-1.04 ms |

- Under Xous with stock scheduling, a thread woken by an interrupt waits on average about
  5 ms and up to 19 ms while another thread or process computes. ArduCopter's loop period
  is 2.5 ms, so this cannot work.
- Requesting a reschedule from the handler at every interrupt brings the typical wake-up
  to about 30-40 us, but the worst case seen is 1 ms at 1 kHz, 3% of wake messages were
  refused at 8 kHz with stock scheduling, and the run with both loads at 8 kHz with
  per-interrupt rescheduling hung the board (no output, no self-reset). The interrupt
  cost, message round-trip and SPI parts of the Xous test therefore did not run.
- Bare metal: interrupt jitter 0.43 us worst case under an EKF3 load; an ICM-42688-shaped
  SPI read (1+14 bytes at 16.6 MHz) takes 9.8 us, about 4 us of it CPU time with DMA; a
  DShot600 frame for four motors from one BIO core costs 1.0 us of CPU and reads back
  correctly through a second BIO core.
- Not verified without external instruments: the SPI waveform on the pin above 1.56 MHz,
  data integrity with a real sensor, DShot levels into a real ESC, a gyro data-ready
  interrupt, and a thread wake-up from a peripheral interrupt (only TIMER0 was used).

Decision: bare metal with FreeRTOS and a new `AP_HAL_Baochip`. Xous is ruled out by
scheduling (no priorities, measured wake-up latency), by size (872 KiB app region) and by
the missing C++ runtime. The cost is the known one: no key isolation on the flight chip.

FreeRTOS on the board (2026-11-11, `dabao/freertos/`, `dabao/out/freertos/report.md`):
FreeRTOS-Kernel V11.3.3, official RV32 port unmodified (`configMTIME_BASE_ADDRESS` 0, own
timer setup and external-interrupt handler), running inside a blob that takes over `mtvec`.
Eight runs of at least 100,000 interrupts at 1 and 8 kHz, no wake-up missed. Task switch
0.79 us; interrupt + wake-up + switch back 4.0-4.7 us (3.2% of the CPU at 8 kHz);
priority inheritance works; kernel code about 14.6 KiB. Gaps for a real port: one
external interrupt line without priorities or nesting (needs a dispatcher for the 20
event arrays), and TIMER0 is the only general timer with an interrupt, so tick, sampling
and timebase share it. The USB console interrupt (about 6 us with interrupts off) was
masked during the runs.

## AP_HAL_Baochip skeleton on the board (2026-11-11)

`ap_hal_baochip/` (out of tree; see its README): Scheduler, semaphores, clock, console and
panic on FreeRTOS; everything else is still AP_HAL_Empty. Run with
`dabao/host/cycle.sh ap-hal/<selftest|loop|rate> <port>`; reports in `dabao/out/ap-hal/`.
All three ran to completion on the board and EKF3's STATE lines are identical to the emulator.

Self-test (re-run 2026-11-12 after the review fixes): all 17 scheduler, lock and clock
checks pass; 1 kHz timer process interval error under 0.6 us; `delay_microseconds` sleeps
to the first 10 kHz tick at or after the time asked for, so it never returns early and is
up to 105 us late (it rounded to the nearest tick before, -45 to +57 us, which let a
driver's minimum wait end up to 50 us early).

ArduCopter 400 Hz loop with simulated sensors, one EKF3 core, complete 110 s flight. The
figures are those of the re-run of 2026-11-12 after the review fixes; where the run of
2026-11-11 differed it follows in brackets:

| | EKF3 in the main loop, rate control in the main loop | Rate control in its own thread at 1 kHz |
|---|---:|---:|
| Idle share of the CPU | 55.2% (56.0%) | 40.5% (41.4%) |
| Main loop period in flight, p50 / p99 / max | 2.51 / 7.64 / 8.00 ms (2.51 / 7.54 / 7.90) | 2.51 / 9.78 / 10.42 ms (2.51 / 9.67 / 10.06) |
| Flight loops with more than 2.5 ms of work | 6.3% (5.9%) | 13.8% (11.8%) |
| EKF3 step, max | 7.2 ms (7.1) | 9.6 ms (9.5), preempted by the rate thread |
| IMU sample interval error, p99 / max | 246 / 254 us (239 / 250) | 53 / 57 us (47 / 55) |
| Rate thread period error while EKF3 runs, min / max | not applicable | -48 / +20 us (-46 / +18) |
| Rate thread period error over the whole flight, min / p99.9 / max | not applicable | -60 / +53 / +58 us (-534 / +49 / +544: one pair at start-up, which the statistics no longer include) |
| Gyro sample ready to rate thread running, mean / max | not applicable | 46 / 62 us (45 / 60) |
| Rate controller + motor output per sample | in the main loop | 184 us (20.7% of the CPU; 181 us, 20.2%) |

The differences are within what the fixes add: the interrupt dispatcher times itself (the
tick handler takes 0.7 to 0.8 us of the processor's time per tick in these tests, and that
figure is now listed), the test's world pause really stops the clock, and delays end on
the first tick after their time instead of the nearest.

- With everything in the main loop, the gyro-to-motor path is late by up to 5.5 ms on
  about 6% of flight loops. With the rate thread, that path keeps its 1 kHz cadence to
  within about 60 us over the whole flight (20 us while an EKF3 update runs), and only attitude targets and the EKF slip.
- Limits: the controller is open loop (attitude comes from the true trajectory, EKF3 runs
  for cost and result only), so whether the vehicle flies acceptably with a main loop that
  slips to 10 ms is not shown. The rate thread is a minimal version of Copter 4.7's. The
  test stops the clock while it computes the next simulated sensor frame. No peripheral
  drivers exist. The first board run of the loop test hung; the suspected cause (interrupts
  enabled for one instruction only) was widened and the three runs then completed, which
  is consistent with that cause but does not prove it.

## First peripheral classes on the board (2026-11-11)

`ap_hal_baochip/` now has `SPIDevice` (SPIM2, PC0-PC3, completion from the end-of-transfer
interrupt, per-bus thread with periodic callbacks) and `RCOutput` (DShot300/600 for four
motors on PB1-PB4 from one BIO core). Run with
`dabao/host/cycle.sh ap-hal/<drivers|rate-dshot> <port>`. Nothing was wired to the board.

| Measurement on the board, re-run 2026-11-12 (2026-11-11 in brackets) | mean | max |
|---|---:|---:|
| `transfer()` of 1+14 bytes at 16.6 MHz, whole call | 18.5 us (17.5) | 25.3 us (22.6) |
| `transfer_fullduplex()` of 257 bytes, whole call | 150 us (149) | 157 us (154) |
| End-of-transfer interrupt to the waiting thread running | 3.0 us (2.5) | 9.4 us (7.7) |
| 1 kHz periodic callback interval error, EKF3 running below | 0.0 us | 6.2 us (5.2) |
| cork + 4 writes + push, CPU time | 7.3 us (4.9) | 9.2 us (17.4) |
| Gyro sample time stamp to first DShot edge, complete flight | 237 us (236) | 263 us (262) |

- The interrupt path is about 0.5 us longer, which is what the dispatcher's timing of
  itself is estimated to cost; the
  push is 2.4 us longer because it takes a lock, which the main thread and the rate thread
  need when both send. The polled bare-metal figure of 9.8 us for the 1+14 byte read does
  not contain the 2.0 us that copying the received bytes out costs; the gyro-to-DShot
  figure starts at a software time stamp and contains neither the sensor read nor the
  pick-up from the sensor's FIFO.
- DShot frames written through `RCOutput` decode correctly (CRC included) on a second BIO
  core; over a complete flight 117,049 frames were sent and none lost. A command that comes
  while the frame before is on the pins now waits for the pins (at most 56 us) instead of
  being dropped: four writes without cork and two pushes back to back each put every frame
  on the pin, the last with the newest values. In the whole-vehicle run 6 of 40,282 frames
  waited; before the fix those 6 were dropped. ArduPilot's real Invensensev3 probe runs
  against the bus and fails cleanly with no sensor attached.
- The SPI data path is now checked in the twin, whose MISO is wired to MOSI: offsets,
  lengths and the in-place forms of every transfer call. `transfer(buf, n, buf, n)` clocked
  2n bytes and now clocks n, as on ChibiOS. On the board, with nothing connected, only the
  number of bytes clocked can be checked.
- One of the three `drivers` runs of 2026-11-12 hung in its first SPI test, in the host's
  UDMA driver (`Spim::txrx_await`, waiting for a transfer to end that never did); the port's
  hang guard ended it after 30 s. The same binary passed when run again. Not explained.
- A hardware watchdog guard now returns the board to boot1 when a test hangs.
- Limits: the register sequences live in the Rust host of the benchmark image behind a
  function table (`port/io_host.h`), not in the HAL, so the HAL is not standalone yet.
  8 kHz callbacks are served on the 10 kHz tick grid (single intervals off by up to 81 us).
  Unverified: data from a real sensor, the SPI waveform, a data-ready interrupt, DShot into
  an ESC. Wiring for an ICM-42688 breakout: PC0 SCLK, PC1 SDI, PC2 SDO, PC3 CS.

## Whole ArduCopter on the board (2026-11-12)

The whole Copter-4.7.2 vehicle, unmodified, links against `ap_hal_baochip` and runs inside
`AP_Scheduler::loop()` on one Dabao board (`ap_hal_baochip/build.sh copter`,
`dabao/host/cycle.sh ap-hal/copter <port>`, reports in `dabao/out/ap-hal/copter*/`).
IMU, baro and compass are simulated backends, GPS is u-blox bytes parsed by the real driver,
the ground station is a simulated MAVLink peer, storage is RAM-backed, the log goes to a flash
model that discards pages. The vehicle arms with arming checks on and stays armed through a
110 s prescribed flight (Stabilize, then Loiter). The flight is open loop: controller cost is
real, controller commands do not move the vehicle.

The numbers below are those of the second run of the day, after three reviews of the HAL,
the simulated world and the measurement and the fixes that followed (`ap_hal_baochip/README.md`
lists them). Where a number of the first run changed it is given as first → second.

Size, from the linker map:

| | 1 MiB feature set (`copter`) | ArduPilot defaults (`copter-full`) |
|---|---:|---:|
| Image (text + rodata + data) | 1022.6 → 1025.4 KiB | 1431.0 → 1433.6 KiB |
| RAM at end of flight (data + bss + heap, stacks included) | 212 → 216 KiB | 228 → 232 KiB |
| Share of the 3560 KiB of RRAM a bare-metal image can use | 28.7 → 28.8% | 40.2 → 40.3% |

SRAM is 2048 KiB. The image includes about 18 KiB of test objects, and the RAM figure about
60 KiB of test scaffolding (32 KiB console buffer, 16 KiB bench stack, 12 KiB test bss);
AP_BLHeli and the JEDEC flash driver are not in the image. The growth is the test and the
HAL (more checks, the lock in `RCOutput`, interrupt timing) and, in RAM, EKF3's larger
sample buffer (see below).

CPU on the board, `copter`, one EKF3 core, 400 Hz loop, no rate thread:

| Phase | Idle | Loop rate | Period p99 / max | Periods over 3 ms |
|---|---:|---:|---|---:|
| Disarmed, EKF3 using GPS | 33.5 → 32.9% | 397.8 → 396.9 Hz | 3.09 / 3.94 → 3.12 / 3.96 ms | 1.2 → 1.3% |
| Armed, circling, Stabilize | 23.5 → 22.9% | 372.4 → 370.2 Hz | 8.19 / 8.54 → 8.27 / 8.67 ms | 5.5 → 6.1% |
| Armed, circling, Loiter | 12.6 → 11.9% | 356.5 → 352.4 Hz | 8.52 / 8.86 → 8.62 / 8.95 ms | 22.5 → 23.8% |

With the default feature set idle is 29.9 → 29.5% disarmed, 20.2 → 20.5% in Stabilize,
8.5 → 8.5% in Loiter.

Why they moved, by the size one would expect and not by separate measurements: the
interrupt dispatcher now times itself, which costs an estimated 0.5 us per tick (0.5% of
the processor; tick to woken thread 3.10 → 3.6 to 4.0 us in the `selftest` builds of the
day); EKF3 keeps 19 samples
instead of 9 (next paragraph); `RCOutput::push()` takes a lock (about 5 us per loop); the
test's world pause now really stops the clock (before, any lock taken inside the pause
turned interrupts back on and ticks got through); the main loop's wait for its IMU sample
ends on the first tick at or after the sample time, not on the nearest tick.

Per task: AP_Scheduler's own timing is wall time inside the task, including the timer
thread's 1 kHz work and the tick interrupts that fall into it, so the tasks add up to more
than the main thread ran (71.9% against 68.1% in Stabilize). Scaled to the main thread's run
time: `read_AHRS` 35.7% in Stabilize (wall 37.7%, peaks 7.8 ms), `update_flight_mode` 16.7%
in Stabilize and 29.4% in Loiter (wall 17.6% and 31.2%), rate controller 3.1%, motor output
4.4%, the other 56 tasks together about 8% (wall 8.6%). Timer thread (1 kHz IMU front end and
simulated sensors) 7.8%. The tick handler takes 0.9 us, 0.9% of the processor at 10 kHz; that
time is inside the thread figures, 0.1 to 0.3% of it inside idle.

The simulated world and the comparison were wrong in ways that did not change the cost but
did change how far the vehicle's estimate seemed to be from the truth. In the turns the
first report showed heading errors between -3.5 and +6.9 degrees, pitch errors up to 3.1
degrees and position errors up to 1.3 m; they are now 0.1 to 0.6 degrees, at most 0.1
degrees and under 0.3 m:

- The report compared the last telemetry message with the truth at the time of printing; a
  message is up to 0.26 s old. It now compares at the message's `time_boot_ms`.
- GPS fixes carried the state of the moment they arrived, but the u-blox driver assumes they
  are 0.22 s old and EKF3 dates them back. They are now 0.22 s old.
- EKF3 sizes its sample buffer when the filter first starts, with the lag AP_GPS reports at
  that moment. Before a receiver is detected that is the default 0.1 s, so the buffer held
  9 samples by the code's formula (about 110 ms; 19 for 0.22 s) and a fix could never be
  dated back by the 0.22 s the driver reports later. This is ArduPilot's behaviour on any board whose GPS is detected after the
  filter's first start; `GPS1_DELAY_MS 220` in the test's parameter defaults makes the lag
  known from the start. Found in the twin: with 0.22 s old fixes and without the parameter
  the heading was 3 to 5 degrees off the other way.
- The barometer reported ISA pressure at 25 degrees C, which this build's altitude formula
  reads 3.7% high; the pilot's sticks ignored Copter's 20 us dead zone; the world's frame
  number came from the clock, not from a count. All three corrected.

What this shows: flash and RAM are not a constraint. The processor is: the vehicle flies the
loop at 352-377 Hz instead of 400, and its own load figure reads 100% when armed. `read_AHRS`
costs 36% against 21.8% for the isolated EKF3 benchmark; the difference is not decomposed.

Not done: closed-loop flight, real sensor, RC receiver, real UART/I2C/flash. The rate thread
with the whole vehicle is the next section.

## Whole vehicle with the 1 kHz rate thread (2026-11-12)

The whole ArduCopter 4.7.2, unmodified, with Copter's own rate thread (`FSTRATE_ENABLE`,
`AP:ArduCopter/rate_thread.cpp`) taking every gyro sample of the simulated 1 kHz IMU, on board
The board. Builds: `ap_hal_baochip/build.sh copter-fastrate` and the same suffix on
`copter-ramcode`, `copter-tuned`, `copter-ramwide`; reports in
`dabao/out/ap-hal/copter*-fastrate*/report.md`. The cases without the rate thread were run
again on the same day with the same measuring code, so each "before" row below is a run of
its own.

**Answer.** On the ground every build holds 1 kHz: 1000 motor frames a second, 0.95 to
1.05 ms apart, 0.21 ms after their gyro sample, for 12 to 14 points of idle (`copter`: 32.7%
to 18.8%). In flight it depends on who decides the rate:

- Left to ArduPilot (`FSTRATE_ENABLE 1`, its default when on), the plain `copter` build does
  not hold 1 kHz: the thread sends 506 frames a second in Stabilize and 343 in Loiter, fewer
  than the main loop sends without it (352). `copter-tuned` sends 919 a second in Stabilize
  (84% of the time at 1 kHz) and 505 in Loiter.
- Told to stay at 1 kHz (`FSTRATE_ENABLE 3`), every build holds it in every phase, and the
  main loop pays: `copter` falls to 329 Hz in Stabilize and 297 Hz in
  Loiter with 8.7% and 2.2% idle; `copter-tuned` to 368 and 342 Hz with 13.1% and 3.1%.
- What fits with room: `copter-tuned` with the main loop at 200 Hz and the rate thread fixed
  at 1 kHz, the combination ArduPilot's board header names for the STM32F405. 1000 frames a
  second in every phase, the main loop at 200 Hz with a 99th-percentile period of 5.0 to
  5.4 ms, idle 39% on the ground, 29% in Stabilize, 21% in Loiter.

One iteration of the rate thread costs 191 us of the processor disarmed and 245 us armed
(163 and 210 us with its code in RAM), against 161 and 225 us for the same two tasks once
per main loop: at 1 kHz that is 19 to 25% of the processor instead of 6 to 8%.

Everything in this section is measured on the board unless it says otherwise.

### What makes the thread run (from the code)

- Compiled in when `AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED` is set, which is
  `HAL_INS_RATE_LOOP` and the harmonic notch code in a Copter build
  (`AP:libraries/AP_InertialSensor/AP_InertialSensor_rate_config.h`). ChibiOS sets
  `HAL_INS_RATE_LOOP` for H7, F7 and single-IMU F4 boards; this board's header has set it
  since the first HAL skeleton, and ArduPilot's `minimize` includes leave the notch code in,
  so the thread was in the `copter` image already (`Copter::rate_controller_thread`,
  1.5 KiB).
- Started by `Copter::one_hz_loop()` once `FSTRATE_ENABLE` is not 0: `thread_create()` with
  `PRIORITY_RCOUT` + 1, which is the level of the boosted main loop (FreeRTOS level 10
  here, 182 on ChibiOS), above the timer thread that samples the IMU.
- The thread turns on AP_InertialSensor's rate buffer. From then on
  `AP_InertialSensor_Backend::apply_gyro_filters()`, which every backend reaches through
  `_notify_new_gyro_raw_sample()`, pushes every N-th filtered sample of the primary gyro
  into an 8-deep buffer and signals a binary semaphore; the thread pops one sample, runs
  `rate_controller_run_dt()` and `motors_output()`, and waits again. The simulated IMU
  feeds it exactly as an SPI driver would, from the HAL's timer thread at 1 kHz.
- N starts at `FSTRATE_DIV`, limited to 1 ... round(gyro rate / main loop rate): with a
  1 kHz gyro and a 400 Hz loop 1, 2 or 3 (1000, 500, 333 Hz). A backend at the main loop's
  rate leaves only N = 1 at that rate; a rate thread faster than the main loop needs a
  faster backend.
- With `FSTRATE_ENABLE 1` the thread checks itself ten times a second. It raises N when
  more than two samples waited in the buffer for most of the last iterations, or when
  AP_Scheduler is adding extra time to the main loop (`get_extra_loop_us() > 0`), as long
  as the new rate stays above the measured main loop rate; it lowers N again after 0.1 s
  of iterations without extra loop time. 2 fixes N while armed, 3 always.
- With the thread running, `run_rate_controller_main()` only sets the controllers' loop
  time and `motors_output_main()` returns at once. Measured: 2.6 and 1.3 us per loop
  instead of 84 and 77 to 136 us, and no motor frame from the main thread in any phase.
- What the HAL has to give it: `thread_create()` at that priority, `HAL_BinarySemaphore`,
  locks that behave (next but one paragraph), and a motor output that two threads can
  push. `set_dshot_rate()` and `force_trigger_groups()` keep AP_HAL's empty defaults: this
  DShot driver sends a frame on every push.

### How it is measured

A probe stands between the vehicle and the HAL's motor output driver
(`ap_hal_baochip/copter/RateProbe.cpp`): it passes every call on and notes each push with the
thread that made it. The simulated IMU stamps each gyro sample when it has it and reads from
the rate buffer (private members, read only) whether the sample is queued for the thread,
skipped by N, or dropped. The rate thread answers the queued samples in order, one frame
each; the main loop answers the newest sample at the loop's start. "Gyro sample to motor
frame" ends when the push returns; checked against the DShot generator's own count for one
frame per phase and run (55 frames), the first edge leaves between 0.7 us before and 0.4 us
after that. The sample's stamp is software's, taken before the front end's filters; there is
no sensor read in it. The probe costs 3.4 to 4.1 us per push and 1.4 to 2.3 us per gyro
sample, inside the shares of the pushing thread and the timer thread: about 0.6% of the
processor at 1 kHz. With it and with the lock fix below, the cases without the rate thread read 0.2
to 0.6 points less idle than in `research/ahrs-cost.md` (`copter` 32.7 / 22.7 / 11.8% against
32.9 / 22.9 / 12.0%; `copter-tuned` 35.8 / 28.1 / 15.9% against 36.4 / 28.7 / 16.4%).

ArduPilot's own record is in each report's event list: "Rate CPU normal, rate set to
1000Hz" when the thread starts (5.8 s after boot), and "Rate CPU high, rate set to 499Hz"
/ "normal ... 999Hz" at every change (the number is the gyro rate as AP_InertialSensor
measures it, 999 or 1000).

### A HAL defect it found: inherited priority outlived its lock

In the first run about one frame a second left 0.5 to 1.5 ms after its gyro sample (36 of
57,500 frames in the measured phases; `dabao/out/ap-hal/copter-fastrate/before-lock-fix/`).
Each time the main thread had run for that long at FreeRTOS level 9, the timer thread's.
FreeRTOS takes an inherited priority away only when the thread has given back every mutex
it holds. The main loop holds AP_Scheduler's lock all loop long; when the timer thread
waited a moment for the IMU backend's lock, the main loop kept the timer thread's level
until the loop ended, and the timer thread, in the middle of handing over a gyro sample,
could not preempt it. The same held the IMU sampling up in every earlier whole-vehicle run;
nothing measured it there.

Fixed in `AP_HAL_Baochip/Semaphores.cpp`: a `take()` that has to wait counts itself per
lock and per priority level; `give()` of a lock that was waited for returns the thread to
its own priority unless a thread above that priority is waiting for some other lock. Two
new checks in `selftest` (19 in all, passing in the twin and on the board): the inherited
priority ends with the contended lock while a second lock is held and a thread of the
holder's own level waits for that one, and the same after the waiter gave up. Each was seen
to fail with its part of the fix taken out.

After the fix: 14 such frames in 700,234 (11 runs), 0.85 to 1.43 ms after their sample,
again with the main thread at level 9. Their cause is not found. In two runs with extra
recording, the fix never left a priority in place and no such frame occurred.

### Before and after, ArduPilot deciding the rate, and the rate fixed

Idle and thread columns are shares of the processor. "Share of time" is the part of the
phase the thread spent at N = 1 / 2 / 3. Frame period and latency are of the thread that
sends the motor frames: the main loop in the rows without `fastrate`. `-x-fixed` is
`FSTRATE_ENABLE 3`; `-x-tuned` adds `EK3_MAG_CAL 2` to the wide-RAM build.

| Phase | Case | Idle | Main loop (Hz) | Loop period p50 / p99 / max (ms) | Motor frames per second | Share of time at 1000 / 500 / 333 Hz (%) | Frame period min / p50 / p99 / max (us) | Gyro sample to motor frame mean / p99 / max (us) | Rate thread | Main thread | Timer thread |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ground | `copter` | 32.7% | 397 | 2.51 / 3.14 / 3.98 | 397 |  | 2196 / 2510 / 3150 / 4064 | 743 / 1170 / 1244 |  | 57.4% | 8.0% |
| ground | `copter-fastrate` | 18.8% | 391 | 2.51 / 3.87 / 4.84 | 1000 | 100 / 0 / 0 | 952 / 1000 / 1040 / 1049 | 207 / 215 / 222 | 19.1% | 50.6% | 10.2% |
| ground | `copter-fastrate-x-fixed` | 18.8% | 391 | 2.51 / 3.91 / 4.87 | 1000 | 100 / 0 / 0 | 960 / 1000 / 1040 / 1044 | 209 / 230 / 242 | 19.2% | 50.4% | 10.2% |
| ground | `copter-ramcode` | 35.9% | 398 | 2.51 / 2.97 / 3.80 | 398 |  | 2146 / 2510 / 2970 / 3798 | 708 / 1170 / 1243 |  | 54.2% | 8.0% |
| ground | `copter-ramcode-fastrate` | 21.6% | 394 | 2.51 / 3.59 / 4.87 | 1000 | 100 / 0 / 0 | 959 / 1000 / 1040 / 1046 | 210 / 225 / 244 | 19.3% | 47.2% | 10.4% |
| ground | `copter-tuned` | 35.8% | 398 | 2.51 / 2.95 / 3.74 | 398 |  | 2188 / 2510 / 2960 / 3754 | 716 / 1170 / 1248 |  | 54.2% | 8.0% |
| ground | `copter-tuned-fastrate` | 21.6% | 394 | 2.51 / 3.61 / 4.79 | 1000 | 100 / 0 / 0 | 952 / 1000 / 1040 / 1051 | 211 / 235 / 245 | 19.3% | 47.3% | 10.3% |
| ground | `copter-tuned-fastrate-x-fixed` | 21.7% | 394 | 2.51 / 3.60 / 4.83 | 1000 | 100 / 0 / 0 | 952 / 1000 / 1040 / 1049 | 211 / 230 / 245 | 19.3% | 47.1% | 10.3% |
| ground | `copter-ramwide` | 40.4% | 399 | 2.51 / 2.81 / 3.63 | 399 |  | 2163 / 2510 / 2830 / 3639 | 687 / 1145 / 1205 |  | 51.0% | 6.8% |
| ground | `copter-ramwide-fastrate` | 28.4% | 396 | 2.51 / 3.29 / 4.50 | 1000 | 100 / 0 / 0 | 955 / 1000 / 1040 / 1047 | 175 / 180 / 188 | 16.3% | 45.2% | 8.4% |
| ground | `copter-ramwide-fastrate-x-tuned` | 28.5% | 396 | 2.51 / 3.26 / 4.47 | 1000 | 100 / 0 / 0 | 953 / 1000 / 1040 / 1047 | 177 / 190 / 204 | 16.4% | 45.0% | 8.4% |
| ground | `copter-ramwide-fastrate-x-tuned-fixed` | 28.4% | 396 | 2.51 / 3.27 / 4.47 | 1000 | 100 / 0 / 0 | 832 / 1000 / 1040 / 1162 | 175 / 180 / 337 | 16.3% | 45.2% | 8.4% |
| Stabilize | `copter` | 22.7% | 370 | 2.51 / 8.28 / 8.65 | 370 |  | 2134 / 2510 / 8290 / 8661 | 770 / 1265 / 1322 |  | 68.1% | 8.0% |
| Stabilize | `copter-fastrate` | 18.4% | 356 | 2.52 / 9.46 / 11.52 | 506 | 1 / 99 / 0 | 963 / 2000 / 2040 / 2057 | 261 / 270 / 281 | 12.8% | 58.3% | 9.3% |
| Stabilize | `copter-fastrate-x-fixed` | 8.7% | 329 | 2.60 / 11.66 / 11.66 | 1000 | 100 / 0 / 0 | 443 / 1010 / 1030 / 2087 | 260 / 285 / 1329 | 24.4% | 55.7% | 10.2% |
| Stabilize | `copter-ramcode` | 25.8% | 373 | 2.51 / 8.10 / 8.47 | 373 |  | 2319 / 2510 / 8120 / 8497 | 811 / 1245 / 1318 |  | 64.7% | 8.1% |
| Stabilize | `copter-ramcode-fastrate` | 14.0% | 344 | 2.56 / 11.36 / 11.36 | 856 | 71 / 29 / 0 | 326 / 1010 / 2030 / 2180 | 264 / 295 / 1422 | 21.2% | 53.6% | 10.1% |
| Stabilize | `copter-tuned` | 28.1% | 395 | 2.51 / 3.75 / 4.65 | 395 |  | 2267 / 2510 / 3760 / 4650 | 810 / 1230 / 1309 |  | 62.2% | 8.1% |
| Stabilize | `copter-tuned-fastrate` | 14.7% | 371 | 2.51 / 4.94 / 6.39 | 919 | 84 / 16 / 0 | 412 / 1010 / 2020 / 2088 | 264 / 290 / 1352 | 22.7% | 51.2% | 10.2% |
| Stabilize | `copter-tuned-fastrate-x-fixed` | 13.1% | 368 | 2.53 / 4.98 / 5.96 | 1000 | 100 / 0 / 0 | 344 / 1010 / 1050 / 2147 | 264 / 290 / 1407 | 24.6% | 50.8% | 10.3% |
| Stabilize | `copter-ramwide` | 29.9% | 375 | 2.51 / 7.87 / 8.22 | 375 |  | 2193 / 2510 / 7880 / 8256 | 722 / 1205 / 1269 |  | 61.7% | 6.8% |
| Stabilize | `copter-ramwide-fastrate` | 17.5% | 355 | 2.51 / 10.09 / 10.42 | 988 | 98 / 2 / 0 | 527 / 1010 / 1990 / 2049 | 224 / 235 / 1006 | 20.7% | 52.1% | 8.5% |
| Stabilize | `copter-ramwide-fastrate-x-tuned` | 18.9% | 386 | 2.51 / 4.35 / 5.64 | 1000 | 100 / 0 / 0 | 292 / 1010 / 1040 / 2028 | 225 / 235 / 1272 | 21.0% | 50.3% | 8.5% |
| Stabilize | `copter-ramwide-fastrate-x-tuned-fixed` | 18.9% | 385 | 2.51 / 4.36 / 5.29 | 1000 | 100 / 0 / 0 | 957 / 1010 / 1030 / 1039 | 225 / 235 / 240 | 21.0% | 50.3% | 8.6% |
| Loiter | `copter` | 11.8% | 352 | 2.51 / 8.63 / 8.93 | 352 |  | 2297 / 2510 / 8680 / 9011 | 748 / 1240 / 1320 |  | 79.0% | 8.1% |
| Loiter | `copter-fastrate` | 10.6% | 346 | 2.52 / 9.33 / 10.19 | 343 | 0 / 6 / 94 | 1955 / 3000 / 3040 / 3059 | 266 / 295 / 308 | 8.8% | 70.5% | 9.0% |
| Loiter | `copter-fastrate-x-fixed` | 2.2% | 297 | 2.78 / 12.60 / 12.60 | 1000 | 100 / 0 / 0 | 954 / 1000 / 1030 / 1050 | 263 / 290 / 305 | 24.6% | 61.9% | 10.3% |
| Loiter | `copter-ramcode` | 14.9% | 359 | 2.51 / 8.39 / 8.82 | 359 |  | 2119 / 2510 / 8430 / 8817 | 773 / 1245 / 1322 |  | 75.8% | 8.2% |
| Loiter | `copter-ramcode-fastrate` | 10.3% | 346 | 2.53 / 9.73 / 11.87 | 505 | 1 / 99 / 0 | 958 / 2010 / 2040 / 2046 | 268 / 290 / 307 | 13.0% | 66.2% | 9.4% |
| Loiter | `copter-tuned` | 15.9% | 384 | 2.51 / 4.12 / 5.05 | 384 |  | 2112 / 2510 / 4130 / 5048 | 751 / 1260 / 1312 |  | 74.7% | 8.2% |
| Loiter | `copter-tuned-fastrate` | 11.7% | 372 | 2.52 / 4.50 / 5.97 | 505 | 1 / 99 / 0 | 973 / 2010 / 2040 / 2048 | 265 / 275 / 285 | 12.9% | 64.7% | 9.5% |
| Loiter | `copter-tuned-fastrate-x-fixed` | 3.1% | 342 | 2.62 / 5.74 / 6.90 | 1000 | 100 / 0 / 0 | 943 / 1000 / 1030 / 1059 | 264 / 275 / 287 | 24.8% | 60.6% | 10.5% |
| Loiter | `copter-ramwide` | 18.9% | 369 | 2.51 / 8.14 / 8.49 | 369 |  | 2138 / 2510 / 8180 / 8527 | 718 / 1210 / 1265 |  | 73.2% | 6.8% |
| Loiter | `copter-ramwide-fastrate` | 15.7% | 357 | 2.51 / 9.18 / 10.45 | 505 | 1 / 99 / 0 | 972 / 2000 / 2030 / 2043 | 227 / 235 / 242 | 11.0% | 64.4% | 7.9% |
| Loiter | `copter-ramwide-fastrate-x-tuned` | 16.5% | 385 | 2.51 / 4.25 / 5.41 | 527 | 5 / 95 / 0 | 959 / 2000 / 2030 / 2036 | 227 / 235 / 239 | 11.5% | 63.0% | 7.9% |
| Loiter | `copter-ramwide-fastrate-x-tuned-fixed` | 8.8% | 363 | 2.56 / 4.74 / 5.90 | 1000 | 100 / 0 / 0 | 955 / 1000 / 1040 / 1047 | 227 / 235 / 240 | 21.2% | 60.4% | 8.6% |

- **Cost on the ground** (`copter` to `copter-fastrate`): rate thread +19.1 points, timer
  thread +2.2 (8.0 to 10.2%: the hand-over of each sample, a lock, a signal and two thread
  switches), main thread -6.8 (57.4 to 50.6%), idle -13.9.
- **Latency**: from 0.69 to 0.81 ms mean and 1.21 to 1.32 ms worst with the rate controller
  in the main loop to 0.21 ms (disarmed) and 0.26 to 0.27 ms (armed) mean, 0.22 to 0.31 ms
  worst, apart from the rare frames above. With the thread's code in RAM 0.18 and 0.23 ms.
  The isolated test of 2026-11-11 (rate controller alone beside EKF3) had 0.237 ms mean,
  0.263 ms worst.
- **Frame period at 1 kHz**: 943 to 1059 us in the phases without one of the rare frames
  (error -57 to +59 us), 99th percentile 1030 to 1050 us. One ground phase of one run had
  832 to 1162 us, with one frame 0.34 ms after its sample. This is taken where the frame
  leaves, so it contains the variation of the thread's own work; the isolated test took it
  where the thread wakes (-60 to +58 us).
- **No sample was dropped and none waited** in any run: the buffer never held a second
  sample when the next arrived. The thread itself keeps up at 1 kHz.
- **Why ArduPilot lowers the rate all the same**: AP_Scheduler adds extra loop time whenever
  tasks miss their turn, which the EKF's long steps cause in flight with or without the
  rate thread (`copter` without it: up to 250 us in Loiter). The thread reads that as "CPU
  high". How long it then stays at each rate differs from run to run: in four runs of
  `copter-fastrate` on the day (the first three with earlier versions of the probe and of
  the lock fix) the Stabilize phase had 51%, 15%, 45% and 1% of its time at 1 kHz.
- **Fixed at 1 kHz** the thread takes 24.4 to 24.8% armed whatever the main loop does, and
  the main loop gets what is left: AP_Scheduler's extra loop time reaches 1100 us in Loiter
  on `copter` (mean 800) and 700 us on `copter-tuned`.
- The free speed-up alone (`copter-ramcode`) does not change the picture: 856 frames a
  second in Stabilize, 505 in Loiter, the main loop at 344 to 346 Hz.

### Lower rate, slower main loop

| Phase | Case | Idle | Main loop (Hz) | Loop period p50 / p99 / max (ms) | Motor frames per second | Share of time at 1000 / 500 / 333 Hz (%) | Frame period min / p50 / p99 / max (us) | Gyro sample to motor frame mean / p99 / max (us) | Rate thread | Main thread | Timer thread |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ground | `copter-fastrate-x-div2` | 28.1% | 396 | 2.51 / 3.33 / 4.39 | 500 | 0 / 100 / 0 | 1942 / 2010 / 2030 / 2051 | 208 / 215 / 215 | 9.9% | 51.0% | 9.3% |
| ground | `copter-tuned-fastrate-x-div2` | 31.4% | 397 | 2.51 / 3.18 / 4.37 | 500 | 0 / 100 / 0 | 1950 / 2000 / 2040 / 2044 | 212 / 230 / 243 | 10.0% | 47.3% | 9.4% |
| ground | `copter-tuned-fastrate-x-loop_200hz` | 39.0% | 200 | 5.00 / 5.00 / 5.00 | 1000 | 100 / 0 / 0 | 966 / 1010 / 1027 / 1027 | 206 / 215 / 218 | 19.0% | 29.9% | 10.2% |
| Stabilize | `copter-fastrate-x-div2` | 18.5% | 356 | 2.52 / 9.49 / 9.89 | 500 | 0 / 100 / 0 | 794 / 2010 / 2040 / 3183 | 262 / 270 / 1428 | 12.7% | 58.3% | 9.2% |
| Stabilize | `copter-tuned-fastrate-x-div2` | 23.2% | 390 | 2.51 / 4.13 / 5.43 | 500 | 0 / 100 / 0 | 1940 / 2000 / 2050 / 2055 | 268 / 290 / 307 | 12.9% | 53.1% | 9.3% |
| Stabilize | `copter-tuned-fastrate-x-loop_200hz` | 29.1% | 200 | 5.01 / 5.03 / 5.30 | 1000 | 100 / 0 / 0 | 964 / 1010 / 1020 / 1031 | 260 / 275 / 285 | 24.3% | 34.7% | 10.3% |
| Loiter | `copter-fastrate-x-div2` | 7.5% | 337 | 2.58 / 9.90 / 10.58 | 500 | 0 / 100 / 0 | 1951 / 2010 / 2040 / 2045 | 265 / 300 / 307 | 12.7% | 69.4% | 9.3% |
| Loiter | `copter-tuned-fastrate-x-div2` | 11.8% | 372 | 2.52 / 4.50 / 5.60 | 500 | 0 / 100 / 0 | 1948 / 2000 / 2049 / 2049 | 268 / 290 / 308 | 12.9% | 64.7% | 9.4% |
| Loiter | `copter-tuned-fastrate-x-loop_200hz` | 21.3% | 200 | 5.01 / 5.40 / 5.80 | 1000 | 100 / 0 / 0 | 971 / 1010 / 1027 / 1027 | 265 / 290 / 293 | 24.8% | 42.1% | 10.3% |

- **500 Hz fixed** (`FSTRATE_DIV 2`) costs 10% of the processor on the ground and 13%
  armed. On `copter-tuned` the main loop then runs at 397 / 390 / 372 Hz with 31 / 23 / 12%
  idle.
- **Main loop at 200 Hz, rate thread at 1 kHz** on `copter-tuned`: the only configuration
  measured that holds 1 kHz and its main loop rate in all phases, with 21% idle in Loiter.
  The price is that of the 200 Hz loop (`research/ahrs-cost.md`, section 6): attitude and
  position controllers and the EKF's prediction at half the rate. The estimate's largest
  errors in flight are 1.8 degrees of heading and 0.6 m here, against 0.4 to 1.5 degrees and
  0.2 to 0.4 m at 400 Hz.

### The vehicle still works

Every run finished the 110 s flight, armed through the ordinary arming checks at 60 s, and
reported EKF flags 0x033f (attitude, velocity and positions good) from 45 s to the end.
Largest difference between the vehicle's telemetry and the true flight from 65 s on (each
message against the truth at its own time stamp, sampled every 5 s):

| Case | EKF flags from 45 s | Armed from | Roll, pitch error max (deg) | Yaw error max (deg) | Position error max (m) | Finished |
|---|---|---:|---:|---:|---:|---|
| `copter` | 0x033f | 65.0 | 0.1 | 0.7 | 0.2 | yes |
| `copter-ramcode` | 0x033f | 65.0 | 0.2 | 0.5 | 0.2 | yes |
| `copter-tuned` | 0x033f | 65.0 | 0.1 | 0.4 | 0.2 | yes |
| `copter-ramwide` | 0x033f | 65.0 | 0.1 | 0.7 | 0.3 | yes |
| `copter-fastrate` | 0x033f | 65.0 | 0.1 | 0.7 | 0.3 | yes |
| `copter-ramcode-fastrate` | 0x033f | 65.0 | 0.2 | 1.0 | 0.4 | yes |
| `copter-tuned-fastrate` | 0x033f | 65.0 | 0.1 | 0.8 | 0.3 | yes |
| `copter-ramwide-fastrate` | 0x033f | 65.0 | 0.1 | 0.6 | 0.2 | yes |
| `copter-fastrate-x-fixed` | 0x033f | 65.0 | 0.1 | 1.5 | 0.4 | yes |
| `copter-tuned-fastrate-x-fixed` | 0x033f | 65.0 | 0.1 | 0.7 | 0.3 | yes |
| `copter-fastrate-x-div2` | 0x033f | 65.0 | 0.2 | 0.8 | 0.4 | yes |
| `copter-tuned-fastrate-x-div2` | 0x033f | 65.0 | 0.1 | 0.9 | 0.3 | yes |
| `copter-tuned-fastrate-x-loop_200hz` | 0x033f | 65.0 | 0.1 | 1.8 | 0.6 | yes |
| `copter-ramwide-fastrate-x-tuned` | 0x033f | 65.0 | 0.1 | 0.9 | 0.3 | yes |
| `copter-ramwide-fastrate-x-tuned-fixed` | 0x033f | 65.0 | 0.1 | 0.8 | 0.4 | yes |

All runs: 6 DShot frames (5 in one run) waited for the frame before to leave the pins, at
start-up; none was skipped. Frames sent over the whole run: 40,283 to 41,582 without the
rate thread, 52,517 (500 Hz) to 104,634 (1 kHz throughout) with it.

RAM: 240 KiB at the end of the flight without the rate thread (216 KiB before the probe,
whose statistics are 16.5 KiB of bss, and the lock counters), 248 KiB with it. The thread's
stack is 4 KiB, of which 3.2 KiB were never used. Image 1031.3 KiB.

### What this does and does not show

- Measured, board: every figure in the tables; per-iteration times are the thread's CPU
  share divided by its rate.
- Twin (QEMU), functional only: each `-fastrate` image runs the flight, the rate thread
  sends 1000 frames a second and the main loop none; the twin's report fails the build
  otherwise. Its times mean nothing.
- Not verified: a real IMU (no SPI read, no FIFO, no data-ready interrupt in the path, and
  the sample's time is software's); gyro rates above 1 kHz (`INS_GYRO_RATE`), which the
  simulated backend does not offer; the harmonic notch, which is off by default and would
  run in the timer thread per sample; fast attitude logging (`LOG_BITMASK` attitude-fast
  makes the thread log every iteration); DShot as an ESC sees it (nothing is connected);
  closed-loop flight, so whether a vehicle flies well with the main loop at 300 to 370 Hz
  and the rate loop at 1 kHz is not shown; the cause of the 14 late frames.
- One difference from ChibiOS left as it is: FreeRTOS picks the next ready thread of a
  level in turn after a higher thread has run, so the rate thread and the boosted main loop
  (both level 10) can swap places where ChibiOS would resume the one that was running. No
  late frame was traced to it.

## Stress test: how representative is the simulated flight (2026-11-13)

Is the 110 s flight a normal case, or does it under-load the processor? It under-loads
it. The baseline is `copter-ramwide` (all main-loop code in RAM, the case to
report from now on, `ap_hal_baochip/README.md`), 400 Hz main loop, no rate thread. Six
kinds of load that a real quadcopter carries and the test did not were added one at a time
and then together, each switchable by parameters or one build switch, and measured on board
The board. Reports in `dabao/out/ap-hal/copter-ramwide*/report.md`.

**Answer.** With all six together the vehicle no longer holds 400 Hz in flight: 294 Hz in
Stabilize, 275 Hz in Loiter, with 6.7% and 2.5% idle (baseline: 376 and 371 Hz, 30.1% and
19.0%). On the ground it still runs 390 Hz with 21.9% idle (baseline 400 Hz, 40.5%). By far
the most expensive addition is the **second IMU with its second EKF3 core**, ArduPilot's
default on any board with two IMUs: alone it takes 11 to 17 points of idle and drops the
loop to 334 Hz in Stabilize and 306 Hz in Loiter. Everything else together costs 3 to 7
points (notch 2 to 3 in flight, fast logging 2, telemetry at 10 Hz on two links 1.5,
10 Hz GPS 0.5; Auto is lighter than Loiter). On top of that, the drivers that the
test cannot run without hardware are estimated at another 11 to 20 points (below), so on a
real board with this configuration the processor would be fully loaded in flight and the
main loop would run at roughly 250 Hz or less. The vehicle keeps working in every case:
EKF flags 0x033f from 45 s, estimate within 0.2 degrees roll/pitch, 1.1 degrees yaw and
0.3 m of the true flight.

### What was added, and how

| Item | Switch | What it does in the test |
|---|---|---|
| 1. Two IMUs, two EKF3 cores | `experiments/stress_imu2.parm`: `EK3_IMU_MASK 3` (ArduPilot's default) | a second simulated IMU backend at 1 kHz is probed when the mask asks for it (`copter/SimSensors.cpp`); EKF3 runs a core on each, each with its GSF yaw estimator (`EK3_GSF_RUN_MASK` 3); DCM stays one. `defaults.parm` now sets the mask to 1, which with one IMU is what every earlier case ran |
| 2. Harmonic notch | `stress_notch.parm` | throttle-based, 80 Hz at 0.35 throttle, 40 Hz wide, harmonics 1 and 2, double notch, on all IMUs (`INS_HNTCH_OPTS 9`): 4 notch filters per gyro sample per IMU, 8 with two IMUs, in the timer thread at 1 kHz |
| 3. Logging | `stress_log.parm` | `LOG_BITMASK 442367`: Copter's default (180222) plus attitude and IMU at loop rate, into the block backend and the flash model that discards pages |
| 4. Telemetry | `stress_mavlink.parm` | serial0: all streams at 10 Hz, the ground station's 4 Hz request ignored (`MAV1_OPTIONS 4`); serial1: a second link at 57600 baud with the same rates, whose far end takes what 57600 baud carries (`copter/SimPorts.cpp`, `SimGCS.cpp`) |
| 5. GPS at 10 Hz | `stress_gps10.parm`: `GPS1_RATE_MS 100` | the simulated receiver sends NAV-PVT every `GPS1_RATE_MS` (`copter/SimWorld.cpp`) |
| 6. Auto mission | build `copter-ramwide-auto` | the ground station uploads 8 waypoints 10 m up on the flight's circle plus a jump back, for ever, at 40 s and switches to Auto instead of Loiter at 88 s; the last phase is `flight_auto` |

The single items are `variant.sh copter-ramwide copter-ramwide-x-stress_<item>
experiments/stress_<item>.parm`; all together `copter-ramwide-stress` (on
`copter-ramwide-auto`, so with Auto) and `copter-ramwide-stress-loiter` (on
`copter-ramwide`, with Loiter); `variant.sh` now takes several parameter files.

### Measured, one at a time and together

Idle and threads are shares of the processor; loop period in ms; "extra" is the time
AP_Scheduler adds to the loop budget because tasks miss their turn (max / mean, us). The
last phase is Loiter except in the two Auto rows.

| Case | Phase | Idle | Main loop (Hz) | Period p50 / p99 / max | Periods over 3 ms | Main thread | Timer thread | `read_AHRS` CPU (est.) | `update_flight_mode` CPU (est.) | Extra loop time | Log (kB/s) | Telemetry serial0 (kB/s) |
|---|---|---:|---:|---|---:|---:|---:|---:|---:|---|---:|---:|
| baseline `copter-ramwide` | ground | 40.5% | 399.6 | 2.51 / 2.75 / 3.53 | 0.0% | 51.1% | 6.7% | 24.2% | 13.9% | 0 / 0 | 0 | 2.6 |
| | Stabilize | 30.1% | 375.6 | 2.51 / 7.83 / 8.15 | 3.8% | 61.6% | 6.7% | 31.8% | 15.2% | 0 / 0 | 14.4 | 2.6 |
| | Loiter | 19.0% | 370.6 | 2.51 / 8.12 / 8.45 | 6.1% | 73.2% | 6.8% | 31.5% | 27.4% | 100 / 0 | 16.6 | 2.7 |
| 1. two IMUs | ground | 25.2% | 394.1 | 2.51 / 3.16 / 3.99 | 2.7% | 62.4% | 10.9% | 36.2% | 13.5% | 100 / 1 | 0 | 2.7 |
| | Stabilize | 13.4% | 333.8 | 2.60 / 8.51 / 8.87 | 15.1% | 74.7% | 11.0% | 47.7% | 13.5% | 1700 / 1349 | 17.4 | 2.8 |
| | Loiter | 7.5% | 305.8 | 3.09 / 8.83 / 9.10 | 54.2% | 80.7% | 11.0% | 45.7% | 22.4% | 2250 / 1720 | 18.0 | 2.8 |
| 2. notch | ground | 40.0% | 399.5 | 2.51 / 2.78 / 3.02 | 0.0% | 51.4% | 6.9% | 24.1% | 13.9% | 0 / 0 | 0 | 2.6 |
| | Stabilize | 27.2% | 373.4 | 2.51 / 8.08 / 8.43 | 3.8% | 62.5% | 9.0% | 31.9% | 15.1% | 0 / 0 | 14.7 | 2.6 |
| | Loiter | 16.9% | 363.2 | 2.51 / 8.34 / 8.71 | 6.1% | 73.0% | 9.0% | 31.3% | 27.0% | 100 / 1 | 16.7 | 2.7 |
| 3. fast logging | ground | 40.4% | 399.9 | 2.51 / 2.74 / 2.86 | 0.0% | 51.2% | 6.6% | 24.1% | 14.1% | 0 / 0 | 0 | 2.6 |
| | Stabilize | 27.7% | 375.5 | 2.51 / 7.82 / 8.20 | 3.8% | 63.9% | 6.8% | 31.8% | 15.2% | 0 / 0 | 106.6 | 2.6 |
| | Loiter | 16.8% | 370.2 | 2.51 / 8.12 / 8.47 | 6.2% | 75.2% | 6.8% | 31.5% | 27.4% | 100 / 5 | 73.9 | 2.7 |
| 4. telemetry 10 Hz, two links | ground | 38.9% | 399.4 | 2.51 / 2.78 / 3.61 | 0.1% | 52.6% | 6.8% | 24.0% | 13.9% | 0 / 0 | 0 | 6.4 |
| | Stabilize | 28.7% | 375.6 | 2.51 / 7.83 / 8.14 | 3.8% | 63.0% | 6.8% | 31.8% | 15.2% | 0 / 0 | 14.4 | 6.6 |
| | Loiter | 17.6% | 369.9 | 2.51 / 8.12 / 8.50 | 6.2% | 74.6% | 6.8% | 31.5% | 27.3% | 100 / 0 | 16.5 | 6.6 |
| 5. GPS 10 Hz | ground | 39.9% | 399.9 | 2.51 / 2.76 / 2.76 | 0.0% | 51.6% | 6.7% | 24.5% | 14.1% | 0 / 0 | 0 | 2.6 |
| | Stabilize | 29.7% | 371.8 | 2.51 / 7.82 / 8.15 | 5.2% | 62.0% | 6.7% | 32.6% | 15.1% | 0 / 0 | 14.7 | 2.6 |
| | Loiter | 18.8% | 366.2 | 2.51 / 8.12 / 8.50 | 7.3% | 73.4% | 6.8% | 32.2% | 27.1% | 0 / 0 | 16.8 | 2.7 |
| 6. Auto (`copter-ramwide-auto`) | ground | 40.3% | 399.6 | 2.51 / 2.75 / 3.53 | 0.0% | 51.1% | 6.7% | 24.2% | 13.8% | 0 / 0 | 0 | 2.6 |
| | Stabilize | 30.0% | 375.6 | 2.51 / 7.84 / 8.22 | 3.8% | 61.6% | 6.8% | 31.8% | 15.2% | 0 / 0 | 14.4 | 2.6 |
| | Auto | 22.2% | 373.0 | 2.51 / 8.03 / 8.31 | 4.7% | 69.9% | 6.8% | 31.7% | 23.8% | 0 / 0 | 16.7 | 2.9 |
| all, Loiter (`copter-ramwide-stress-loiter`) | ground | 21.9% | 390.5 | 2.51 / 3.29 / 4.16 | 5.7% | 65.5% | 11.4% | 37.1% | 13.5% | 0 / 0 | 0 | 6.7 |
| | Stabilize | 6.7% | 293.6 | 3.10 / 9.11 / 9.44 | 54.9% | 76.9% | 15.5% | 46.9% | 11.4% | 3300 / 2412 | 50.6 | 6.9 |
| | Loiter | 2.5% | 274.5 | 3.45 / 9.46 / 9.75 | 57.7% | 81.1% | 15.5% | 44.4% | 20.2% | 3850 / 3139 | 51.4 | 6.9 |
| all, Auto (`copter-ramwide-stress`) | ground | 21.3% | 390.1 | 2.51 / 3.32 / 4.12 | 5.7% | 66.0% | 11.5% | 37.3% | 13.9% | 0 / 0 | 0 | 6.7 |
| | Stabilize | 6.6% | 293.6 | 3.10 / 9.13 / 9.45 | 55.2% | 76.9% | 15.6% | 47.0% | 11.3% | 2800 / 2168 | 50.4 | 6.9 |
| | Auto | 3.6% | 279.9 | 3.35 / 9.36 / 9.71 | 56.8% | 80.0% | 15.5% | 45.1% | 17.8% | 4050 / 3674 | 48.2 | 7.5 |

Cost of each item, as points of idle lost against the baseline (ground / Stabilize / last
phase):

| Item | Idle lost | Where it goes |
|---|---|---|
| 1. two IMUs, two EKF3 cores | 15.3 / 16.7 / 11.5 | `read_AHRS` +12 to +16 points of CPU (second core and its GSF), timer thread +4.2 (second IMU's front end, 1 kHz); the loop slips, so per-loop tasks get fewer runs and the main thread's share rises less than the work |
| 2. harmonic notch (one IMU) | 0.5 / 2.9 / 2.1 | timer thread +2.2 in flight (the throttle-based notch is inactive at zero throttle); with two IMUs and `EnableOnAllIMUs` twice that, inside the timer thread's 15.5% of the all-together run |
| 3. fast logging | 0.1 / 2.4 / 2.2 | `loop_rate_logging` +2.1 to +2.3 points (ATT and IMU at loop rate); 107 / 74 kB/s of log instead of 14 / 17 |
| 4. telemetry 10 Hz, two links | 1.6 / 1.4 / 1.4 | `GCS::update_send` +1.4 points; 6.6 kB/s on serial0 and 5.5 kB/s (the link's limit) on serial1 instead of 2.6 kB/s |
| 5. GPS 10 Hz | 0.6 / 0.4 / 0.2 | `read_AHRS` +0.3 to +0.8 (GPS fusion twice as often), `AP_GPS::update` +0.1; the loop rate falls 4 Hz in flight |
| 6. Auto instead of Loiter | - / - / -3.2 (lighter) | `update_flight_mode` 23.8% in Auto against 27.4% in Loiter: Loiter is the heaviest mode measured |
| all six | 18.6 / 23.4 / 16.5 (Loiter) | sum of the single items 18.1 / 23.8 / 17.4 (Loiter); the costs add up |

- **Loop rate.** Only the ground phase stays near 400 Hz with everything on (390 Hz, 5.7% of
  periods over 3 ms). In flight the main loop runs 275 to 294 Hz, the median period is
  3.1 to 3.5 ms (no longer 2.5), and AP_Scheduler adds 2.2 to 3.7 ms of extra loop time
  on average because low-priority tasks keep missing their turn. The second EKF3 core is
  what moves the median: with it alone the Loiter median is 3.09 ms.
- **Auto against Loiter.** Waypoint navigation costs less than Loiter's position
  controller with pilot input: 22.2% idle against 19.0% alone, 3.6% against 2.5% with
  everything. The mission runs (uploaded and accepted at 40 s, Auto from 88 s); the
  vehicle does not follow it, since the flight is prescribed, so the waypoint controller
  chases targets it never reaches, as the Loiter controller does.
- **The vehicle still works.** Every run finished, armed with the ordinary arming checks
  at 60 s (with two IMUs once the second IMU's accelerometer calibration is in the
  parameters, `INS_ACC2OFFS_*`; a first run without it was armed past the checks and is
  kept in `copter-ramwide-x-stress_imu2/run-default-mask/`, with the same CPU figures),
  EKF flags 0x033f from 45 s to the end, and from 65 s the largest differences from the
  true flight were 0.1 to 0.2 degrees of roll and pitch, 0.5 to 1.1 degrees of yaw and 0.2
  to 0.3 m of position. The open-loop flight hides what a 275 Hz loop would do to flight
  quality; that is not measured.
- **Repeatability.** The baseline re-run gives 40.5 / 30.1 / 19.0% against 40.4 / 29.9 /
  18.9% on 2026-11-12. The image of 2026-11-12's `copter-ramwide-fastrate`, run again
  unchanged (`copter-ramwide-fastrate-recheck`), gives 28.3 / 17.4 / 15.3% against 28.4 /
  17.5 / 15.7%.

### Logging: what real flash writes would add (estimate)

The flash model takes a page and returns at once. The JEDEC driver that a board with a
W25Q chip uses (`AP_Logger_Flash_JEDEC.cpp`) does per 256-byte page: a status-register read
until the previous program finishes (each poll then a 100 us sleep), a write enable, a
4-byte command and the 256-byte transfer, all from the logger's IO thread at low priority.
From the driver measurements of 2026-11-12 (`dabao/out/ap-hal/drivers/`): a small transfer
is 18.5 us per call, a 257-byte one 150.4 us of which about 137 us is the wire and DMA
with the thread asleep. That is about 205 us of IO-thread time per page, of which some
65 to 80 us keep the processor busy. At the measured page rates: default logging (66 pages
a second) 0.5% of the processor, fast logging alone (416 a second in Stabilize) about 3%,
everything together (200 a second, the loop being slower) about 1.5%. The chip's own
program time (0.4 to 0.8 ms a page on a W25Q128) limits it to roughly 300 to 600 kB/s; 107
kB/s fits. Not possible today: the HAL has no `set_chip_select()`, which the JEDEC driver
needs. Estimate.

### Load that needs hardware, estimated from the driver measurements

None of this is in the numbers above. The estimates use the 2026-11-12 measurements of the
HAL's SPI driver (1+14-byte transfer 18.5 us mean per call, the 1 kHz periodic callback
around one such read 21.3 us idle and 27.1 us with EKF3 running) and assume nothing
better for the drivers that do not exist yet. All of this is estimate, not measurement.

| What | Rate | Estimated cost |
|---|---|---|
| IMU over SPI (ICM-42688, ArduPilot's `Invensensev3` at its default 1 kHz backend rate): per sample a FIFO-count read (1+2 bytes) and a FIFO read (1+16 bytes) in the SPI bus thread | 1 kHz per IMU | 45 to 55 us per sample: 4.5 to 5.5% per IMU, **9 to 11% for two**. The simulated IMU's own sampling, which this would replace, is small (its noise draws) |
| Barometer and compass over I2C (no I2C driver yet) | 50 Hz and 100 Hz | about 25 us of processor per transfer if I2C is DMA-driven like SPI: 0.4%; more if it is polled |
| UARTs: GPS in (about 2 kB/s at 10 Hz), MAVLink out (6.9 kB/s and 5.5 kB/s), RC receiver in (CRSF, about 4 kB/s) | about 19 kB/s | 0.5% with DMA buffers and one interrupt per buffer; up to 4% with one interrupt per byte (1 to 2 us each: the dispatcher's 0.7 us plus saving registers and waking a thread) |
| Data flash writes | see above | 0.5 to 3% |
| Data-ready interrupt per IMU sample, if used | 1 kHz per IMU | about 3 to 4 us each (the measured interrupt-to-thread time): 0.3 to 0.4% per IMU |
| DShot | 400 Hz | already in: the test drives the real DShot driver (7.3 us per push) |

Sum: **about 11 to 20 points** of the processor for a two-IMU board, most of it the SPI
reads of the IMUs. With everything above, the flight phases of `copter-ramwide-stress`
(2.5 to 6.7% idle) have no room for it: on real hardware the loop would slow further,
below 275 Hz in Loiter, or the configuration has to give something up.

### What this means

- The current test is the light end of a real configuration: one IMU, notch off, default
  logging, 4 Hz telemetry on one link, 5 Hz GPS. ArduPilot's own default on a two-IMU
  board already doubles the EKF, and that alone takes the loop below 340 Hz in flight.
- 400 Hz with the whole realistic load is out of reach with this processor and soft float.
  What would bring a two-IMU board back: one EKF3 core (`EK3_IMU_MASK 1`, the second IMU
  still used for consistency checks), `EK3_MAG_CAL 2` (`copter-tuned`, `research/ahrs-cost.md`),
  the main loop at 200 to 300 Hz with the rate thread for the inner loop (section "Lower
  rate, slower main loop"), and logging at the default selection. None of these
  combinations was measured together with the stress load.
- Measured: every figure in the tables of "Measured, one at a time and together". Estimate:
  the flash-write and hardware-driver figures. Not shown: flight quality at 275 to 294 Hz
  (open loop), the cost of the rate thread on top of this load.
