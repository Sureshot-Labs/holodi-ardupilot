# AP_HAL_Baochip

ArduPilot's hardware abstraction layer for the Baochip-1x, on FreeRTOS, bare metal. It has
the OS-facing part (threads, clock, locks, console) and the first two device drivers: the SPI
bus and DShot motor outputs. The whole ArduCopter vehicle links against it and runs its
scheduler loop on a Dabao, with simulated sensors and a simulated ground station in place
of the drivers that do not exist yet (see "The whole vehicle" below). The smaller tests run
ArduCopter's library code (inertial sensor front end, attitude and rate control, motor
mixer, EKF3) in the HAL's threads, and the two drivers with nothing connected to the pins.

ArduPilot (`third_party/ardupilot`, Copter-4.7.2) and FreeRTOS (`third_party/freertos-kernel`,
V11.3.3) are used unmodified.

## What is real and what is empty

| AP_HAL part | State |
|---|---|
| `Scheduler` | real: main, timer (1 kHz) and IO threads, `thread_create`, delays, boost, expected delay |
| `Semaphore`, `BinarySemaphore` | real: FreeRTOS recursive mutex with priority inheritance that ends with the contended lock (see "Locks" below), binary semaphore with `signal_ISR` |
| `micros`/`millis` and their 64-bit forms, `panic` | real |
| `Util` | minimum: free heap; no RTC, no safety switch |
| `UARTDriver` serial0 / console | output only, into the port's console buffer |
| `HostUART` (UART2, PB13/PB14) | real: interrupt-driven receive and non-blocking send through rings; serial0 in the ground-station demo (`copter/DEMO.md`) |
| `HostUART::get_bio()` (BIO UART, RX PC7, TX PC8) | real: the same driver over a UART on BIO cores 2 and 3, 2400 to 1,000,000 baud, 8-byte receive FIFO with an interrupt at 4 bytes. Loopback (RX on the TX pin) passes in the twin; not yet run on a board |
| `SPIDeviceManager`, `SPIDevice` | real: SPIM2 with DMA, one device in the table; see below |
| `RCOutput` | real: DShot300/600 for four motors from BIO; see below |
| `Storage` | 16 KiB of RAM: AP_Param works, nothing survives a reset |
| `I2CDeviceManager` | no bus: every request for a device returns none |
| `AnalogIn`, `GPIO`, `RCInput`, `OpticalFlow`, `Flash` | AP_HAL_Empty |
| serial1..9, `WSPIDeviceManager`, `DSP`, CAN | absent (null) |

Not implemented in the scheduler: `register_timer_failsafe`'s period (the failsafe is called
every millisecond), `disable_interrupts_save`. The monitor thread feeds the watchdog and resets the
system when a watched thread is stuck (see "Hang guard, watchdog and faults" below); it does
not log or break a stuck lock as ChibiOS's does.

Known deviations from AP_HAL_ChibiOS that a review found and that are left as they are:

- `setup()` runs at the main loop's priority. ChibiOS runs it at a start-up priority below
  every driver thread (`APM_STARTUP_PRIORITY` 10) and raises the main thread afterwards.
- `PRIORITY_SCRIPTING` maps to the IO level. ChibiOS puts scripting below IO, at the lowest
  priority there is.
- The C library is built without per-thread state (`configUSE_NEWLIB_REENTRANT` 0): `malloc`
  is locked, but `errno` and the library functions that keep state between calls
  (`strtok`, `rand`, stdio's buffers) are shared by all threads.
- `Util::available_memory()` is the distance from the C library's break to the end of the
  heap. Memory that was freed below the break does not count, so the figure only falls.

## Design decisions

- **One timer for everything.** TIMER0 is the chip's only general timer with an interrupt. It
  interrupts 10,000 times a second; that interrupt is the FreeRTOS tick, and the timer's
  counter gives the time inside a tick, so `micros64()` has 1/350 us resolution. Cost,
  measured: the tick handler takes 0.7 to 0.9 us, so 0.7 to 0.9% of the processor, plus the
  saving and restoring of the registers around it, which is not measured.
- **Microsecond delays sleep, and never end early.** `delay_microseconds()` and
  `delay_microseconds_boost()` sleep until the first tick at or after the wanted time, so a
  delay lasts between the time asked for and one tick (100 us) more (measured: 4 to 105 us
  more, the wake-up included), and lower-priority threads run meanwhile. Drivers use the
  call as a minimum (the ICM-4xxxx driver waits 10 and 300 us with it), which is why it
  rounds up, as ChibiOS's does. The main loop's wait for the next IMU sample goes through
  the same code and rounds up too: rounding to the nearest tick there would wake it up to
  50 us before its sample is due. Threads that keep a schedule in absolute time (the SPI
  bus thread) use `Scheduler::sleep_until_us()` instead, because a delay worked out from a
  second reading of the clock can come out one tick long. Before the scheduler runs the
  clock above stands still, and in an interrupt handler there is nothing to sleep on:
  `delay()` and `delay_microseconds()` then spin on the timer itself. The one place where
  a thread spins is `RCOutput`, for at most 56 us, see below.
- **The timer thread does not catch up.** It wakes every 10 ticks without drift. When it was
  kept from running for a period or more it starts again from now, as on ChibiOS and ESP32;
  it does not call the timer processes once for every period it missed.
- **Priorities.** ArduPilot's priority bases keep the order they have on ChibiOS, mapped to
  11 FreeRTOS levels (`Scheduler.h`). Offsets are applied to the ChibiOS number first, so
  Copter's rate thread (RC output + 1) lands on the boost level, as on ChibiOS. Threads of
  equal priority do not take turns, also as on ChibiOS.
- **Locks.** FreeRTOS lowers a thread from an inherited priority only when the thread has
  given back every mutex it holds. ArduCopter's main loop holds AP_Scheduler's lock for the
  whole loop, so one moment in which the timer thread waited for another lock of the main
  loop (the IMU backend's, about once a second) left the main loop at the timer thread's
  level until the loop ended, and the timer thread, with the IMU samples and Copter's rate
  thread behind it, could not run for up to 1.5 ms. `Semaphore::give()` now ends the
  inherited priority when the lock that was waited for is given, as ChibiOS does: a
  `take()` that has to wait counts itself per lock and per priority level, and when the
  lock given had waiters (or one that gave up) and no thread above the giver's own priority
  waits for any other lock, the giver goes back to its own priority. If such a thread
  waits for another lock at that moment, the priority stays as FreeRTOS left it. Cost: a
  `take()` that has to wait enters two short critical sections; a `take()` that gets the
  lock at once and a `give()` nobody waited for cost what they did; a lock is 20 bytes
  larger. One frame in 50,000 is still late in the way this defect made them late (see
  "The 1 kHz rate thread").
- **Thread stacks.** `thread_create` gives at least 4 KiB whatever the caller asks for:
  ArduPilot sizes stacks for ARM with a hardware FPU.
- **Heap.** The C library's `malloc`, made thread-safe by suspending the scheduler; FreeRTOS
  allocates threads from it (`heap_3`).
- **Console.** While FreeRTOS owns the trap vector the host's console cannot run, so output
  is kept in a 32 KiB buffer and printed when the test hands the traps back. A real port
  writes to a UART driver instead.

Open risks: the 10 kHz tick is a compromise (finer delays need a second timer source or
tickless operation, which one timer makes awkward); the USB console's interrupt is masked
while FreeRTOS runs, so nothing here says how the HAL behaves with it or with UART interrupts;
no interrupt nesting on this core, so every handler adds to every other's latency.

## Device drivers

The drivers do not touch registers. They call a table of functions from whatever started
the blob (`port/io_host.h`): on a Dabao that is `host/halio.rs` in the bare-metal image, which
uses the bao1x HAL's UDMA SPI driver and loads the BIO program; in QEMU it is
`port/twin_io_host.c`, a model at the level of those functions. The AP_HAL semantics, the
interrupt handling and the threads are in C++ in `AP_HAL_Baochip/`; the register sequences
are still Rust. A port that stands alone has to bring those over to C; an estimate is
about 150 lines of `libs/bao1x-hal/src/udma/spim.rs` for SPI and about 60 lines plus the
program for BIO.

- **Interrupt dispatcher** (`port/baochip_port.c`). The core has one external interrupt line
  and no nesting. The handler asks the host which sources are pending, runs the tick for
  TIMER0 and one registered handler for SPI, and switches threads once at the end. More
  sources (GPIO data-ready, UART) are more bits and more handlers of the same kind; each
  handler delays all others by its own length. The dispatcher times itself (one extra
  reading of the timer per interrupt) and the tests list that time beside the threads,
  because FreeRTOS charges it to whichever thread was interrupted, the idle thread
  included.
- **SPI** (`SPIDevice.cpp`). `SPIBus` is AP_HAL_ChibiOS's `DeviceBus`: one lock, one thread at
  SPI priority that calls periodic callbacks with the lock held. A transfer copies the bytes
  into the controller's DMA buffer, starts it and sleeps on a binary semaphore that the
  end-of-transfer interrupt gives. `transfer()` with a send and a receive part is one DMA
  transfer with zeros clocked out during the receive part; `transfer_fullduplex()` works in
  place, which ArduPilot's IMU drivers rely on, and so does `transfer(buf, n, buf, n)`,
  which is one transfer of n bytes as on ChibiOS. Limits: 1024 bytes per transfer (the DMA
  buffers), no `set_chip_select()` (no transfers split across calls), one chip select, and a
  transfer that never ends is only noticed after 20 ms and leaves the controller as it is.
  The DMA buffers belong to the host's driver and are only touched under the bus lock.
- **Callback times** lie on scheduler ticks, so a period that is a multiple of 100 us is kept
  to within microseconds. Any other period, such as 125 us for 8 kHz, is served on the
  100 us grid: the mean rate is right, single intervals are up to 80 us off. The bus thread
  sleeps until the absolute time of the next callback and at least until the next tick,
  which is what keeps it from taking the whole processor (ChibiOS sleeps 100 us at least).
- **Device table.** One entry, `icm42688` on SPIM2, mode 3, 1 MHz and 16.6 MHz, in
  `SPIDevice.cpp`, in place of a hwdef. The controller's clock is 99.8 MHz / (2 n): the steps
  near 16 MHz are 12.5, 16.6 and 24.9 MHz. A second device on the bus needs a second chip
  select: the header has PB11 and PB12 as alternatives, and the host's `spi_start()` would get
  the chip select as an argument.
- **UART2** (`HostUART.cpp`), the one UART on the header, which is also boot1's console. Each
  received byte raises `IO_SOURCE_UART` and the handler drains the receiver into the receive
  ring; the 1 kHz timer thread drains it too and starts sending what waits in the transmit
  ring (at most 2048 bytes per UDMA send). Bytes the receiver flags with an error, and bytes
  that find the ring full, are dropped and counted.
- **BIO UART** (`HostUART::get_bio()`, same driver): RX on PC7 (header pin 9), TX on PC8
  (pin 7), from BIO cores 2 and 3 (`host/halio.rs`, `bio_uart_*`). Both cores run at 8 quanta
  per bit from one fractional divider of the 700 MHz BIO clock (2400 to 1,000,000 baud, within
  0.003%). The receiver samples each bit in its middle, drops bytes with a low stop bit as
  framing errors, and counts bytes it loses to a full FIFO; its FIFO raises `IO_SOURCE_BIO_UART`
  (BIO IRQ 0, IRQARRAY18) above three bytes, and the timer thread collects the rest every
  millisecond. Interrupts may stay off for 8 byte times (347 us at 230400) without loss, against
  one byte time on UART2. Sends go 8 bytes at a time, refilled by `write()` and every
  millisecond: about 8 kB/s at most. `set_loopback(true)` puts the receiver on PC8 itself, a
  loopback without a wire, which `selftest` uses on the board. A host image
  without UART functions makes `HostUART::get()` return null. A device on PB13 must stay at
  or below 115200 baud, because UART2 is also boot1's console (`copter/DEMO.md`, "Wiring").
- **DShot** (`RCOutput.cpp`). BIO core 0 runs the program proven in `dabao/io`, with one more
  timestamp. `push()` hands it four packets and all four frames start together, about 2.4 us
  later; there is no output thread. The output therefore follows the caller: Copter's rate
  thread gives one frame per gyro sample, so `set_dshot_rate()` is left at its default.
  The generator starts no frame while the one before is on the pins (27 us at DShot600,
  53 us at DShot300). A `push()`, or a `write()` without `cork()`, that comes that early
  waits for the pins, spinning for at most 56 us, and then sends: the newest command is
  never dropped. A lock is held wherever the generator is touched, so the main thread and
  the rate thread can both push; between `cork()` and `push()` a `write()` only stores its
  value and takes no lock.
  The PWM-to-DShot mapping is that of AP_HAL_ChibiOS (`RCOutput.cpp:1708-1731` and
  `create_dshot_packet()`, `1598-1615`): 1000 us becomes 0, 1001..2000 us become 50..2047, a
  disarmed vehicle sends 0. Differences: a disabled channel, or one with no value, sends 0 (motor stop)
  instead of nothing, because the program always drives all four pins; no telemetry request,
  no bidirectional DShot, no DShot commands, no reversible outputs, no PWM or OneShot modes.
- **BIO resources.** The driver uses core 0, FIFO 0 (packets in) and FIFO 1 (three timestamps
  per frame out, read at the next `push()`, which is how the driver knows that the frame
  before has left the pins). The tests add the edge recorder on core 1 with
  FIFOs 2 and 3. More than four motors need a second copy of the program on another core
  with FIFOs of its own, or a program that takes more packets per frame; the four FIFOs are
  8 words deep and shared by everything else that will want BIO (receiver input, serial
  ports).

  | BIO core | FIFOs | Program | When |
  |---|---|---|---|
  | 0 | 0 (in), 1 (out) | DShot, four motors | `RCOutput` in DShot mode |
  | 1 | 2 (in), 3 (out) | edge recorder | only while the BIO UART is closed; only the `drivers` test reads it |
  | 2 | 2 (in: two set-up words; out: bytes) | BIO UART receiver | `HostUART::get_bio()` open |
  | 3 | 3 (in) | BIO UART transmitter | the same |

  With DShot and the BIO UART every FIFO is taken and core 1 is idle. The BIO cannot hold a
  second FIFO-based UART beside them. Each core has its own clock divider, so DShot and a UART
  cannot share a core: a DShot frame needs 8 quanta per DShot bit, the UART 8 per UART bit. A
  second serial line (receiver, telemetry, ESC telemetry) needs a path that uses no FIFO, for
  example a receiver core that stores bytes into RAM through the BIO's memory port instead of
  FIFO 2, or giving up the DShot tokens on FIFO 1; neither is built.
- **Hang guard, watchdog and faults.** Every abnormal end is a system reset through the
  host's `system_reset()` (sysctrl's `RCURST0`), which ends in boot1. The watchdog's own reset
  is a core reset, after which the board can stay dead until its power is removed when the
  hung code was writing RAM (seen on a board on 2026-11-28); the firmware leaves as
  little as it can to it:

  | What happens | Who ends it | When |
  |---|---|---|
  | a watched thread makes no progress | the scheduler's monitor thread (`Scheduler.cpp`, priority 14, every 100 ms): sends the console with a `MONITOR stuck=<thread> ... system_reset` line, then resets | at the thread's limit, below |
  | the monitor does not run (scheduler suspended, a thread above it spins), interrupts on | the watchdog's first expiry, an interrupt (`IO_SOURCE_WATCHDOG`) whose handler resets; nothing is printed | half the watchdog time after the last feed (the host sets 15 s per expiry) |
  | a processor exception, a stack overflow, a failed assert or `port_fatal()` with interrupts off | the handler resets at once; nothing is printed, what the console still held is lost | at once |
  | `AP_HAL::panic()`, a failed assert or `port_fatal()` in a thread with interrupts on | prints the kept console output and its message through the host, then resets | after the message |
  | a test stops marking progress for 30 s (the hang guard, which a product would not have) | the tick handler prints what the test printed and the address it was at, then resets | 30 s |
  | a hang with interrupts off | the watchdog's second expiry: a core reset | the whole watchdog time; **not covered**, see above |

  The monitor is the only feeder of the watchdog (the tick interrupt does not feed it) and
  watches:

  | Thread | Must make progress | Limit |
  |---|---|---|
  | main loop (one mark per `loop()`) | after `setup()`, outside `expect_delay_ms()` | 2 s |
  | timer thread (one mark per pass) | always | 1 s |
  | IO thread (one mark per pass) | after `setup()` | 10 s |

  Threads made with `thread_create()` are not watched. `setup()` has no limit of its own (the
  tests run inside it): a `setup()` that hangs with the timer thread alive is ended by the hang
  guard only. The blob does not start on a host without `system_reset()`
  (`PORT error=host_without_system_reset`). A test that ends normally still returns to the
  host, which stops the watchdog and prints whether it was running. `build.sh <copter
  case>-hang` deadlocks the main loop with the IO thread on purpose, `<copter case>-spin`
  suspends the scheduler and spins. `fcbench wdt` hangs
  with interrupts off and shows the core reset (back in boot1 37 s after the command on
  2026-11-12).

Measured on one Dabao board on 2026-11-12, after the review fixes
(`dabao/out/ap-hal/drivers/report.md`, `rate-dshot/report.md`), times in microseconds; the
figures of 2026-11-11 follow in brackets where they differ:

| What | mean | max |
|---|---:|---:|
| `transfer()` of 1+14 bytes at 16.6 MHz, whole call | 18.5 (17.5) | 25.3 (22.6) |
| of that: start to end-of-transfer interrupt (polled without the HAL: 9.8, without the 2.0 that copying the received bytes out costs) | 11.2 (10.9) | 17.8 (15.9) |
| `transfer_fullduplex()` of 257 bytes, whole call (polled without the HAL: 137.3, plus 6.6 to copy out) | 150.4 (149.3) | 156.7 (154.0) |
| end-of-transfer interrupt to the waiting thread running | 3.0 (2.5) | 9.4 (7.7) |
| 1 kHz periodic callback (a 1+14 byte read), interval error, main thread asleep | 0.0 | 0.6 (0.8) |
| 1 kHz periodic callback, interval error, EKF3 flying in the main thread | 0.0 | 6.2 (5.2) |
| 8 kHz periodic callback, interval error, either load | 0.0 | 80.5 (78.8) |
| the callback itself, main thread asleep / EKF3 flying | 21.3 / 27.1 (20.0 / 25.9) | 23.4 / 29.2 (22.0 / 28.2) |
| cork, four writes, push: processor time | 7.3 (4.9) | 9.2 (17.4) |
| gyro sample time stamp to first DShot edge, rate thread at 1 kHz, whole flight | 236.6 (236.2) | 262.9 (261.6) |

The interrupt paths are about 0.5 us longer than on 2026-11-11, which is what the
dispatcher's timing of itself is estimated to cost, and the push 2.4 us longer because it takes the lock. The last row starts at
a time stamp that the simulated IMU driver takes in software when it has its sample; it
contains neither the sensor read (the 18.5 us of the first row) nor the pick-up from the
sensor's FIFO.

All 40 DShot frames read back by the recorder equal the expected packets, among them the
motor stop that a disabled channel with a throttle value must send; bit period and high
times are within 2.9% of nominal at DShot600 and 1.1% at DShot300. Four writes without
cork put four frames on the pin, the last with all four new values, and two pushes back to
back put both: the commands that come while a frame is on the pins wait for it. In the
flight test 117,049 frames were sent, none waited and none was lost; in the whole-vehicle
run 6 of 40,282 frames came while the frame before was on the pins and waited (on
2026-11-12, before this fix, 6 of 40,440 were dropped). ArduPilot's
`AP_InertialSensor_Invensensev3` probes the empty bus with two one-byte register reads at
1 MHz (`f5`, `f2`), gets `ff` and gives up after 173 us.

Seen and explained, not fixed: in each flight one DShot frame of about 117,000 left 2 to 3
us late; the likely cause, not confirmed, is the tick interrupt falling between the four
packet writes.

Seen once and not explained: one of the three `drivers` runs of 2026-11-12 hung in its
first SPI test. The main thread was in the host's UDMA driver (`Spim::txrx_await`, at
0x6006a7b6 of the bare-metal image), waiting for a transfer to end that never did; the
hang guard ended the test after 30 s and the board returned to boot1. The same blob passed
when it was run again. The HAL bounds its wait for the end-of-transfer interrupt (20 ms)
but not the host's calls.

Not verified, because nothing is connected: data on MISO (it reads `ff` from its pull-up),
the SPI waveform on the pins, a sensor's data-ready interrupt, DShot levels and edges as an
ESC sees them. The DShot timing comes from a second BIO core on the same pins, not from an
independent instrument.

### Wiring for the next step

Dabao header, 3.3 V logic:

| Signal | Dabao pin | ICM-42688 breakout | Logic analyzer |
|---|---|---|---|
| SPI clock | PC0 | SCLK | channel |
| SPI MOSI | PC1 | SDI | channel |
| SPI MISO | PC2 | SDO | channel |
| SPI chip select | PC3 | CS | channel |
| data ready (no driver support yet) | a free pin, for example PB5 | INT1 | channel |
| motor 1..4 DShot | PB1, PB2, PB3, PB4 | | channels; ESC signal inputs |
| ground | GND | GND | GND; ESC signal ground |
| supply | 3.3 V | VDD and VDDIO | |

The analyzer needs 100 MS/s or more for DShot600 and for SPI at 16.6 MHz. Which header pin
carries 3.3 V was not checked here; see the Dabao pinout. ESCs are powered from their own
supply, without propellers.

## Tests

| Test | What it shows |
|---|---|
| `selftest` | scheduler, clock and locks through the AP_HAL interfaces (19 checks); the port's clock across console flushes and world pauses; UART2 through `HostUART` (in the twin RX is wired to TX: data path, a full receive ring, the interrupt path) |
| `loop` | ArduCopter's 400 Hz loop with EKF3 in the main loop, as ArduCopter runs it today |
| `rate` | the same with rate controller and motor output in their own thread (Copter's `FSTRATE_ENABLE` pattern) |
| `drivers` | the SPI bus (transfer times, the data path of every form of transfer, periodic callbacks, ArduPilot's IMU probe) and DShot (frames read back from the pins, timing, cost, commands that come while a frame is on the pins) |
| `rate-dshot` | `rate` with the motor outputs on the DShot driver: gyro sample to first DShot edge |
| `copter` | the whole ArduCopter vehicle, feature set of a 1 MiB board: size, CPU share per scheduler task |
| `copter-full` | the same with ArduPilot's default feature set |
| `copter-ramwide` | the recommended baseline: `copter` with the main loop's code in RAM, see "The baseline to report" |
| `copter-fastrate`, `copter-<variant>-fastrate` | the whole vehicle with Copter's own rate thread at 1 kHz (`FSTRATE_ENABLE`), see "The 1 kHz rate thread" |
| `copter-ramwide-gcs[...]` | the vehicle with serial0 on UART2 for a real ground station, no scripted pilot, and a quadcopter model on the chip driven by the motor outputs (closed loop); flown from MAVProxy on a board on 2026-12-05, idle 41.2% in Loiter (`copter/DEMO.md`) |
| `copter-ramwide-stress`, `copter-ramwide-x-stress_*` | the baseline with the load a real board adds (second IMU, notch, fast logging, telemetry, 10 Hz GPS, Auto), see "Stress test" |

```bash
nix develop -c ap_hal_baochip/build.sh loop
```

```bash
dabao/host/cycle.sh ap-hal/loop /dev/cu.usbmodem<serial>1
```

The build runs the same machine code in QEMU first (`dabao/out/ap-hal/<test>/twin.log`) and
writes the report of that run (`twin-report.md`); it fails when the twin does not finish
within half an hour or one of the report's checks fails. The emulated processor is set to
400 million instructions per second so that it keeps up with the loop, and its times mean
nothing for the board. For the drivers the twin covers the HAL's logic (bus thread,
locking, interrupt-driven completion, packet encoding, the tests' decoding) against a model
in which SPI's MISO is wired to MOSI and a transfer finishes at once, and DShot edges are
ideal; it covers no pin, no clock and no register. The loopback is what checks the SPI data
path: on a Dabao with nothing connected every byte reads `ff`, which shows the number of
bytes clocked and nothing about where they land. `cycle.sh` flashes the blob with the
bare-metal image, runs it (`fcbench rt`) and writes `board.log` and `report.md`.

Every defect that a test was added for was put back once, to see the test fail in the twin
(nearest-tick delays, a console flush that restarts the tick period, a resume that moves
the clock back, a pause that is no critical section, a timer thread that catches up, a
pre-scheduler delay on the stopped clock, constructors that leave interrupts off, a
`transfer()` that clocks twice the bytes, a receive offset, a push that drops its frame, an
inherited priority that outlasts its lock while another lock is held, the same after the
waiter gave up).

Times in the tests' output are computed from the timer's nominal rate, 350 MHz, the clock
the image configures. The reports print the two calibrations of the run next to that: a
single calibration is good to about half a percent, so it cannot
correct the times, only show that nothing is grossly off. 
In `loop` and `rate` the simulated flight is that of `harness/benches/ardupilot`. Its sensor
data is computed in double precision on the board itself, which would cost about as much as
the vehicle code; the test therefore stops the port's clock while it computes the next frame
(`port_world_pause`). The attitude estimator is a stand-in filled from the true trajectory,
as in the `control` benchmark: EKF3 runs for its cost and its result, it does not steer the
controller.

A world pause is a FreeRTOS critical section: interrupts stay off although the code inside
takes locks and allocates memory, and the clock does not move. An interrupt that arrives
inside a pause all the same (a thread switch inside it turns them on) ends the test with
`PORT error=interrupt_in_world_pause`. A console flush outside a pause is a pause of its
own, so the tick period that was running goes on where it stopped and `micros64()` does
not step back.

## The whole vehicle

`build.sh copter` compiles every source file that waf builds for ArduCopter (the vehicle
directory and the libraries of `ArduCopter/wscript` and `Tools/ardupilotwaf/ardupilotwaf.py`,
860 files), links them with this HAL as waf does (one static library per ArduPilot library,
`--gc-sections`) and runs the result in the QEMU twin and, with `cycle.sh`, on a Dabao. The
ArduPilot tree is not modified; `Copter::setup()` and `AP_Scheduler::loop()` run in the
HAL's main thread.

```bash
nix develop -c ap_hal_baochip/build.sh copter        # or copter-full
```

```bash
dabao/host/cycle.sh ap-hal/copter /dev/cu.usbmodem<serial>1
```

The build takes about a minute the first time (ArduPilot's objects are kept in
`dabao/build/ap-hal/copter/ap-obj` until the compiler flags or the board's headers change)
and then flies the whole 110 s flight in the twin, another minute;
`COPTER_TWIN_FRAMES=4000` in the environment shortens the twin run to 10 s. Results in
`dabao/out/ap-hal/copter/`:

| File | Content |
|---|---|
| `blob.uf2`, `blob.bin`, `blob.elf`, `blob.map` | the image and the linker's map |
| `size.md`, `features.md` | size per section, library and object file; the feature macros of the build |
| `twin.log`, `twin-report.md` | the run in the twin (functional check; its times mean nothing for the board) |
| `board.log`, `report.md` | the run on the board: events, the vehicle's estimate against the true flight, CPU share per thread and per AP_Scheduler task, loop period, RAM, and what is simulated |

What `copter/` adds to the HAL for this test:

| File | Purpose |
|---|---|
| `hwdef.h` | the board's configuration, the counterpart of a `hwdef.dat`: feature set, probe lists, logging backend |
| `defaults.parm`, `embed_defaults.py` | parameter defaults, written into the image where ArduPilot's `apj_tool.py` writes a board's |
| `SimWorld.cpp`, `SimSensors.cpp` | the prescribed flight of `harness/benches/ardupilot` as IMU, barometer and compass backends and as u-blox messages on a serial port; GPS fixes and barometer pressure are as old as EKF3 assumes them to be (220 and 60 ms) |
| `SimGCS.cpp`, `SimPorts.cpp`, `SimUART.h` | a MAVLink ground station on serial0: heartbeat, stream request, RC override, arm and mode commands; it reads the vehicle's telemetry |
| `SimLoggerFlash.cpp` | the data flash chip behind AP_Logger_Block, which keeps nothing |
| `RateProbe.cpp` | stands between the vehicle and the HAL's motor output driver: which thread sends the motor frames, how often, how long after the gyro sample; what Copter's rate thread does with each gyro sample |
| `Bench.cpp` | the test's thread: advances the world one counted frame per wake-up with the vehicle's clock stopped, reads AP_Scheduler's per-task timing (it does not write it), FreeRTOS's per-thread run times and the port's interrupt time for each phase of the flight, and compares each telemetry message with the true state at the message's own time stamp |
| `size_report.py`, `features.py`, `copter_report.py` | the reports |
| `what_is_simulated.md` | what is real, simulated and missing; appended to every report |

The feature set of `copter` is ArduPilot's own for small boards: `HAL_PROGRAM_SIZE_LIMIT_KB`
1024 and the defines of `AP_HAL_ChibiOS/hwdef/include/minimize_fpv_osd.inc` and
`minimize_common.inc`, which the build reads from the tree. `copter-full` leaves the
defaults of a 2 MiB board. Both are without Lua scripting, DroneCAN, networking and DDS,
and with single-precision EKF and positions.

Two things a board header must set for Copter-4.7.2 that the build found:

- `HAL_WITH_ESC_TELEM 1`. `Copter::takeoff_check()` is the only place that releases
  AP_Motors' spool-up block, and it is compiled only with ESC telemetry (on ChibiOS that
  follows from `HAL_SUPPORT_RCOUT_SERIAL`). Without it an armed Copter stays at ground idle.
- `HAL_SUPPORT_RCOUT_SERIAL` has to stay 0: `AP_BLHeli.cpp` reads the STM32's unique ID
  address (`UDID_START`) and does not compile for another chip.

Measured on one Dabao board on 2026-11-12, after the review fixes
(`dabao/out/ap-hal/copter/report.md` has the tables):

| | `copter` (1 MiB feature set) | `copter-full` (default features) |
|---|---:|---:|
| Image: text + rodata + data | 1,050,032 bytes (1025.4 KiB) | 1,468,056 bytes (1433.6 KiB) |
| of that text / rodata / data | 915,332 / 130,520 / 4,176 | 1,277,312 / 186,332 / 4,408 |
| Share of the 3560 KiB of RRAM a stand-alone image can use | 28.8% | 40.3% |
| bss | 102,104 bytes | 114,600 bytes |
| RAM in use at the end of the flight: data + bss + heap | 221,184 bytes (216 KiB) | 237,568 bytes (232 KiB) |
| Idle, disarmed with EKF3 using GPS | 32.9% | 29.5% |
| Idle, flying in Stabilize | 22.9% | 20.5% |
| Idle, flying in Loiter | 11.9% | 8.5% |
| Main loop rate disarmed / Stabilize / Loiter (nominal 400 Hz) | 396.9 / 370.2 / 352.4 Hz | 396.4 / 364.8 / 347.6 Hz |
| Loop period, 99th percentile, disarmed / Stabilize / Loiter | 3.1 / 8.3 / 8.6 ms | 3.2 / 8.3 / 8.7 ms |

RRAM is 4096 KiB; storage ends at 0x603DA000 and a bare-metal image starts at 0x60060000,
which leaves 3560 KiB (3.48 MiB). The test blob sits at 0x600A0000, above the image that
starts it, with 3304 KiB to the end of storage. SRAM is 2048 KiB. About 60 KiB of the RAM
figure belong to the test and not to the vehicle: the port's console buffer (32 KiB of bss),
the bench thread's stack (16 KiB of heap) and the bss of the simulated world, ground station
and bench (12 KiB). The idle figures contain the tick handler's time while the idle thread
ran, 0.1 to 0.3% of the processor.

Where the processor goes in `copter`, as share of one core. For the tasks the first figure
is AP_Scheduler's per-task timing, which is wall time inside the task and so contains the
timer thread's 1 kHz work, the tick interrupts and every other preemption that fell into
it; the second is that figure scaled so that all tasks add up to the main thread's FreeRTOS
run time (`report.md` explains the scaling):

| | disarmed | Stabilize | Loiter |
|---|---:|---:|---:|
| `read_AHRS`: AHRS, EKF3 (one core), DCM | 29.7% / 27.9% | 37.7% / 35.7% | 37.0% / 34.8% |
| `update_flight_mode`: pilot input, attitude and position controllers | 16.4% / 15.5% | 17.6% / 16.7% | 31.2% / 29.4% |
| `motors_output`: mixer and DShot | 2.7% / 2.6% | 4.7% / 4.4% | 4.4% / 4.1% |
| `run_rate_controller` | 3.4% / 3.2% | 3.3% / 3.1% | 3.0% / 2.9% |
| the other 56 tasks: MAVLink, logging, RC, GPS, land and crash detection, arming checks, ... | 8.9% / 8.4% | 8.6% / 8.2% | 8.4% / 7.9% |
| all tasks / main thread's run time | 61.0% / 57.5% | 71.9% / 68.1% | 84.1% / 79.1% |
| timer thread: IMU, compass and barometer sampling and the IMU front end at 1 kHz | 7.7% | 7.8% | 7.9% |
| IO threads (logging, storage) | 1.6% | 0.9% | 0.8% |
| interrupt handlers: the 10 kHz tick, 0.9 us each (inside the thread figures above) | 0.9% | 0.9% | 0.9% |

- The EKF3 update still takes up to 7.8 ms in flight (`read_AHRS` maximum), three loop
  periods, so the loop slips: 6.1% of the periods in Stabilize and 23.8% in Loiter are
  longer than 3 ms. In Loiter AP_Scheduler starts adding time to the loop budget (up to
  150 us) because tasks miss their turn. The vehicle's own load figure is 100% in flight.
- Dividing the main thread's cycles per loop on the board by its instructions per loop in
  the twin gives 1.9 to 2.0 cycles per instruction, against 1.5 to 1.7 for the small
  benchmarks. The two runs do not execute the same instruction sequence, so this is an
  estimate.
- The vehicle's estimate follows the simulated flight: in the turns the heading it reports
  is within 0.6 degrees of the true one, roll and pitch within 0.1 degrees and the position
  within 0.3 m, each telemetry message compared with the truth at its own time stamp.
- The flight is open loop (the trajectory is prescribed) and the sensors, the ground
  station, the log storage and the parameter storage are simulated; `report.md` says
  exactly what that leaves unmeasured.
- 40,282 DShot frames went out during the flight. Six of them came while the frame before
  was still on the pins and waited for it; none was dropped.

What the review fixes of 2026-11-12 changed in these numbers (first run of the day → this
run, `copter`): idle 33.5 → 32.9% disarmed, 23.5 → 22.9% in Stabilize, 12.6 → 11.9% in
Loiter; loop rate 397.8 → 396.9, 372.4 → 370.2, 356.5 → 352.4 Hz; RAM 212 → 216 KiB; image
1022.6 → 1025.4 KiB. The causes, none of them separated by a measurement of its own: the
dispatcher now times every interrupt (the path from a tick to a woken thread went from 3.10
to 3.6 to 4.0 us in the `selftest` builds of the day); EKF3 holds 19 samples instead of 9 since `GPS1_DELAY_MS` makes
it size its buffer for the 220 ms a fix is old; `push()` takes a lock; a world pause now
really stops the clock (before, a lock taken inside it let ticks through); the main
loop's wait for its IMU sample ends on the first tick after the sample is due instead of
the nearest tick. The heading error in the turns, which read between -3.5 and +6.9 degrees
in the first report, was three things: the comparison with the truth at the time of
printing instead of the message's (up to 5 degrees either way), GPS fixes without latency
against a filter that dates them back, and EKF3's sample buffer, which is sized for 100 ms
when the filter first starts before a receiver is detected (`copter/defaults.parm`).

### The recommended build: `copter-ramwide-fxp-fastsf-fastm-micro`

Since 2026-11-26 (decision and measurements: `research/cpu-optimisations.md`): the baseline
below with the fixed-point EKF3 kernels, the faster division and square root, the integer
libm and the small bit-identical items. Board: idle 58.5 / 53.6 / 44.9% (ground / Stabilize /
Loiter), main loop 400 / 398 / 398 Hz. `copter-ramwide` stays the unoptimised reference
that the earlier reports refer to.

### The baseline to report: `copter-ramwide`

`copter` above runs all its code in place from RRAM; it stays as it is because the reports
of 2026-11-12 refer to it. The case to quote from now on is **`copter-ramwide`**: the same
vehicle, the same parameters, with all the code the main loop runs (the estimator, maths,
soft float, libm, libgcc, the vehicle's own objects, attitude and position control,
motors, IMU front end, filters, waypoint navigation, scheduler, SRV_Channel, the HAL,
FreeRTOS, libc) linked into `.data`, so the start-up code copies it to RAM and it runs from
there. Nothing in ArduPilot or in the parameters changes, only where the code sits, and a
real image would place it the same way. Re-run on one Dabao board on 2026-11-13
(`dabao/out/ap-hal/copter-ramwide/report.md`), against `copter` of 2026-11-12:

| | `copter` | `copter-ramwide` (2026-11-12) | `copter-ramwide` (2026-11-13) |
|---|---:|---:|---:|
| Idle disarmed / Stabilize / Loiter | 32.7 / 22.7 / 11.8% | 40.4 / 29.9 / 18.9% | 40.5 / 30.1 / 19.0% |
| Main loop disarmed / Stabilize / Loiter (Hz) | 397 / 370 / 352 | 399 / 375 / 369 | 400 / 376 / 371 |
| Loop period p99 in Loiter (ms) | 8.63 | 8.14 | 8.12 |
| Estimate against truth from 65 s: roll/pitch, yaw, position | 0.1 deg, 0.7 deg, 0.2 m | 0.1 deg, 0.7 deg, 0.3 m | 0.1 deg, 0.6 deg, 0.2 m |

The 2026-11-13 image differs from the one of 2026-11-12 only in the simulation hooks of the
stress test (a second simulated IMU and a second telemetry port that stay off, the GPS
rate read from `GPS1_RATE_MS`) and two lines of `defaults.parm` (`EK3_IMU_MASK 1`,
`SERIAL1_PROTOCOL -1`) that keep the vehicle as it was.

**RAM budget.** The test blob's data region is 896 KiB (0x61100000 to 0x611E0000,
`data_length` in `build.sh`); the 1 MiB below it belongs to the bare-metal image that starts
the blob and the 128 KiB above it to that image's stack. Measured at the end of the flight:

| | `copter-ramwide` | of that, test only |
|---|---:|---:|
| Code copied to RAM (`.data` less the ordinary 4.1 KiB of data) | 485 KiB | |
| Initialised data | 4 KiB | |
| bss | 125 KiB | 69 KiB (console buffer 32, simulated world, ground station, bench, probe 37) |
| Heap: thread stacks, EKF3, logger buffers | 114 KiB | 16 KiB (bench stack) |
| **Used** | **728 KiB** | 85 KiB |
| Free in the 896 KiB region | 168 KiB | |

What blocks the profiler on this case: a `-prof` build adds 291.5 KiB of bss (the PC
sampler's 40,000-entry table alone is 234 KiB) and 8 KiB of data (measured:
`copter-tuned-prof` against `copter-tuned`), so `copter-ramwide-prof` would need about
1030 KiB of the 896. It fits once the region is larger, which needs the starting image's
memory map changed (not done), or with a sampler table a third the size. A stand-alone
image has the whole 2048 KiB of SRAM less its own stacks: the vehicle's 643 KiB (728 less
the test's 85) leaves about 1.4 MiB, and the profiler fits with room.

### Tuned parameters, variants, profiler

`research/ahrs-cost.md` is the study these belong to: where `Copter::read_AHRS` spends its
time and what lowers it.

| Command | What it is |
|---|---|
| `build.sh copter` | the baseline: Copter-4.7.2's defaults plus `copter/defaults.parm`, all code run in place from RRAM |
| `build.sh copter-ramcode` | `copter` with the code that `read_AHRS` executes (AP_NavEKF3, AP_NavEKF, AP_AHRS, AP_DAL, AP_Math, RVfplib, libm, libgcc; 238 KB) linked into `.data`, so the start-up code copies it to RAM and it runs from there (`RAM_CODE` in `dabao/blob/blob.ld.in`) |
| `build.sh copter-tuned` | what the study applies: `copter-ramcode` with `copter/tuned.parm` on top of the defaults |
| `build.sh copter-ramwide` | `copter-ramcode` with the rest of the main loop's code in RAM too (485 KiB): the recommended baseline (above); not part of `copter-tuned` |
| `build.sh copter-ramwide-auto` | `copter-ramwide` whose ground station uploads a waypoint mission at 40 s and switches to Auto instead of Loiter at 88 s; the last phase is `flight_auto`. See "Stress test" |
| `build.sh copter-nodcm` | `copter` compiled with `AP_AHRS_DCM_ENABLED=0`; measured, not recommended |
| `build.sh copter-ramwide[-nodcm][-fxcov\|-fxmag\|-magr1\|-fxp][-fastsf][-fastm]` | the CPU optimisations of `research/cpu-optimisations.md` on the baseline: DCM compiled out, EKF3's covariance prediction and magnetometer fusion in fixed point (`experiments/fixedpoint`, `copter/fxp/`), bit-identical faster `__divsf3` and `sqrtf` (`experiments/softfloat-fast`), integer libm trigonometry (`experiments/libm-fast`). `copter/cpu_series.sh <port>` runs them all on a board; measured 2026-11-26: idle 54.6 / 49.9 / 40.6% with `-fxp-fastsf-fastm` |
| `build.sh copter-ramwide[...]-micro` | on top of any of the above: four small items that leave every result as it is (`copter/micro/`, tests in `copter/micro/test/run.sh`): AP_Scheduler remembers each task's interval in ticks, `constrain_float` compares bit patterns, `calc_lowpass_alpha_dt` remembers its last results per thread, and the HAL's `millis()` comes from the count of tick periods. Numbers, board and twin, in `research/cpu-optimisations.md` |
| `build.sh <copter case>-fastrate` | that case with `copter/fastrate.parm` on top: Copter's rate thread at 1 kHz, e.g. `copter-fastrate`, `copter-tuned-fastrate` (before `-prof` when both are wanted). See "The 1 kHz rate thread" |
| `build.sh <copter case>-prof` | that case with the profiler, e.g. `copter-prof`, `copter-tuned-prof` |
| `copter/variant.sh <built case> <new name> <file.parm>...` | a built case with other parameter defaults, without compiling: copies the linked image, embeds the case's parameters plus the files', runs the twin. The parameter experiments are in `copter/experiments/` |
| `copter/twin_count/twin_count.py <case>` | exact instructions and calls per function inside `read_AHRS`, from the twin of the unprofiled image (a QEMU TCG plugin); writes `twin-count.md` |
| `copter/twin_count/loop_count.py <case>` | exact instructions of the whole main loop and the timer thread per task, function and library, from the twin; writes `loop-count-tables.md` |
| `copter/compare_runs.py <case>...` | idle, loop rate, loop period and `read_AHRS` of several board runs side by side, the attitude and position error of each run (largest and RMS over every telemetry message of the flight where the log has `COPTER accuracy` lines, otherwise the largest of the ten five-second samples), and a table with the motor frames: which thread sends them, how often, how long after the gyro sample |

Each case is run on the board with `dabao/host/cycle.sh ap-hal/<name> <port>`, like `copter`.

Measured on one Dabao board on 2026-11-12, `copter` → `copter-tuned`, disarmed / Stabilize /
Loiter: idle 32.9 → 36.4%, 22.9 → 28.7%, 12.0 → 16.4%; main loop 397 → 399, 370 → 395,
352 → 385 Hz; `read_AHRS` 27.9 → 24.9%, 35.7 → 28.0%, 34.7 → 27.6% CPU (est.); its
longest run 3.3 → 3.0, 7.8 → 3.8, 7.7 → 3.8 ms.

**The profiler** (`port/profile.h`, `port/profile.c`, compiled in with `PORT_PROFILE`) is two
instruments:

- *Function timer.* The libraries named in `profile_libraries` of `build.sh` (AP_AHRS,
  AP_NavEKF3, AP_NavEKF, AP_DAL) are compiled with `-finstrument-functions`; functions from
  headers and the small functions of `profile_exclude` are left out. For the main thread,
  inside one root function (`AP_AHRS::update`, set in `copter/Bench.cpp`), every call of an
  instrumented function is timed twice: on the clock ("wall") and as the time the main
  thread ran ("cpu", from the kernel's run-time counter at every context switch). Per
  function it keeps calls, own time and time with what it calls, and the longest call; per
  call of the root, which functions ran 200 us or more, the call's length, and the
  breakdown of the longest one.
- *PC sampler.* The 10 kHz tick records the interrupted `mepc` together with the timed
  function the main thread was in, or the thread. This is what attributes time to code
  that is not timed: soft float, libm, the vector classes.

The results are printed at the end of each phase of the flight as `PROF` lines, with the
vehicle's clock stopped, and `copter/profile_report.py` turns them into the "Profile of
`Copter::read_AHRS`" section of `report.md` (it needs `symbols.txt` and `blob.map`, which
`build.sh` writes). In the twin the same build gives the same tables in instructions.

What it costs and how far to trust it:

- One timed call costs 1.6 us on the board (299 instructions): measured at the start of
  every run by timing an empty instrumented function, and subtracted from every figure of
  the report. After the exclusions `read_AHRS` makes about 35 timed calls per loop.
- A `-prof` build is slower than the image it profiles; `research/ahrs-cost.md` has the
  measured difference (idle, loop rate) and the comparison of the corrected `read_AHRS`
  time with the unprofiled image's.
- The sampler looks at tick boundaries and the main loop starts at one, so code that
  always runs at the same distance from the loop's start is hit always or never. Shares of
  soft-float routines inside long functions are good; shares of short functions and of
  other threads are not, and the report takes those from the timer and from FreeRTOS.
- To time other code: add its library to `profile_libraries`, set another root with
  `port_profile_set_root()` (or none: then every instrumented call of the main thread is
  timed), and extend `STEPS` in `copter/profile_report.py` if the report should group it.

### The 1 kHz rate thread

`research/ardupilot-runtime.md`, "Whole vehicle with the 1 kHz rate thread", is the study;
this is how to repeat it and what it found.

```bash
nix develop -c ap_hal_baochip/build.sh copter-tuned-fastrate
nix develop -c ap_hal_baochip/copter/variant.sh copter-tuned-fastrate \
  copter-tuned-fastrate-x-loop_200hz ap_hal_baochip/copter/experiments/fastrate_loop_200hz.parm
```

```bash
dabao/host/cycle.sh ap-hal/copter-tuned-fastrate-x-loop_200hz /dev/cu.usbmodem<serial>1
```

| Parameter file | What it sets |
|---|---|
| `copter/fastrate.parm` (the `-fastrate` suffix) | `FSTRATE_ENABLE 1`, `FSTRATE_DIV 1`: the thread starts at every gyro sample (1 kHz) and ArduPilot lowers and raises its rate by itself |
| `copter/experiments/fastrate_fixed.parm` | `FSTRATE_ENABLE 3`: the rate stays at 1 kHz whatever the load |
| `copter/experiments/fastrate_div2.parm` | fixed at every second sample, 500 Hz |
| `copter/experiments/fastrate_loop_200hz.parm` | main loop at 200 Hz, rate thread fixed at 1 kHz |

Nothing has to be compiled in for it: `HAL_INS_RATE_LOOP 1` in the board header is the
switch, and the thread's code is in every `copter` image. Each `report.md` has a section
"Rate controller and motor output" (which thread sends the motor frames and how many, the
share of the time at 1000 / 500 / 333 Hz, frame period, gyro sample to motor frame, late
frames one by one), and ArduPilot's own "Rate CPU high/normal" messages are in the event
list. A `-fastrate` build fails in the twin when the rate thread sends no frames or the
main loop still sends some.

Measured on one Dabao board on 2026-11-12 (the rows without `fastrate` are runs of the same
day with the same probe; `-x-fixed` is `fastrate_fixed.parm`):

| Phase | Case | Idle | Main loop (Hz) | Motor frames per second | Share of time at 1000 / 500 / 333 Hz (%) | Gyro sample to motor frame mean / p99 / max (us) | Rate thread |
|---|---|---:|---:|---:|---:|---:|---:|
| ground | `copter` | 32.7% | 397 | 397 |  | 743 / 1170 / 1244 |  |
| ground | `copter-fastrate` | 18.8% | 391 | 1000 | 100 / 0 / 0 | 207 / 215 / 222 | 19.1% |
| ground | `copter-fastrate-x-fixed` | 18.8% | 391 | 1000 | 100 / 0 / 0 | 209 / 230 / 242 | 19.2% |
| ground | `copter-tuned` | 35.8% | 398 | 398 |  | 716 / 1170 / 1248 |  |
| ground | `copter-tuned-fastrate` | 21.6% | 394 | 1000 | 100 / 0 / 0 | 211 / 235 / 245 | 19.3% |
| ground | `copter-tuned-fastrate-x-fixed` | 21.7% | 394 | 1000 | 100 / 0 / 0 | 211 / 230 / 245 | 19.3% |
| ground | `copter-tuned-fastrate-x-loop_200hz` | 39.0% | 200 | 1000 | 100 / 0 / 0 | 206 / 215 / 218 | 19.0% |
| Stabilize | `copter` | 22.7% | 370 | 370 |  | 770 / 1265 / 1322 |  |
| Stabilize | `copter-fastrate` | 18.4% | 356 | 506 | 1 / 99 / 0 | 261 / 270 / 281 | 12.8% |
| Stabilize | `copter-fastrate-x-fixed` | 8.7% | 329 | 1000 | 100 / 0 / 0 | 260 / 285 / 1329 | 24.4% |
| Stabilize | `copter-tuned` | 28.1% | 395 | 395 |  | 810 / 1230 / 1309 |  |
| Stabilize | `copter-tuned-fastrate` | 14.7% | 371 | 919 | 84 / 16 / 0 | 264 / 290 / 1352 | 22.7% |
| Stabilize | `copter-tuned-fastrate-x-fixed` | 13.1% | 368 | 1000 | 100 / 0 / 0 | 264 / 290 / 1407 | 24.6% |
| Stabilize | `copter-tuned-fastrate-x-loop_200hz` | 29.1% | 200 | 1000 | 100 / 0 / 0 | 260 / 275 / 285 | 24.3% |
| Loiter | `copter` | 11.8% | 352 | 352 |  | 748 / 1240 / 1320 |  |
| Loiter | `copter-fastrate` | 10.6% | 346 | 343 | 0 / 6 / 94 | 266 / 295 / 308 | 8.8% |
| Loiter | `copter-fastrate-x-fixed` | 2.2% | 297 | 1000 | 100 / 0 / 0 | 263 / 290 / 305 | 24.6% |
| Loiter | `copter-tuned` | 15.9% | 384 | 384 |  | 751 / 1260 / 1312 |  |
| Loiter | `copter-tuned-fastrate` | 11.7% | 372 | 505 | 1 / 99 / 0 | 265 / 275 / 285 | 12.9% |
| Loiter | `copter-tuned-fastrate-x-fixed` | 3.1% | 342 | 1000 | 100 / 0 / 0 | 264 / 275 / 287 | 24.8% |
| Loiter | `copter-tuned-fastrate-x-loop_200hz` | 21.3% | 200 | 1000 | 100 / 0 / 0 | 265 / 290 / 293 | 24.8% |

- On the ground the thread holds 1 kHz in every build and costs 12 to 14 points of idle.
  One iteration takes 191 us of the processor disarmed and 245 us armed, 163 and 210 us
  with its code in RAM (`copter-ramwide-fastrate`).
- In flight, left to itself, ArduPilot lowers the rate because AP_Scheduler reports extra
  loop time (the EKF's long steps), not because the thread falls behind: no gyro sample
  ever waited or was dropped. How long it stays at each rate differs from run to run.
- Fixed at 1 kHz the thread holds its rate and the main loop slows down; with the main loop
  at 200 Hz both hold.
- The motor frame leaves 0.21 ms (disarmed) to 0.27 ms (armed) after its gyro sample,
  against 0.7 to 0.8 ms with the rate controller in the main loop.
- The first run showed one frame a second up to 1.5 ms late: the lock defect under
  "Locks" above. After the fix 14 of 700,234 frames were still 0.85 to 1.43 ms late; that
  is not explained.

Not verified: a real IMU and gyro rates above 1 kHz, the harmonic notch (off by default),
fast attitude logging from the thread, closed-loop flight.

### Stress test

`research/ardupilot-runtime.md`, "Stress test", is the study: the baseline with the load a
real quadcopter adds and the flight above lacks, each item switchable.

```bash
nix develop -c ap_hal_baochip/build.sh copter-ramwide
nix develop -c ap_hal_baochip/build.sh copter-ramwide-auto
nix develop -c ap_hal_baochip/copter/variant.sh copter-ramwide copter-ramwide-x-stress_imu2 \
  ap_hal_baochip/copter/experiments/stress_imu2.parm
nix develop -c ap_hal_baochip/copter/variant.sh copter-ramwide-auto copter-ramwide-stress \
  ap_hal_baochip/copter/experiments/stress_*.parm
```

| File or case | Item |
|---|---|
| `experiments/stress_imu2.parm` | `EK3_IMU_MASK 3`: a second simulated IMU and an EKF3 core on each |
| `experiments/stress_notch.parm` | throttle-based harmonic notch, harmonics 1 and 2, double, on all IMUs |
| `experiments/stress_log.parm` | default log selection plus attitude and IMU at loop rate |
| `experiments/stress_mavlink.parm` | all streams at 10 Hz on serial0, and a second link on serial1 at 57600 baud |
| `experiments/stress_gps10.parm` | `GPS1_RATE_MS 100`: the simulated receiver at 10 Hz |
| `copter-ramwide-auto` | a waypoint mission uploaded at 40 s, Auto instead of Loiter at 88 s |
| `copter-ramwide-stress`, `copter-ramwide-stress-loiter` | all of them, with Auto and with Loiter |

Measured on one Dabao board on 2026-11-13, idle ground / Stabilize / Loiter and main loop in
flight:

| Case | Idle | Main loop Stabilize / Loiter (Hz) |
|---|---|---|
| `copter-ramwide` | 40.5 / 30.1 / 19.0% | 376 / 371 |
| `copter-ramwide-x-stress_imu2` | 25.2 / 13.4 / 7.5% | 334 / 306 |
| `copter-ramwide-x-stress_notch` | 40.0 / 27.2 / 16.9% | 373 / 363 |
| `copter-ramwide-x-stress_log` | 40.4 / 27.7 / 16.8% | 376 / 370 |
| `copter-ramwide-x-stress_mavlink` | 38.9 / 28.7 / 17.6% | 376 / 370 |
| `copter-ramwide-x-stress_gps10` | 39.9 / 29.7 / 18.8% | 372 / 366 |
| `copter-ramwide-auto` (Auto in place of Loiter) | 40.3 / 30.0 / 22.2% | 376 / 373 |
| `copter-ramwide-stress-loiter` (all) | 21.9 / 6.7 / 2.5% | 294 / 275 |
| `copter-ramwide-stress` (all, Auto) | 21.3 / 6.6 / 3.6% | 294 / 280 |

The second EKF3 core is the large item; the rest add up to 3 to 7 points. The drivers that
need hardware (IMU reads over SPI above all) are estimated at another 11 to 20 points.

## What an in-tree port would touch upstream

The HAL builds out of tree by shadowing `AP_HAL/board/empty.h` and selecting
`HAL_BOARD_EMPTY`. A real `CONFIG_HAL_BOARD` value needs changes in ArduPilot itself:

- `libraries/AP_HAL/AP_HAL_Boards.h`: `HAL_BOARD_BAOCHIP` and the include of the board header
- `libraries/AP_HAL/board/baochip.h`: new
- `libraries/AP_HAL_Baochip/`: new
- `Tools/ardupilotwaf/boards.py`: a board class with the RISC-V toolchain and flags, plus a
  waf tool for linking and image signing
- `libraries/AP_HAL/Device.h`, `libraries/AP_Common/c++.cpp`, `libraries/AP_Filesystem/*`:
  each has per-board conditionals (checked by searching for `HAL_BOARD_QURT`)
