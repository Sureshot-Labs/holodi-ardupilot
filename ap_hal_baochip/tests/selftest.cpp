// Stage 1: AP_HAL_Baochip's scheduler, clock and locks, checked through the
// AP_HAL interfaces that ArduPilot uses.
//
// Output (times in nanoseconds unless the name says otherwise):
//   HALTEST priority ...   FreeRTOS level of each ArduPilot priority base
//   HALTEST preempt ...    order in which threads of three priorities ran
//   HALTEST timer ...      interval between calls of a 1 kHz timer process
//   HALTEST pre_scheduler  delays and the interrupt enable before the scheduler runs
//   HALTEST timer_starved  the timer thread after it could not run for 20 ms
//   HALTEST io_process ... calls of an IO process
//   HALTEST delay ...      error of Scheduler::delay_microseconds(), and how
//                          often it returned early
//   HALTEST mutex|pi ...   HAL_Semaphore: recursion, timeout, priority inheritance
//   HALTEST isr ...        HAL_BinarySemaphore::signal_ISR() to thread running
//   HALTEST clock ...      AP_HAL::micros64() monotonicity: free running, across
//                          a tick with interrupts off, a console flush and a
//                          world pause
//   HALTEST pause_holds    interrupts and clock inside a world pause
//   HALTEST uart_* ...     UART2 through Baochip::HostUART: what is on the wire,
//                          and with RX wired to TX (the twin) the data path,
//                          a full receive ring and the interrupt path
//   HALTEST bio_uart_* ... the same for the BIO UART with its receiver on its
//                          own TX pin (a loopback on the chip, no wire), then
//                          a stream at each rate of BIO_UART_RATES, then
//                          what is on the wire from PC8 to PC7 (bio_uart_pins_*)

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL_Baochip/HostUART.h>
#include <AP_HAL_Baochip/Scheduler.h>

#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "baochip_port.h"
#include "stats.h"

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// The host's free-running counter (dabao/blob/platform_blob.c): the only
// clock there is before the scheduler runs.
extern "C" uint64_t bench_instret(void);

namespace {

using Base = AP_HAL::Scheduler::priority_base;

const uint32_t FULL_RUN_SAMPLES = 100000;
const uint32_t CLOCK_TEST_SECONDS = 180;
const uint16_t PRE_SCHEDULER_DELAY_MS = 2;
const uint16_t PRE_SCHEDULER_DELAY_US = 300;
const uint32_t STARVED_MS = 20;
const uint32_t AFTER_STARVED_MS = 30;
const uint32_t IO_WINDOW_MS = 50;
const uint32_t UART_BAUD = 115200;
const uint16_t UART_RX_BYTES = 256;
const uint16_t UART_TX_BYTES = 512;
const uint32_t UART_PROBE_BYTES = 64;
const uint32_t UART_STREAM_BYTES = 2000;
const uint32_t UART_OVERRUN_BYTES = 600;
const uint32_t UART_WAIT_MS = 2000;
// The rates the BIO UART streams at, in its loopback: the GPS's 9600 and its
// ArduPilot rates, and twice the highest for the margin.
const uint32_t BIO_UART_RATES[] = {9600, 57600, 230400, 460800, 921600};
// About 0.2 s on the wire at 9600 baud.
const uint32_t SLOW_STREAM_BYTES = 200;
const uint32_t SLOW_STREAM_BELOW_BAUD = 57600;

// Letters only: nothing a receiver on the wire would take for the start of a
// message ('$' for NMEA, 0xb5 for u-blox).
uint8_t uart_pattern(uint32_t i)
{
    return uint8_t('A' + (i * 7u + i / 26u) % 26u);
}

// Taken in main(), before the scheduler runs.
struct {
    bool interrupts_on;
    uint32_t delay_ms_ticks;
    uint32_t delay_us_ticks;
} pre_scheduler;

uint32_t scaled(uint32_t full, uint32_t at_least)
{
    const uint64_t count = uint64_t(full) * port_test_samples() / FULL_RUN_SAMPLES;
    return count < at_least ? at_least : uint32_t(count);
}

int64_t now_ns()
{
    return int64_t(port_ticks64() * 1000u / (port_ticks_per_second() / 1000000u));
}

volatile float spin_seed = 1.5f;
volatile float spin_sink;

// A fixed piece of soft-float work.
void float_chunk()
{
    float x = spin_seed;
    for (int i = 0; i < 16; i++) {
        x = x * 1.0001f + 0.25f;
    }
    spin_sink = x;
}

class Tests {
public:
    void run();

private:
    void report_pre_scheduler();
    void priorities();
    void preemption();
    void timer_process(const char *load, bool busy);
    void timer_after_starvation();
    void io_process();
    void delays();
    void mutex();
    void priority_inheritance();
    void interrupt_signal();
    void clock();
    void clock_across_masked_tick();
    void clock_across_stops();
    void pause_holds();
    void uart();
    void bio_uart();
    void uart_line(Baochip::HostUART &port, const char *kind, uint32_t baud);
    bool uart_stream(Baochip::HostUART &port, const char *kind, uint32_t bytes);
    void uart_overrun(Baochip::HostUART &port, const char *kind);

    void high_thread();
    void low_thread();
    void busy_thread();
    void timer_probe();
    void io_probe() { _io_calls = _io_calls + 1; }
    void lock_holder_thread();
    void pi_low_thread();
    void pi_bystander_thread();
    void pi_medium_thread();
    void pi_high_thread();
    void isr_thread();
    static void tick_hook();
    void note(char c) { _order[_order_length++] = c; }

    static Tests *_self;
    HAL_BinarySemaphore _high_go, _low_go, _busy_go, _holder_go, _holder_done;
    HAL_BinarySemaphore _pi_low_go, _pi_medium_go, _pi_high_go, _pi_done, _isr_signal;
    HAL_BinarySemaphore _pi_bystander_go;
    HAL_Semaphore _lock;
    HAL_Semaphore _outer_lock;
    char _order[16];
    uint32_t _order_length;
    bool _high_in_main_thread;
    volatile bool _busy;
    volatile bool _probe_on;
    int64_t _probe_last_ns;
    Stats _interval{-100000, 200};
    volatile uint32_t _io_calls;
    volatile uint32_t _holder_take_ms;
    bool _holder_took;
    int64_t _holder_elapsed_ns;
    bool _holder_nonblocking_took;
    uint32_t _pi_low_level_while_held;
    uint32_t _pi_low_level_after_give;
    volatile uint32_t _isr_divider;
    volatile bool _isr_on;
    uint32_t _isr_wanted;
    Stats _isr_latency{0, 50};
};

Tests *Tests::_self;

void Tests::report_pre_scheduler()
{
    const uint32_t ticks_per_us = port_ticks_per_second() / 1000000u;
    printf("HALTEST pre_scheduler interrupts_on_at_entry=%d interrupts_on_in_main=%d "
           "delay_ms=%u delay_ms_took_us=%lu delay_us=%u delay_us_took_us=%lu\n",
           port_interrupts_on_at_entry(), int(pre_scheduler.interrupts_on),
           unsigned(PRE_SCHEDULER_DELAY_MS),
           (unsigned long)(pre_scheduler.delay_ms_ticks / ticks_per_us),
           unsigned(PRE_SCHEDULER_DELAY_US),
           (unsigned long)(pre_scheduler.delay_us_ticks / ticks_per_us));
}

void Tests::priorities()
{
    const struct {
        const char *name;
        Base base;
        int8_t offset;
    } cases[] = {
        {"IO", Base::PRIORITY_IO, 0},           {"SCRIPTING", Base::PRIORITY_SCRIPTING, 0},
        {"STORAGE", Base::PRIORITY_STORAGE, 0}, {"UART", Base::PRIORITY_UART, 0},
        {"I2C", Base::PRIORITY_I2C, 0},         {"RCIN", Base::PRIORITY_RCIN, 0},
        {"CAN", Base::PRIORITY_CAN, 0},         {"MAIN", Base::PRIORITY_MAIN, 0},
        {"TIMER", Base::PRIORITY_TIMER, 0},     {"SPI", Base::PRIORITY_SPI, 0},
        {"RCOUT", Base::PRIORITY_RCOUT, 0},     {"RCOUT", Base::PRIORITY_RCOUT, 1},
        {"BOOST", Base::PRIORITY_BOOST, 0},     {"BOOST", Base::PRIORITY_BOOST, 5},
    };
    for (const auto &c : cases) {
        printf("HALTEST priority base=%s offset=%d level=%u\n", c.name, int(c.offset),
               unsigned(Baochip::Scheduler::thread_priority(c.base, c.offset)));
    }
}

void Tests::high_thread()
{
    for (;;) {
        _high_go.wait_blocking();
        _high_in_main_thread = hal.scheduler->in_main_thread();
        note('H');
    }
}

void Tests::low_thread()
{
    for (;;) {
        _low_go.wait_blocking();
        note('L');
    }
}

// The main thread wakes a lower and a higher thread: the higher one must run
// at once, the lower one only when the main thread sleeps.
void Tests::preemption()
{
    _order_length = 0;
    _low_go.signal();
    note('m');
    _high_go.signal();
    note('M');
    hal.scheduler->delay(2);
    _order[_order_length] = '\0';
    printf("HALTEST preempt order=%s expected=mHML main_in_main_thread=%d high_in_main_thread=%d\n",
           _order, int(hal.scheduler->in_main_thread()), int(_high_in_main_thread));

    const unsigned before = unsigned(uxTaskPriorityGet(nullptr));
    hal.scheduler->delay_microseconds_boost(300);
    const unsigned boosted = unsigned(uxTaskPriorityGet(nullptr));
    hal.scheduler->boost_end();
    printf("HALTEST boost level_before=%u level_boosted=%u level_after=%u\n", before, boosted,
           unsigned(uxTaskPriorityGet(nullptr)));
}

void Tests::busy_thread()
{
    for (;;) {
        _busy_go.wait_blocking();
        while (_busy) {
            float_chunk();
        }
    }
}

void Tests::timer_probe()
{
    if (!_probe_on) {
        return;
    }
    const int64_t now = now_ns();
    if (_probe_last_ns != 0) {
        _interval.add(int32_t(now - _probe_last_ns - 1000000));
    }
    _probe_last_ns = now;
}

// Deviation of the interval between two calls of a timer process from 1 ms,
// with the main thread asleep or computing.
void Tests::timer_process(const char *load, bool busy)
{
    const uint32_t wanted = scaled(5000, 100);
    _interval.reset();
    _probe_last_ns = 0;
    const uint64_t start_us = AP_HAL::micros64();
    _probe_on = true;
    while (_interval.n < wanted) {
        if (busy) {
            float_chunk();
        } else {
            hal.scheduler->delay(1);
        }
    }
    _probe_on = false;
    const uint64_t elapsed_us = AP_HAL::micros64() - start_us;
    char fields[96];
    snprintf(fields, sizeof(fields), "main=%s calls_per_1000s=%lu", load,
             (unsigned long)(uint64_t(_interval.n) * 1000000000u / elapsed_us));
    _interval.print("HALTEST timer_interval_error_ns", fields);
}

// The main thread, boosted above the timer thread, computes for 20 ms. A
// timer thread that then made up for the calls it missed would call the
// timer processes twenty times in a row.
void Tests::timer_after_starvation()
{
    hal.scheduler->delay_microseconds_boost(100);
    const uint64_t end = AP_HAL::micros64() + STARVED_MS * 1000u;
    while (AP_HAL::micros64() < end) {
    }
    _interval.reset();
    _probe_last_ns = 0;
    _probe_on = true;
    hal.scheduler->boost_end();
    hal.scheduler->delay(AFTER_STARVED_MS);
    _probe_on = false;
    const long shortest_us = _interval.n != 0 ? (long(_interval.min) + 1000000) / 1000 : 0;
    printf("HALTEST timer_starved starved_ms=%lu window_ms=%lu calls=%lu "
           "shortest_interval_us=%ld\n",
           (unsigned long)STARVED_MS, (unsigned long)AFTER_STARVED_MS,
           (unsigned long)(_interval.n + 1), shortest_us);
}

void Tests::io_process()
{
    const uint32_t before = _io_calls;
    hal.scheduler->delay(IO_WINDOW_MS);
    printf("HALTEST io_process window_ms=%lu calls=%lu\n", (unsigned long)IO_WINDOW_MS,
           (unsigned long)(_io_calls - before));
}

// Error of delay_microseconds(), called at a random point of the tick, with
// a lower-priority thread computing all the time. `early` counts the calls
// that returned before the time was over on the clock drivers use
// (AP_HAL::micros64()).
void Tests::delays()
{
    const uint16_t lengths[] = {1, 10, 50, 100, 300, 500, 1000, 2500};
    const uint32_t wanted = scaled(2000, 50);
    uint32_t random = 0x2545F491u;
    _busy = true;
    _busy_go.signal();
    for (const uint16_t us : lengths) {
        Stats error(-200000, 500);
        uint32_t early = 0;
        for (uint32_t i = 0; i < wanted; i++) {
            random = random * 1664525u + 1013904223u;
            const int64_t phase_end = now_ns() + (random >> 16) % 100000u;
            while (now_ns() < phase_end) {
            }
            const uint64_t start_us = AP_HAL::micros64();
            const int64_t start = now_ns();
            hal.scheduler->delay_microseconds(us);
            error.add(int32_t(now_ns() - start - int64_t(us) * 1000));
            early += AP_HAL::micros64() - start_us < us;
        }
        char fields[48];
        snprintf(fields, sizeof(fields), "us=%u early=%lu", unsigned(us), (unsigned long)early);
        error.print("HALTEST delay_error_ns", fields);
        port_progress();
    }
    _busy = false;

    const int64_t start = now_ns();
    hal.scheduler->delay(20);
    printf("HALTEST delay_ms ms=20 elapsed_us=%ld\n", long((now_ns() - start) / 1000));
}

void Tests::lock_holder_thread()
{
    for (;;) {
        _holder_go.wait_blocking();
        const int64_t start = now_ns();
        _holder_nonblocking_took = _lock.take_nonblocking();
        _holder_took = _holder_nonblocking_took || _lock.take(_holder_take_ms);
        _holder_elapsed_ns = now_ns() - start;
        if (_holder_took) {
            _lock.give();
        }
        _holder_done.signal();
    }
}

// The main thread holds the lock twice; another thread must not get it until
// both are given back, and its take() must time out when asked to. The other
// thread is above the main thread, which has its priority while it waits and
// must be back at its own once the lock is given, although it holds a second
// lock that nobody wants.
void Tests::mutex()
{
    _outer_lock.take_blocking();
    _lock.take_blocking();
    _lock.take_blocking();
    _lock.give();
    _holder_take_ms = 20;
    _holder_go.signal();
    _holder_done.wait_blocking();
    printf("HALTEST mutex case=held_once_of_twice other_took=%d timeout_ms=20 waited_us=%ld\n",
           int(_holder_took), long(_holder_elapsed_ns / 1000));
    _lock.give();
    const unsigned level_after_give = unsigned(uxTaskPriorityGet(nullptr));
    _holder_go.signal();
    _holder_done.wait_blocking();
    _outer_lock.give();
    printf("HALTEST mutex case=released other_took=%d nonblocking=%d main_level_after_give=%u "
           "main_level=%u\n",
           int(_holder_took), int(_holder_nonblocking_took), level_after_give,
           unsigned(Baochip::Scheduler::thread_priority(Base::PRIORITY_MAIN, 0)));
}

void Tests::pi_low_thread()
{
    for (;;) {
        _pi_low_go.wait_blocking();
        _order_length = 0;
        // A second lock, held throughout, as ArduCopter's main loop holds
        // AP_Scheduler's. A thread of this thread's own level waits for it,
        // which is no reason to stay at a higher one.
        _outer_lock.take_blocking();
        _lock.take_blocking();
        _pi_bystander_go.signal();
        hal.scheduler->delay(1);
        _pi_high_go.signal(); // runs at once and blocks on the lock
        _pi_low_level_while_held = uint32_t(uxTaskPriorityGet(nullptr));
        _pi_medium_go.signal();
        for (int i = 0; i < 200; i++) {
            float_chunk();
        }
        _lock.give();
        _pi_low_level_after_give = uint32_t(uxTaskPriorityGet(nullptr));
        note('L');
        _outer_lock.give();
        _pi_done.signal();
    }
}

void Tests::pi_bystander_thread()
{
    for (;;) {
        _pi_bystander_go.wait_blocking();
        _outer_lock.take_blocking();
        _outer_lock.give();
    }
}

void Tests::pi_medium_thread()
{
    for (;;) {
        _pi_medium_go.wait_blocking();
        note('M');
    }
}

void Tests::pi_high_thread()
{
    for (;;) {
        _pi_high_go.wait_blocking();
        _lock.take_blocking();
        note('H');
        _lock.give();
    }
}

// A low thread holds the lock that a high thread wants while a medium thread
// is ready: with priority inheritance the high thread gets the lock before
// the medium thread runs. The inherited priority ends with that lock, although
// the low thread still holds another one that a thread of its own level waits
// for: the medium thread runs before the low thread goes on ("HML").
void Tests::priority_inheritance()
{
    _pi_low_go.signal();
    _pi_done.wait_blocking();
    hal.scheduler->delay(1);
    _order[_order_length] = '\0';
    printf("HALTEST pi order=%s expected=HML low_level=%u low_level_while_held=%lu "
           "low_level_after_give=%lu high_level=%u\n",
           _order, unsigned(Baochip::Scheduler::thread_priority(Base::PRIORITY_IO, 0)),
           (unsigned long)_pi_low_level_while_held, (unsigned long)_pi_low_level_after_give,
           unsigned(Baochip::Scheduler::thread_priority(Base::PRIORITY_TIMER, 0)));
}

void Tests::tick_hook()
{
    Tests &t = *_self;
    if (t._isr_on && ++t._isr_divider >= PORT_TICK_HZ / 1000u) {
        t._isr_divider = 0;
        t._isr_signal.signal_ISR();
    }
}

void Tests::isr_thread()
{
    const uint64_t period = port_ticks_per_second() / PORT_TICK_HZ;
    const uint32_t ticks_per_us = port_ticks_per_second() / 1000000u;
    for (;;) {
        _isr_signal.wait_blocking();
        const uint64_t since = port_ticks64() % period;
        if (_isr_latency.n < _isr_wanted) {
            _isr_latency.add(int32_t(since * 1000u / ticks_per_us));
        }
    }
}

// A binary semaphore signalled from the tick interrupt at 1 kHz: time from
// the timer expiry until the waiting thread runs.
void Tests::interrupt_signal()
{
    _isr_wanted = scaled(5000, 100);
    _isr_latency.reset();
    port_set_tick_hook(tick_hook);
    _isr_on = true;
    while (_isr_latency.n < _isr_wanted) {
        hal.scheduler->delay(5);
    }
    _isr_on = false;
    port_set_tick_hook(nullptr);
    _isr_latency.print("HALTEST isr_to_thread_ns", "rate_hz=1000");

    HAL_BinarySemaphore never;
    const int64_t start = now_ns();
    const bool got = never.wait(1500);
    printf("HALTEST wait_timeout us=1500 got=%d waited_us=%ld\n", int(got),
           long((now_ns() - start) / 1000));
}

// The clock is read with interrupts off across the moment the tick timer
// expires: it must keep counting although the handler has not run yet.
void Tests::clock_across_masked_tick()
{
    const uint32_t trials = scaled(2000, 50);
    uint32_t backwards = 0;
    uint32_t stalled = 0;
    for (uint32_t i = 0; i < trials; i++) {
        // start 25 to 35 us before the tick
        for (uint32_t phase = 0; phase < 65 || phase > 75;) {
            phase = uint32_t(AP_HAL::micros64() % PORT_TICK_US);
        }
        uint32_t saved;
        __asm__ volatile("csrrci %0, mstatus, 8" : "=r"(saved));
        const uint64_t first = AP_HAL::micros64();
        uint64_t previous = first;
        for (int reads = 0; reads < 400 && previous - first < 60; reads++) {
            const uint64_t now = AP_HAL::micros64();
            backwards += now < previous;
            previous = now;
        }
        __asm__ volatile("csrs mstatus, %0" : : "r"(saved & 8u));
        stalled += previous - first < 60;
    }
    printf("HALTEST clock_masked_tick trials=%lu backwards=%lu stalled=%lu\n", (unsigned long)trials,
           (unsigned long)backwards, (unsigned long)stalled);
}

// The clock is read just before and just after the port stops it for a
// console flush or a world pause: it must not step back, and it must not
// jump. Flushes start at random points of the tick period, pauses in each of
// its last 15 microseconds, where the timer cannot be restarted with what is
// left of the period; the clock is then followed into the next period.
void Tests::clock_across_stops()
{
    uint32_t random = 0x9E3779B9u;
    uint32_t backwards = 0;
    uint32_t largest_step = 0;
    const auto note = [&](uint64_t before, uint64_t after) {
        backwards += after < before;
        if (after > before && after - before > largest_step) {
            largest_step = uint32_t(after - before);
        }
    };

    const uint32_t flushes = scaled(300, 30);
    for (uint32_t i = 0; i < flushes; i++) {
        random = random * 1664525u + 1013904223u;
        const uint32_t wanted = (random >> 16) % (PORT_TICK_US - 3u);
        for (uint32_t phase = PORT_TICK_US; phase < wanted || phase > wanted + 3u;) {
            phase = uint32_t(AP_HAL::micros64() % PORT_TICK_US);
        }
        const uint64_t before = AP_HAL::micros64();
        port_console_flush();
        note(before, AP_HAL::micros64());
    }
    printf("HALTEST clock_stopped by=console_flush trials=%lu backwards=%lu largest_step_us=%lu\n",
           (unsigned long)flushes, (unsigned long)backwards, (unsigned long)largest_step);
    port_progress();

    backwards = 0;
    largest_step = 0;
    const uint32_t pauses = scaled(6000, 300);
    const uint32_t first_phase = PORT_TICK_US - 15u;
    for (uint32_t i = 0; i < pauses; i++) {
        const uint32_t wanted = first_phase + i % 15u;
        for (uint32_t phase = 0; phase < wanted;) {
            phase = uint32_t(AP_HAL::micros64() % PORT_TICK_US);
        }
        uint64_t before = AP_HAL::micros64();
        port_world_pause();
        port_world_resume();
        // on into the next tick period
        do {
            const uint64_t after = AP_HAL::micros64();
            note(before, after);
            before = after;
        } while (before % PORT_TICK_US >= first_phase);
    }
    printf("HALTEST clock_stopped by=world_pause trials=%lu backwards=%lu largest_step_us=%lu\n",
           (unsigned long)pauses, (unsigned long)backwards, (unsigned long)largest_step);
    port_progress();
}

// Inside a world pause the test takes and gives a lock, which is a FreeRTOS
// critical section, and then computes for longer than a tick period: the
// interrupts must stay off and the clock must not move. (An interrupt that
// does arrive ends the test in the port: interrupt_in_world_pause.)
void Tests::pause_holds()
{
    const uint32_t trials = scaled(400, 20);
    uint32_t interrupts_came_on = 0;
    uint32_t clock_moved = 0;
    for (uint32_t i = 0; i < trials; i++) {
        port_world_pause();
        const uint64_t before = AP_HAL::micros64();
        {
            WITH_SEMAPHORE(_lock);
        }
        uint32_t mstatus;
        __asm__ volatile("csrr %0, mstatus" : "=r"(mstatus));
        interrupts_came_on += (mstatus & 8u) != 0;
        for (int chunk = 0; chunk < 100; chunk++) {
            float_chunk();
        }
        clock_moved += AP_HAL::micros64() != before;
        port_world_resume();
    }
    printf("HALTEST pause_holds trials=%lu interrupts_came_on=%lu clock_moved=%lu\n",
           (unsigned long)trials, (unsigned long)interrupts_came_on, (unsigned long)clock_moved);
}

void Tests::clock()
{
    const uint64_t duration_us = uint64_t(scaled(CLOCK_TEST_SECONDS * 1000u, 500)) * 1000u;
    const uint64_t start = AP_HAL::micros64();
    const TickType_t start_tick = xTaskGetTickCount();
    uint64_t previous = start;
    uint64_t reads = 0;
    uint32_t backwards = 0;
    uint32_t largest_step = 0;
    while (previous - start < duration_us) {
        const uint64_t now = AP_HAL::micros64();
        backwards += now < previous;
        if (now > previous && now - previous > largest_step) {
            largest_step = uint32_t(now - previous);
        }
        previous = now;
        reads++;
        // three minutes without output: tell the port's hang guard that this is meant
        if ((reads & 0xffffu) == 0) {
            port_progress();
        }
    }
    const uint64_t tick_us = uint64_t(xTaskGetTickCount() - start_tick) * PORT_TICK_US;
    printf("HALTEST clock seconds=%lu reads=%lu backwards=%lu largest_step_us=%lu "
           "elapsed_us=%lu kernel_tick_us=%lu millis=%lu\n",
           (unsigned long)(duration_us / 1000000u), (unsigned long)reads, (unsigned long)backwards,
           (unsigned long)largest_step, (unsigned long)(previous - start), (unsigned long)tick_us,
           (unsigned long)AP_HAL::millis());
    clock_across_masked_tick();
}

// Sends `bytes` through the loop and checks each byte that comes back,
// writing what fits and reading what is there.
bool Tests::uart_stream(Baochip::HostUART &port, const char *kind, uint32_t bytes)
{
    Baochip::HostUART::Counters before;
    port.counters(before);
    uint32_t sent = 0;
    uint32_t received = 0;
    uint32_t wrong = 0;
    const uint32_t start_ms = AP_HAL::millis();
    while (received < bytes && AP_HAL::millis() - start_ms < UART_WAIT_MS) {
        uint8_t chunk[100];
        uint32_t n = bytes - sent;
        n = n < sizeof(chunk) ? n : sizeof(chunk);
        n = n < port.txspace() ? n : port.txspace();
        for (uint32_t i = 0; i < n; i++) {
            chunk[i] = uart_pattern(sent + i);
        }
        sent += port.write(chunk, n);
        const ssize_t got = port.read(chunk, sizeof(chunk));
        for (ssize_t i = 0; i < got; i++) {
            wrong += chunk[i] != uart_pattern(received + uint32_t(i));
        }
        received += got > 0 ? uint32_t(got) : 0;
        hal.scheduler->delay(1);
    }
    Baochip::HostUART::Counters after;
    port.counters(after);
    const uint32_t errors = after.line_errors - before.line_errors;
    printf("HALTEST %s_stream baud=%lu actual_baud=%lu bytes=%lu sent=%lu received=%lu "
           "wrong=%lu line_errors=%lu ms=%lu\n",
           kind, (unsigned long)port.get_baud_rate(), (unsigned long)after.actual_baud,
           (unsigned long)bytes, (unsigned long)sent, (unsigned long)received,
           (unsigned long)wrong, (unsigned long)errors,
           (unsigned long)(AP_HAL::millis() - start_ms));
    return wrong == 0 && errors == 0 && received == bytes;
}

// Sends more than the receive ring holds without reading: what does not fit
// must be counted as dropped, the rest must arrive in order.
void Tests::uart_overrun(Baochip::HostUART &port, const char *kind)
{
    Baochip::HostUART::Counters before;
    port.counters(before);
    uint32_t sent = 0;
    const uint32_t start_ms = AP_HAL::millis();
    while (sent < UART_OVERRUN_BYTES && AP_HAL::millis() - start_ms < UART_WAIT_MS) {
        uint8_t chunk[100];
        uint32_t n = UART_OVERRUN_BYTES - sent;
        n = n < sizeof(chunk) ? n : sizeof(chunk);
        n = n < port.txspace() ? n : port.txspace();
        for (uint32_t i = 0; i < n; i++) {
            chunk[i] = uart_pattern(i);
        }
        sent += port.write(chunk, n);
        hal.scheduler->delay(1);
    }
    // What is still in the transmit ring (the BIO UART sends 8 bytes per
    // millisecond from the timer thread), then the last bytes on the wire.
    while (port.tx_pending() && AP_HAL::millis() - start_ms < 2 * UART_WAIT_MS) {
        hal.scheduler->delay(1);
    }
    hal.scheduler->delay(20);
    const uint32_t waiting = port.available();
    uint32_t received = 0;
    uint8_t chunk[100];
    for (ssize_t got; (got = port.read(chunk, sizeof(chunk))) > 0;) {
        received += uint32_t(got);
    }
    Baochip::HostUART::Counters after;
    port.counters(after);
    printf("HALTEST %s_overrun ring_bytes=%u sent=%lu waiting=%lu received=%lu dropped=%lu\n",
           kind, unsigned(UART_RX_BYTES), (unsigned long)sent, (unsigned long)waiting,
           (unsigned long)received,
           (unsigned long)(after.ring_overruns - before.ring_overruns));
}

// One line through the driver that ArduPilot gets for a real serial port, at
// `baud`: a probe that says what the wire does, and when it loops back, a
// stream, a full receive ring and the interrupt path. Ends the port.
void Tests::uart_line(Baochip::HostUART &port, const char *kind, uint32_t baud)
{
    port.begin(baud, UART_RX_BYTES, UART_TX_BYTES);
    uint8_t probe[UART_PROBE_BYTES];
    for (uint32_t i = 0; i < UART_PROBE_BYTES; i++) {
        probe[i] = uart_pattern(i);
    }
    const uint32_t queued = port.write(probe, UART_PROBE_BYTES);
    // 64 bytes take 5.6 ms at 115200 baud
    hal.scheduler->delay(20);
    const bool tx_done = !port.tx_pending();
    uint8_t back[UART_RX_BYTES];
    const ssize_t got = port.read(back, sizeof(back));
    uint32_t equal = 0;
    for (ssize_t i = 0; i < got && uint32_t(i) < UART_PROBE_BYTES; i++) {
        equal += back[i] == probe[i];
    }
    const char *wire = "data";
    if (got <= 0) {
        wire = "silent";
    } else if (uint32_t(got) == UART_PROBE_BYTES && equal == UART_PROBE_BYTES) {
        wire = "loopback";
    }
    Baochip::HostUART::Counters c;
    port.counters(c);
    printf("HALTEST %s_wire host=yes wire=%s baud=%lu actual_baud=%lu queued=%lu tx_done=%d "
           "received=%ld\n",
           kind, wire, (unsigned long)baud, (unsigned long)c.actual_baud,
           (unsigned long)queued, int(tx_done), long(got));
    bool stream_ok = false;
    if (strcmp(wire, "loopback") == 0) {
        stream_ok = uart_stream(port, kind, UART_STREAM_BYTES);
        uart_overrun(port, kind);
    }
    port.counters(c);
    printf("HALTEST %s_counters interrupts=%lu interrupt_bytes=%lu poll_bytes=%lu "
           "line_errors=%lu ring_overruns=%lu tx_bytes=%lu stream_ok=%d\n",
           kind, (unsigned long)c.interrupts, (unsigned long)c.interrupt_bytes,
           (unsigned long)c.poll_bytes, (unsigned long)c.line_errors,
           (unsigned long)c.ring_overruns, (unsigned long)c.tx_bytes, int(stream_ok));
    port.end();
}

// UART2. What arrives depends on the wire: in the twin RX is wired to TX; on
// a Dabao with nothing on PB13 nothing arrives, and with a receiver there its
// bytes do.
void Tests::uart()
{
    Baochip::HostUART *port = Baochip::HostUART::get();
    if (port == nullptr) {
        printf("HALTEST uart_wire host=none\n");
        return;
    }
    uart_line(*port, "uart", UART_BAUD);
}

// The BIO UART. First with its receiver on the TX pin, which needs no wire
// and loops back on a Dabao as in the twin: the whole data path at 115200
// baud, then a stream at each rate. Then with the receiver on PC7: silent on
// a board with nothing there, a loopback with PC8 joined to PC7, a device's
// bytes otherwise. Drives PC8 (header pin 7), which must have nothing on it
// but a device's RX or that jumper.
void Tests::bio_uart()
{
    Baochip::HostUART *port = Baochip::HostUART::get_bio();
    if (port == nullptr) {
        printf("HALTEST bio_uart_wire host=none\n");
        return;
    }
    port->set_loopback(true);
    uart_line(*port, "bio_uart", UART_BAUD);
    for (const uint32_t baud : BIO_UART_RATES) {
        port->begin(baud, UART_RX_BYTES, UART_TX_BYTES);
        const uint32_t bytes = baud < SLOW_STREAM_BELOW_BAUD ? SLOW_STREAM_BYTES
                                                             : UART_STREAM_BYTES;
        uart_stream(*port, "bio_uart_rate", bytes);
        port->end();
    }
    port->set_loopback(false);
    uart_line(*port, "bio_uart_pins", UART_BAUD);
}

void Tests::run()
{
    _self = this;
    AP_HAL::Scheduler &sched = *hal.scheduler;
    const struct {
        AP_HAL::MemberProc proc;
        const char *name;
        Base base;
    } threads[] = {
        {FUNCTOR_BIND_MEMBER(&Tests::high_thread, void), "high", Base::PRIORITY_TIMER},
        {FUNCTOR_BIND_MEMBER(&Tests::low_thread, void), "low", Base::PRIORITY_IO},
        {FUNCTOR_BIND_MEMBER(&Tests::busy_thread, void), "busy", Base::PRIORITY_IO},
        {FUNCTOR_BIND_MEMBER(&Tests::lock_holder_thread, void), "holder", Base::PRIORITY_TIMER},
        {FUNCTOR_BIND_MEMBER(&Tests::pi_low_thread, void), "pi_low", Base::PRIORITY_IO},
        {FUNCTOR_BIND_MEMBER(&Tests::pi_bystander_thread, void), "pi_bystander", Base::PRIORITY_IO},
        {FUNCTOR_BIND_MEMBER(&Tests::pi_medium_thread, void), "pi_medium", Base::PRIORITY_I2C},
        {FUNCTOR_BIND_MEMBER(&Tests::pi_high_thread, void), "pi_high", Base::PRIORITY_TIMER},
        // above the timer thread: on a tick that wakes both, that one would run first
        {FUNCTOR_BIND_MEMBER(&Tests::isr_thread, void), "isr", Base::PRIORITY_BOOST},
    };
    const uint32_t memory_before = hal.util->available_memory();
    for (const auto &t : threads) {
        if (!sched.thread_create(t.proc, t.name, 4096, t.base, 0)) {
            AP_HAL::panic("could not create thread %s", t.name);
        }
    }
    sched.register_timer_process(FUNCTOR_BIND_MEMBER(&Tests::timer_probe, void));
    sched.register_io_process(FUNCTOR_BIND_MEMBER(&Tests::io_probe, void));
    printf("HALTEST start tick_hz=%u ticks_per_second=%lu threads_created=%u "
           "heap_free_before=%lu heap_free_after=%lu\n",
           unsigned(PORT_TICK_HZ), (unsigned long)port_ticks_per_second(),
           unsigned(sizeof(threads) / sizeof(threads[0])), (unsigned long)memory_before,
           (unsigned long)hal.util->available_memory());

    report_pre_scheduler();
    priorities();
    preemption();
    port_console_flush();
    timer_process("asleep", false);
    timer_process("computing", true);
    timer_after_starvation();
    io_process();
    port_console_flush();
    delays();
    port_console_flush();
    mutex();
    priority_inheritance();
    interrupt_signal();
    port_console_flush();
    uart();
    port_console_flush();
    bio_uart();
    port_console_flush();
    clock_across_stops();
    pause_holds();
    clock();
    hal.console->printf("HALTEST console via=hal.console\n");
    printf("HALTEST end\n");
    port_exit(0);
}

Tests tests;

class TestCallbacks : public AP_HAL::HAL::Callbacks {
public:
    void setup() override { tests.run(); }
    void loop() override {}
};

TestCallbacks callbacks;

}

extern "C" int main(void)
{
    uint32_t mstatus;
    __asm__ volatile("csrr %0, mstatus" : "=r"(mstatus));
    pre_scheduler.interrupts_on = (mstatus & 8u) != 0;
    const uint32_t start = uint32_t(bench_instret());
    hal.scheduler->delay(PRE_SCHEDULER_DELAY_MS);
    const uint32_t after_ms = uint32_t(bench_instret());
    hal.scheduler->delay_microseconds(PRE_SCHEDULER_DELAY_US);
    pre_scheduler.delay_us_ticks = uint32_t(bench_instret()) - after_ms;
    pre_scheduler.delay_ms_ticks = after_ms - start;
    hal.run(0, nullptr, &callbacks);
    return 0;
}
