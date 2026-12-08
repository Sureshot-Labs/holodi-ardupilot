#include "Scheduler.h"

#include <stdio.h>
#include <stdlib.h>

#include "FreeRTOS.h"
#include "task.h"

#include "baochip_port.h"

using namespace Baochip;

extern const AP_HAL::HAL &hal;

namespace {

const uint32_t TIMER_THREAD_STACK_BYTES = 8192;
const uint32_t IO_THREAD_STACK_BYTES = 4096;
// ArduPilot sizes thread stacks for ARM with a hardware FPU; soft-float call
// chains and the 31-register interrupt frame need more.
const uint32_t MIN_THREAD_STACK_BYTES = 4096;
const TickType_t TICKS_PER_MS = PORT_TICK_HZ / 1000u;

// The monitor thread is the only feeder of the chip's watchdog. It feeds it
// every MONITOR_PERIOD_MS as long as each watched thread has made progress
// within its limit. When one has not, it sends the console, with one line
// that names the thread, and resets the system. It does not leave that to
// the watchdog, whose own reset is a core reset that the chip does not
// always come back from. The watchdog is
// what is left when the monitor itself does not run.
const uint32_t MONITOR_THREAD_STACK_BYTES = 4096;
const uint32_t MONITOR_PERIOD_MS = 100;
// As ArduPilot's 2 s watchdog on ChibiOS, which the main loop pats.
const uint32_t MAIN_STALL_MS = 2000;
// The timer thread runs once per millisecond above the main loop.
const uint32_t TIMER_STALL_MS = 1000;
// The IO thread has the lowest priority and may be kept waiting.
const uint32_t IO_STALL_MS = 10000;

// One watched thread, as the monitor sees it.
class Watch {
public:
    Watch(const char *name, uint32_t limit_ms) : _name(name), _limit_ms(limit_ms) {}

    // `marks` is the thread's progress count. False when the thread had to
    // make progress and made none for its limit.
    bool alive(uint32_t marks, bool required)
    {
        if (!required || marks != _seen) {
            _seen = marks;
            _stalled_ms = 0;
            return true;
        }
        if (_stalled_ms < _limit_ms) {
            _stalled_ms += MONITOR_PERIOD_MS;
        }
        return _stalled_ms < _limit_ms;
    }

    const char *name() const { return _name; }

private:
    const char *_name;
    uint32_t _limit_ms;
    uint32_t _seen = 0;
    uint32_t _stalled_ms = 0;
};

// ChibiOS priority numbers (AP_HAL_ChibiOS/Scheduler.h), so that an offset
// added to a base lands where it lands there.
const struct {
    AP_HAL::Scheduler::priority_base base;
    uint8_t chibios;
} PRIORITY_BASES[] = {
    {AP_HAL::Scheduler::PRIORITY_BOOST, 182},    {AP_HAL::Scheduler::PRIORITY_MAIN, 180},
    {AP_HAL::Scheduler::PRIORITY_SPI, 181},      {AP_HAL::Scheduler::PRIORITY_I2C, 176},
    {AP_HAL::Scheduler::PRIORITY_CAN, 178},      {AP_HAL::Scheduler::PRIORITY_TIMER, 181},
    {AP_HAL::Scheduler::PRIORITY_RCOUT, 181},    {AP_HAL::Scheduler::PRIORITY_LED, 60},
    {AP_HAL::Scheduler::PRIORITY_RCIN, 177},     {AP_HAL::Scheduler::PRIORITY_IO, 58},
    {AP_HAL::Scheduler::PRIORITY_UART, 60},      {AP_HAL::Scheduler::PRIORITY_STORAGE, 59},
    {AP_HAL::Scheduler::PRIORITY_SCRIPTING, 2},  {AP_HAL::Scheduler::PRIORITY_NET, 60},
};

// Highest ChibiOS priority that maps to each FreeRTOS level.
const struct {
    int16_t up_to;
    ThreadPriority level;
} PRIORITY_BANDS[] = {
    {58, PRIORITY_LEVEL_IO},     {59, PRIORITY_LEVEL_STORAGE}, {175, PRIORITY_LEVEL_UART},
    {176, PRIORITY_LEVEL_I2C},   {177, PRIORITY_LEVEL_RCIN},   {179, PRIORITY_LEVEL_CAN},
    {180, PRIORITY_LEVEL_MAIN},  {181, PRIORITY_LEVEL_TIMER},  {182, PRIORITY_LEVEL_BOOST},
};

bool create_thread(TaskFunction_t fn, const char *name, uint32_t stack_bytes, void *arg,
                   uint8_t priority)
{
    return xTaskCreate(fn, name, stack_bytes / sizeof(StackType_t), arg, priority, nullptr) == pdPASS;
}

}

uint8_t Scheduler::thread_priority(priority_base base, int8_t priority)
{
    int16_t chibios = 58;
    for (const auto &entry : PRIORITY_BASES) {
        if (entry.base == base) {
            chibios = int16_t(entry.chibios) + priority;
            break;
        }
    }
    for (const auto &band : PRIORITY_BANDS) {
        if (chibios <= band.up_to) {
            return band.level;
        }
    }
    return PRIORITY_LEVEL_MAX;
}

void Scheduler::init()
{
    if (!create_thread(timer_thread, "timer", TIMER_THREAD_STACK_BYTES, this, PRIORITY_LEVEL_TIMER) ||
        !create_thread(io_thread, "io", IO_THREAD_STACK_BYTES, this, PRIORITY_LEVEL_IO) ||
        !create_thread(monitor_thread, "monitor", MONITOR_THREAD_STACK_BYTES, this,
                       PRIORITY_LEVEL_MONITOR)) {
        AP_HAL::panic("no memory for the scheduler threads");
    }
}

void Scheduler::set_main_thread()
{
    _main_thread = xTaskGetCurrentTaskHandle();
}

bool Scheduler::in_main_thread() const
{
    return xTaskGetCurrentTaskHandle() == _main_thread;
}

// Sleeps until the first tick at or after the wanted time: never shorter than
// asked for (drivers use it as a minimum), up to one tick (100 us) longer. A
// thread never spins, so lower-priority threads run meanwhile. Before the
// scheduler runs and in an interrupt handler there is nothing to sleep on:
// the wait spins on the timer.
void Scheduler::delay_microseconds(uint16_t us)
{
    if (us == 0) {
        return;
    }
    if (!port_scheduler_running() || port_in_interrupt()) {
        port_spin_us(us);
        return;
    }
    sleep_until_us(port_micros64() + us);
}

// Sleeps until the first tick at or after `wake_us` on AP_HAL::micros64();
// returns at once when that time has come. The kernel's tick count is the
// clock's count of whole tick periods.
void Scheduler::sleep_until_us(uint64_t wake_us)
{
    const TickType_t wake_tick = TickType_t((wake_us + PORT_TICK_US - 1u) / PORT_TICK_US);
    TickType_t now_tick = xTaskGetTickCount();
    const int32_t ticks = int32_t(wake_tick - now_tick);
    if (ticks > 0) {
        xTaskDelayUntil(&now_tick, TickType_t(ticks));
    }
}

// As on ChibiOS: the main thread stays above the driver threads from the end
// of this delay until boost_end(), which AP_InertialSensor calls once it has
// its sample.
void Scheduler::delay_microseconds_boost(uint16_t us)
{
    if (!_priority_boosted && in_main_thread()) {
        vTaskPrioritySet(nullptr, PRIORITY_LEVEL_BOOST);
        _priority_boosted = true;
        _called_boost = true;
    }
    delay_microseconds(us);
}

void Scheduler::boost_end()
{
    if (_priority_boosted && in_main_thread()) {
        _priority_boosted = false;
        vTaskPrioritySet(nullptr, PRIORITY_LEVEL_MAIN);
    }
}

bool Scheduler::check_called_boost()
{
    const bool called = _called_boost;
    _called_boost = false;
    return called;
}

void Scheduler::delay(uint16_t ms)
{
    if (!port_scheduler_running()) {
        // The clock stands still until the scheduler runs.
        for (uint16_t i = 0; i < ms; i++) {
            port_spin_us(1000);
        }
        return;
    }
    const uint64_t end = port_micros64() + ms * 1000ull;
    for (uint64_t now = port_micros64(); now < end; now = port_micros64()) {
        const uint64_t left = end - now;
        delay_microseconds(left < 1000 ? uint16_t(left) : 1000);
        if (_min_delay_cb_ms <= ms && in_main_thread()) {
            call_delay_cb();
        }
    }
}

void Scheduler::expect_delay_ms(uint32_t ms)
{
    if (!in_main_thread()) {
        return;
    }
    if (ms == 0) {
        if (_expect_delay_nesting > 0) {
            _expect_delay_nesting--;
        }
        if (_expect_delay_nesting == 0) {
            _expect_delay_start_ms = 0;
        }
        return;
    }
    const uint32_t now = AP_HAL::millis();
    if (_expect_delay_start_ms != 0) {
        const uint32_t done = now - _expect_delay_start_ms;
        if (_expect_delay_length_ms > done && _expect_delay_length_ms - done > ms) {
            ms = _expect_delay_length_ms - done;
        }
    }
    _expect_delay_start_ms = now;
    _expect_delay_length_ms = ms;
    _expect_delay_nesting++;
    // A long operation must not keep the main thread above the drivers.
    boost_end();
}

bool Scheduler::in_expected_delay() const
{
    if (!_initialized) {
        return true;
    }
    return _expect_delay_start_ms != 0 &&
           AP_HAL::millis() - _expect_delay_start_ms < _expect_delay_length_ms;
}

void Scheduler::register_timer_process(AP_HAL::MemberProc proc)
{
    vTaskSuspendAll();
    bool known = false;
    for (uint8_t i = 0; i < _num_timer_procs; i++) {
        known = known || _timer_proc[i] == proc;
    }
    const bool full = !known && _num_timer_procs >= MAX_TIMER_PROCS;
    if (!known && !full) {
        _timer_proc[_num_timer_procs++] = proc;
    }
    (void)xTaskResumeAll();
    if (full) {
        AP_HAL::panic("out of timer processes");
    }
}

void Scheduler::register_io_process(AP_HAL::MemberProc proc)
{
    vTaskSuspendAll();
    bool known = false;
    for (uint8_t i = 0; i < _num_io_procs; i++) {
        known = known || _io_proc[i] == proc;
    }
    const bool full = !known && _num_io_procs >= MAX_IO_PROCS;
    if (!known && !full) {
        _io_proc[_num_io_procs++] = proc;
    }
    (void)xTaskResumeAll();
    if (full) {
        AP_HAL::panic("out of IO processes");
    }
}

void Scheduler::register_timer_failsafe(AP_HAL::Proc failsafe, uint32_t)
{
    _failsafe = failsafe;
}

void Scheduler::set_system_initialized()
{
    if (_initialized) {
        AP_HAL::panic("set_system_initialized() called more than once");
    }
    _initialized = true;
}

void Scheduler::reboot(bool)
{
    AP_HAL::panic("reboot requested");
}

void Scheduler::run_timers()
{
    const uint8_t count = _num_timer_procs;
    for (uint8_t i = 0; i < count; i++) {
        if (_timer_proc[i]) {
            _timer_proc[i]();
        }
    }
    if (_failsafe != nullptr) {
        _failsafe();
    }
}

void Scheduler::run_io()
{
    const uint8_t count = _num_io_procs;
    for (uint8_t i = 0; i < count; i++) {
        if (_io_proc[i]) {
            _io_proc[i]();
        }
    }
}

// 1 kHz without drift: every wake-up is 10 ticks after the previous one. A
// thread that was kept from running for more than a period starts again from
// now, as on ChibiOS: it does not make up for the calls it missed.
void Scheduler::timer_thread(void *arg)
{
    Scheduler *scheduler = static_cast<Scheduler *>(arg);
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&last, TICKS_PER_MS);
        const TickType_t now = xTaskGetTickCount();
        if (now - last >= TICKS_PER_MS) {
            last = now;
        }
        scheduler->run_timers();
        scheduler->_timer_passes = scheduler->_timer_passes + 1;
    }
}

void Scheduler::io_thread(void *arg)
{
    Scheduler *scheduler = static_cast<Scheduler *>(arg);
    for (;;) {
        vTaskDelay(TICKS_PER_MS);
        scheduler->run_io();
        scheduler->_io_passes = scheduler->_io_passes + 1;
    }
}

// Which threads must make progress, and when:
//   timer  always
//   main   once setup() is over and outside expect_delay_ms(): the rule of
//          in_expected_delay(), as on ChibiOS
//   io     once setup() is over; during setup() the main thread may keep it
//          from running for as long as it likes
// Threads made with thread_create() are not watched: they block for as long
// as their work says.
void Scheduler::monitor_thread(void *arg)
{
    Scheduler *scheduler = static_cast<Scheduler *>(arg);
    Watch main_loop("main", MAIN_STALL_MS);
    Watch timer("timer", TIMER_STALL_MS);
    Watch io("io", IO_STALL_MS);
    for (;;) {
        vTaskDelay(MONITOR_PERIOD_MS * TICKS_PER_MS);
        const bool flying = scheduler->_initialized;
        const Watch *stuck = nullptr;
        if (!io.alive(scheduler->_io_passes, flying)) {
            stuck = &io;
        }
        if (!main_loop.alive(scheduler->_main_loops, flying && !scheduler->in_expected_delay())) {
            stuck = &main_loop;
        }
        if (!timer.alive(scheduler->_timer_passes, true)) {
            stuck = &timer;
        }
        if (stuck == nullptr) {
            port_io()->watchdog_feed();
            continue;
        }
        char line[80];
        const int length = snprintf(line, sizeof(line), "MONITOR stuck=%s ms=%lu system_reset\n",
                                    stuck->name(), (unsigned long)AP_HAL::millis());
        if (length > 0) {
            port_console_write(line, size_t(length));
        }
        // With interrupts on and the watchdog unfed: a console that never
        // finishes ends in the watchdog's interrupt, a system reset as well.
        port_console_flush();
        port_system_reset();
    }
}

void Scheduler::thread_trampoline(void *arg)
{
    AP_HAL::MemberProc *proc = static_cast<AP_HAL::MemberProc *>(arg);
    (*proc)();
    free(proc);
    vTaskDelete(nullptr);
}

bool Scheduler::thread_create(AP_HAL::MemberProc proc, const char *name, uint32_t stack_size,
                              priority_base base, int8_t priority)
{
    AP_HAL::MemberProc *copy = static_cast<AP_HAL::MemberProc *>(malloc(sizeof(proc)));
    if (copy == nullptr) {
        return false;
    }
    *copy = proc;
    const uint32_t stack_bytes = stack_size < MIN_THREAD_STACK_BYTES ? MIN_THREAD_STACK_BYTES : stack_size;
    if (!create_thread(thread_trampoline, name, stack_bytes, copy, thread_priority(base, priority))) {
        free(copy);
        return false;
    }
    return true;
}
