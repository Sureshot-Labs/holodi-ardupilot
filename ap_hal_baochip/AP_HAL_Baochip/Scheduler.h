// ArduPilot's scheduler interface on FreeRTOS threads.
#pragma once

#include <AP_HAL/AP_HAL.h>

#include "AP_HAL_Baochip_Namespace.h"

namespace Baochip {

const uint8_t MAX_TIMER_PROCS = 8;
const uint8_t MAX_IO_PROCS = 8;

// FreeRTOS priorities, highest last. The order is that of AP_HAL_ChibiOS
// (Scheduler.h there): drivers that sample sensors run above the main loop,
// and the main loop can be boosted above them for the start of each loop.
enum ThreadPriority : uint8_t {
    PRIORITY_LEVEL_IO = 1,      // ChibiOS 58, and scripting
    PRIORITY_LEVEL_STORAGE = 2, // 59
    PRIORITY_LEVEL_UART = 3,    // 60: UART, LED, network
    PRIORITY_LEVEL_I2C = 5,     // 176
    PRIORITY_LEVEL_RCIN = 6,    // 177
    PRIORITY_LEVEL_CAN = 7,     // 178
    PRIORITY_LEVEL_MAIN = 8,    // 180
    PRIORITY_LEVEL_TIMER = 9,   // 181: timer, RC output, SPI
    PRIORITY_LEVEL_BOOST = 10,  // 182: boosted main loop, Copter's rate thread
    PRIORITY_LEVEL_MAX = 11,    // 183 and above
    // Above every vehicle thread: the watchdog's monitor must not be starved.
    PRIORITY_LEVEL_MONITOR = 14,
};

class Scheduler : public AP_HAL::Scheduler {
public:
    void init() override;
    void delay(uint16_t ms) override;
    void delay_microseconds(uint16_t us) override;
    void delay_microseconds_boost(uint16_t us) override;
    void boost_end() override;
    void expect_delay_ms(uint32_t ms) override;
    bool in_expected_delay() const override;
    void register_timer_process(AP_HAL::MemberProc proc) override;
    void register_io_process(AP_HAL::MemberProc proc) override;
    void register_timer_failsafe(AP_HAL::Proc failsafe, uint32_t period_us) override;
    void set_system_initialized() override;
    bool is_system_initialized() override { return _initialized; }
    void reboot(bool hold_in_bootloader) override;
    bool in_main_thread() const override;
    bool thread_create(AP_HAL::MemberProc proc, const char *name, uint32_t stack_size,
                       priority_base base, int8_t priority) override;

    // Sleeps until the first tick at or after this time of AP_HAL::micros64().
    // For threads that keep a schedule in absolute time (the bus threads): a
    // delay worked out from a second reading of the clock can be a tick off.
    void sleep_until_us(uint64_t wake_us);

    // Called by HAL_Baochip::run() from the main thread.
    void set_main_thread();
    // True when delay_microseconds_boost() was called since the last check.
    bool check_called_boost();
    // Called by the main thread after every loop(): its progress mark for
    // the monitor thread.
    void main_loop_done() { _main_loops = _main_loops + 1; }

    static uint8_t thread_priority(priority_base base, int8_t priority);

private:
    static void timer_thread(void *arg);
    static void io_thread(void *arg);
    static void monitor_thread(void *arg);
    static void thread_trampoline(void *arg);
    void run_timers();
    void run_io();

    void *_main_thread;
    bool _initialized;
    bool _priority_boosted;
    bool _called_boost;
    uint32_t _expect_delay_start_ms;
    uint32_t _expect_delay_length_ms;
    uint32_t _expect_delay_nesting;

    AP_HAL::Proc _failsafe;
    AP_HAL::MemberProc _timer_proc[MAX_TIMER_PROCS];
    uint8_t _num_timer_procs;
    AP_HAL::MemberProc _io_proc[MAX_IO_PROCS];
    uint8_t _num_io_procs;

    // Progress marks that the monitor thread reads.
    volatile uint32_t _main_loops;
    volatile uint32_t _timer_passes;
    volatile uint32_t _io_passes;
};

}
