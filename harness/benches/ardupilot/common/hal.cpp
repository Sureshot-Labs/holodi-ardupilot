// The parts of ArduPilot's hardware layer that the benchmarks reach: memory
// allocation, a clock, motor outputs and the error hooks.

#include <AP_HAL/AP_HAL.h>
#include <AP_InternalError/AP_InternalError.h>

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

#include "bench_hal.h"
#include "scenario.h"

uint16_t bench_pwm_us[BENCH_PWM_CHANNELS];

namespace {

class BenchUtil : public AP_HAL::Util {
public:
    void set_hw_rtc(uint64_t) override {}
    uint64_t get_hw_rtc() const override { return 0; }
    uint32_t available_memory() override { return 1024 * 1024; }
};

BenchUtil bench_util;

// Motor outputs end here; a real port would program its PWM or DShot timers.
class BenchRCOutput : public AP_HAL::RCOutput {
public:
    void init() override {}
    void set_freq(uint32_t, uint16_t) override {}
    uint16_t get_freq(uint8_t) override { return 490; }
    void enable_ch(uint8_t) override {}
    void disable_ch(uint8_t) override {}
    void write(uint8_t chan, uint16_t period_us) override
    {
        if (chan < BENCH_PWM_CHANNELS) {
            bench_pwm_us[chan] = period_us;
        }
    }
    void cork() override {}
    void push() override {}
    uint16_t read(uint8_t chan) override
    {
        return chan < BENCH_PWM_CHANNELS ? bench_pwm_us[chan] : 0;
    }
    void read(uint16_t *period_us, uint8_t len) override
    {
        for (uint8_t i = 0; i < len; i++) {
            period_us[i] = read(i);
        }
    }
};

BenchRCOutput bench_rcout;

// One thread, no timers: the benchmark calls every function itself.
class BenchScheduler : public AP_HAL::Scheduler {
public:
    void init() override {}
    void delay(uint16_t) override {}
    void delay_microseconds(uint16_t) override {}
    void register_timer_process(AP_HAL::MemberProc) override {}
    void register_io_process(AP_HAL::MemberProc) override {}
    void register_timer_failsafe(AP_HAL::Proc, uint32_t) override {}
    void set_system_initialized() override {}
    bool is_system_initialized() override { return true; }
    void reboot(bool) override {}
    bool in_main_thread() const override { return true; }
};

BenchScheduler bench_scheduler;

class BenchHAL : public AP_HAL::HAL {
public:
    BenchHAL()
        : AP_HAL::HAL(nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                      nullptr, nullptr, // serial0..9
                      nullptr,          // i2c
                      nullptr,          // spi
                      nullptr,          // wspi
                      nullptr,          // analogin
                      nullptr,          // storage
                      nullptr,          // console
                      nullptr,          // gpio
                      nullptr,          // rcin
                      &bench_rcout,
                      &bench_scheduler,
                      &bench_util,
                      nullptr, // opticalflow
                      nullptr, // flash
#if HAL_WITH_DSP
                      nullptr,
#endif
                      nullptr) // can
    {
    }
    void run(int, char *const[], Callbacks *) const override {}
};

BenchHAL bench_hal;

}

const AP_HAL::HAL &hal = bench_hal;

namespace AP_HAL {

void init() {}

uint64_t micros64() { return scenario_time_us(); }
uint64_t millis64() { return scenario_time_us() / 1000u; }
uint32_t micros() { return uint32_t(scenario_time_us()); }
uint32_t millis() { return uint32_t(scenario_time_us() / 1000u); }
uint16_t micros16() { return uint16_t(scenario_time_us()); }
uint16_t millis16() { return uint16_t(scenario_time_us() / 1000u); }

void panic(const char *errormsg, ...)
{
    va_list ap;
    va_start(ap, errormsg);
    printf("ERROR panic: ");
    vprintf(errormsg, ap);
    printf("\n");
    va_end(ap);
    exit(2);
}

}
