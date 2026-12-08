// Benchmark side of the hardware layer in hal.cpp.
#pragma once

#include <stdint.h>

#define BENCH_PWM_CHANNELS 8

// Last pulse width written to each motor output, in microseconds.
extern uint16_t bench_pwm_us[BENCH_PWM_CHANNELS];
