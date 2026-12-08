/*
 * Milliseconds from whole tick periods, for port_millis64() (baochip_port.c,
 * PORT_MILLIS_FROM_TICKS).
 *
 * The microsecond clock is whole * PORT_TICK_US + rest, where `rest` is the
 * microseconds into the current tick period, 0 <= rest < PORT_TICK_US. With
 * K = 1000 / PORT_TICK_US a whole number,
 *     (whole * PORT_TICK_US + rest) / 1000 = floor((whole + rest / PORT_TICK_US) / K)
 *                                          = whole / K
 * because the fraction rest / PORT_TICK_US is below 1 and whole is an
 * integer: the rest never decides the millisecond.
 */
#ifndef PORT_MILLIS_H
#define PORT_MILLIS_H

#include <stdint.h>

#include "baochip_port.h"

#define PORT_PERIODS_PER_MS (1000u / PORT_TICK_US)
#if 1000u % PORT_TICK_US != 0
#error "a millisecond must be a whole number of tick periods"
#endif

/* A 32-bit division by a constant is a multiplication; the 64-bit one is a
 * library call, needed from 2^32 periods on (five days at 10 kHz). */
static inline uint64_t port_periods_to_millis(uint64_t whole)
{
    if ((whole >> 32) == 0) {
        return (uint32_t)whole / PORT_PERIODS_PER_MS;
    }
    return whole / PORT_PERIODS_PER_MS;
}

#endif
