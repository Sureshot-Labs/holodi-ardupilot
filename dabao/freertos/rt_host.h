#ifndef RT_HOST_H
#define RT_HOST_H

#include <stdint.h>

#include "fc_host.h"

/*
 * What the FreeRTOS test blob gets from whatever runs it, on top of fc_host:
 * one hardware timer that either runs free (so base.ticks() works) or makes
 * a periodic interrupt. The blob installs its own trap vector, so while it
 * owns the traps every other interrupt source has to stay masked; the two
 * timer_start() modes do that and timer_stop() undoes it.
 *
 * Dabao: TIMER0 and the core's interrupt mask register (xous/fcbench.rs).
 * QEMU twin: the CLINT machine timer (twin_rt_host.c).
 */
struct fc_rt_host {
    struct fc_host base;
    /* period_ticks > 0: periodic interrupt with that period, base.ticks() is
     * not usable. period_ticks == 0: no interrupt, base.ticks() runs free.
     * Either way all other interrupt sources are masked. */
    void (*timer_start)(uint32_t period_ticks);
    /* Free-running timer, the other interrupt sources unmasked again. */
    void (*timer_stop)(void);
    /* In the interrupt handler: acknowledges the interrupt and returns the
     * ticks since the timer expired. */
    uint32_t (*timer_take)(void);
    /* Ticks since the timer last expired (periodic mode). */
    uint32_t (*timer_since_expiry)(void);
    /* Nominal tick rate; periods are derived from it. */
    uint32_t ticks_per_second;
    /* Timer interrupts to record in every run. */
    uint32_t samples_per_run;
    /* Complete EKF3 flights that the first run with the EKF3 workload waits for. */
    uint32_t ekf_passes;
};

#endif
