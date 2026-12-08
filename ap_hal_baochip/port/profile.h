/*
 * Profiler of the AP_HAL_Baochip port, compiled in with PORT_PROFILE (the
 * `-prof` cases of build.sh). Two instruments that share one context:
 *
 *   function timer  Code compiled with -finstrument-functions calls
 *                   __cyg_profile_func_enter/exit. For the main thread the
 *                   profiler keeps, per function: calls, inclusive and self
 *                   time, as time on the clock ("wall") and as time the main
 *                   thread actually ran ("cpu": wall less the time other
 *                   threads ran; interrupt entry and exit stay inside).
 *                   For one root function it also classifies every call by
 *                   which functions did real work in it, and keeps the
 *                   length of every call.
 *   PC sampler      The 10 kHz tick interrupt records where it interrupted
 *                   (mepc) together with the instrumented function the main
 *                   thread was in, or the thread if it was another one.
 *
 * The sampler looks at the processor at tick boundaries, and threads wake
 * at tick boundaries: code that always runs right after a wake-up and takes
 * less than a tick (the timer thread's work) is under-sampled. Inside a long
 * stretch of the main thread the samples are well spread; shares of small
 * routines inside it are good, shares of threads are not. Thread shares come
 * from FreeRTOS's run-time counters.
 */
#ifndef BAOCHIP_PROFILE_H
#define BAOCHIP_PROFILE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Measures what one instrumented call costs. Call once, from a thread, with
 * the clock running, before the first port_profile_begin(). */
void port_profile_calibrate(void);

/* The function whose calls are classified. With a root, only the root and
 * what it calls is timed; without one (NULL), every instrumented function. */
void port_profile_set_root(void *function);

/* Clears all counters and starts measuring. */
void port_profile_begin(void);

/* Stops measuring and prints everything as `PROF` lines; flushes the
 * console as it goes, so call it where a world pause is allowed. */
void port_profile_end(const char *phase);

/* From the tick interrupt: the interrupted program counter. */
void port_profile_sample(uint32_t mepc);

/* In baochip_port.c: the low 32 bits of port_ticks64(), for callers that
 * have interrupts off. */
uint32_t port_profile_ticks(void);

/* From FreeRTOS's context switch (traceTASK_SWITCHED_IN): the run-time
 * counter's value at the switch. */
void port_profile_switched_in(uint64_t now_ticks);

#ifdef __cplusplus
}
#endif

#endif
