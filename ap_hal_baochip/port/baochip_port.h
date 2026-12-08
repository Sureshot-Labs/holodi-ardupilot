/*
 * What AP_HAL_Baochip needs below FreeRTOS: the trap vector, TIMER0 as tick
 * and time base, the interrupt dispatcher, the console and a guard against
 * hangs. Hardware access goes through the host that started the blob
 * (io_host.h), so the same machine code runs on a Dabao and in QEMU.
 */
#ifndef BAOCHIP_PORT_H
#define BAOCHIP_PORT_H

#include <stddef.h>
#include <stdint.h>

#include "io_host.h"

#ifdef __cplusplus
extern "C" {
#endif

/* TIMER0 interrupts per second; one of them is one FreeRTOS tick. */
#define PORT_TICK_HZ 10000u
#define PORT_TICK_US (1000000u / PORT_TICK_HZ)

/* Creates the first thread, hands the trap vector and TIMER0 to FreeRTOS and
 * starts the scheduler. */
__attribute__((noreturn)) void port_start(void (*first_thread)(void *), uint32_t stack_bytes,
                                          uint32_t priority);

/* Time since port_start() in TIMER0 ticks and in microseconds. Monotonic,
 * callable from threads and from the tick handler. Stands still while the
 * console is drained (port_console_flush). */
uint64_t port_ticks64(void);
uint64_t port_micros64(void);
#ifdef PORT_MILLIS_FROM_TICKS
/* port_micros64() / 1000, the same value in every context, for less work:
 * build.sh's `-micro` cases. */
uint64_t port_millis64(void);
#endif
uint32_t port_ticks_per_second(void);

/* How long the tests run: 100,000 on a Dabao, far fewer in the QEMU twin. */
uint32_t port_test_samples(void);

int port_scheduler_running(void);
int port_in_interrupt(void);

/* Whether interrupts were on when the host called the blob; they are in the
 * same state when main() runs. */
int port_interrupts_on_at_entry(void);

/* Waits `us` microseconds (at most 65535) without the clock above: for the
 * time before the scheduler runs, when that clock stands still, and for
 * interrupt handlers. Spins. */
void port_spin_us(uint32_t us);

/* The host's peripheral functions, for the device drivers. */
const struct fc_io_host *port_io(void);

/* Called from the interrupt handler whenever `source` (IO_SOURCE_SPI,
 * IO_SOURCE_UART or IO_SOURCE_BIO_UART) asked for an interrupt. The chip has one interrupt line and
 * no nesting: handlers run one after the other with interrupts off. NULL
 * removes it. */
void port_set_interrupt_handler(uint32_t source, void (*handler)(void));

/* Hang guard. A test calls this wherever it gets somewhere; console flushes
 * count too. After PORT_STALL_SECONDS without it the port stops the test
 * with what it has printed and where it was, and resets the system. When
 * the watched threads stop making progress, the HAL's monitor thread
 * (Scheduler.cpp) resets the system. When the monitor itself does not run,
 * the watchdog's first expiry does (IO_SOURCE_WATCHDOG). Only a hang with
 * interrupts off is left to the watchdog's core reset. */
#define PORT_STALL_SECONDS 30u
void port_progress(void);

/* Time spent in the interrupt dispatcher since the start, from the point
 * where it knows the interrupt's sources to its end: the tick, its hook and
 * the registered handlers. Not in it: the saving and restoring of the
 * registers around the dispatcher, the question for the sources and the
 * thread switch after it. FreeRTOS's per-thread run times include all of
 * this; it is charged to the thread that was interrupted. ticks_in_idle
 * counts from the first call of port_interrupt_times() on. */
struct port_interrupt_times {
    uint64_t count;
    uint64_t ticks;
    /* The part of `ticks` that interrupted the idle thread. */
    uint64_t ticks_in_idle;
};
void port_interrupt_times(struct port_interrupt_times *times);

/* Called from the tick handler, 10,000 times per second. NULL removes it. */
void port_set_tick_hook(void (*hook)(void));
/* From the tick hook: switch to the highest-priority ready thread on return. */
void port_request_switch_from_interrupt(void);

/* Test support: stops time for everything that runs on this port, so a test
 * can compute the next piece of a simulated world without that work counting
 * as processor load. Between the two calls interrupts are off, the clock
 * stands still and no thread switch may happen: the pause is a FreeRTOS
 * critical section, and an interrupt that arrives inside it all the same (a
 * thread switch turns them on) ends the test with
 * "interrupt_in_world_pause". Each pause loses about a microsecond of clock
 * time (the tick timer is re-armed twice). */
void port_world_pause(void);
void port_world_resume(void);

/* Console output is kept in memory while FreeRTOS owns the trap vector: the
 * host's console needs its own interrupts. port_console_flush() hands the
 * traps back, prints what was kept and returns to FreeRTOS; no other thread
 * runs and no time passes meanwhile (it is a world pause). Also allowed
 * inside a world pause. */
void port_console_write(const char *text, size_t length);
void port_console_flush(void);

/* Prints the kept console output and returns to the host with `code`. */
__attribute__((noreturn)) void port_exit(int code);
/* Resets the whole system at once (io_host.h); console output that was not
 * flushed is lost. Callable from threads and interrupt handlers. */
__attribute__((noreturn)) void port_system_reset(void);
/* A fault. Called with interrupts on (a thread outside a critical section)
 * it prints the kept console output and one "PORT error=" line, then resets
 * the system. Called with interrupts off (trap handler, critical section,
 * world pause) it resets the system at once and prints nothing: the console
 * cannot make progress there, and waiting for it would end in the
 * watchdog's core reset. */
__attribute__((noreturn)) void port_fatal(const char *reason, uint32_t a, uint32_t b);
/* AP_HAL::panic's end, after its message was printed: as port_fatal(). */
__attribute__((noreturn)) void port_panic_exit(void);

#ifdef __cplusplus
}
#endif

#endif
