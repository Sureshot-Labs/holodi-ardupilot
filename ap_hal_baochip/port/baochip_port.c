/*
 * FreeRTOS on a Baochip-1x for AP_HAL_Baochip: trap vector, tick, time base,
 * console, heap lock. See baochip_port.h.
 *
 * TIMER0 is the chip's only general timer with an interrupt. It runs as a
 * periodic 10 kHz interrupt; the same counter gives the time inside a period,
 * so tick, sleeping and the microsecond clock share it.
 */

#include <stdio.h>
#include <stdlib.h>

#include "FreeRTOS.h"
#include "task.h"

#include "baochip_port.h"
#ifdef PORT_MILLIS_FROM_TICKS
#include "port_millis.h"
#endif
#ifdef PORT_PROFILE
#include "profile.h"
#endif

#define CONSOLE_BYTES 32768u
#define MSTATUS_MIE 8u

typedef void (*init_fn)(void);
extern init_fn __init_array_start[];
extern init_fn __init_array_end[];
extern void freertos_risc_v_trap_handler(void);
__attribute__((noreturn)) void blob_exit(int code);
int platform_blob_main(const struct fc_host *host);
struct _reent;

static const struct fc_io_host *io;
static const struct fc_rt_host *rt;
static struct fc_host shim;
static uint32_t host_mtvec;
static uint32_t entry_mie;
static uint32_t period_ticks;
/* The period the timer runs with now: period_ticks, or what was left of a
 * tick period when a world pause ended. */
static uint32_t timer_period;
static uint32_t ticks_per_us;
#ifdef PORT_MILLIS_FROM_TICKS
/* The microseconds inside a tick period never reach PORT_TICK_US, which is
 * what port_millis64() needs (port_millis.h); it is so whenever the timer's
 * rate is a whole number of MHz. */
static int millis_from_periods;
#endif
static volatile int rtos_owns_traps;
static volatile int in_interrupt;
static volatile int switch_requested;
static volatile uint64_t periods;
static void (*volatile tick_hook)(void);
static void (*volatile spi_handler)(void);
static void (*volatile uart_handler)(void);
static void (*volatile bio_uart_handler)(void);
/* Hang guard: ticks into the current second, progress marks, seconds without one. */
static uint32_t guard_ticks;
static volatile uint32_t progress_marks;
static uint32_t progress_seen;
static uint32_t stalled_seconds;
/* After a world pause the current tick period is cut short: these many timer
 * ticks of it had passed before the pause. */
static uint32_t ticks_before_pause;
static int restore_full_period;
static int world_paused;
/* Time spent in the interrupt dispatcher, in timer ticks. */
static struct port_interrupt_times interrupt_times;
static TaskHandle_t idle_thread;

static char console[CONSOLE_BYTES];
static uint32_t console_length;
static uint32_t console_dropped;

static inline uint32_t interrupts_save_off(void)
{
    uint32_t previous;
    __asm__ volatile("csrrci %0, mstatus, 8" : "=r"(previous));
    return previous & MSTATUS_MIE;
}

static inline void interrupts_restore(uint32_t saved)
{
    __asm__ volatile("csrs mstatus, %0" : : "r"(saved));
}

static inline uint32_t interrupts_state(void)
{
    uint32_t mstatus;
    __asm__ volatile("csrr %0, mstatus" : "=r"(mstatus));
    return mstatus & MSTATUS_MIE;
}

static void timer_start(uint32_t ticks)
{
    timer_period = ticks;
    rt->timer_start(ticks);
}

/* Between two readings of rt->timer_since_expiry(), which starts again at
 * every expiry of the timer (or, on a host that counts on until the expiry
 * is acknowledged, at the acknowledgement). */
static uint32_t timer_elapsed(uint32_t from, uint32_t to)
{
    return to >= from ? to - from : to + timer_period - from;
}

/* ---- traps: FreeRTOS or the host ---------------------------------------- */

/* Leaves interrupts off. */
static void traps_to_rtos(void)
{
    __asm__ volatile("csrci mstatus, 8");
    __asm__ volatile("csrr %0, mtvec" : "=r"(host_mtvec));
    __asm__ volatile("csrw mtvec, %0" : : "r"(freertos_risc_v_trap_handler));
    rtos_owns_traps = 1;
    timer_start(period_ticks);
}

/* The host handles interrupts again, so its console works. */
static void traps_to_host(void)
{
    __asm__ volatile("csrci mstatus, 8");
    if (rtos_owns_traps) {
        rt->timer_stop();
        __asm__ volatile("csrw mtvec, %0" : : "r"(host_mtvec));
        rtos_owns_traps = 0;
    }
    __asm__ volatile("csrsi mstatus, 8");
}

/* ---- time ---------------------------------------------------------------- */

/* The tick timer has expired and its handler has not run yet. Other
 * interrupt sources share the processor's one interrupt line, so this has to
 * come from the timer itself. */
static int tick_interrupt_pending(void)
{
    return io->timer_expired() != 0;
}

/* Whole tick periods since the start and timer ticks into the current one. */
static uint64_t read_clock(uint32_t *since_tick)
{
    uint32_t saved = interrupts_save_off();
    uint64_t whole = periods;
    uint32_t since = ticks_before_pause;
    if (rtos_owns_traps && !world_paused) {
        since += rt->timer_since_expiry();
        if (tick_interrupt_pending()) {
            /* The timer expired with interrupts off: its handler has not
             * counted the period yet. Read again, the first read may predate
             * the expiry. */
            since = rt->timer_since_expiry() % timer_period;
            whole++;
        }
    }
    interrupts_restore(saved);
    /* A period that a world pause cut to less than the timer's shortest
     * runs a little over its end: the clock waits there. */
    if (since >= period_ticks) {
        since = period_ticks - 1u;
    }
    *since_tick = since;
    return whole;
}

uint64_t port_ticks64(void)
{
    uint32_t since;
    uint64_t whole = read_clock(&since);
    return whole * period_ticks + since;
}

uint64_t port_micros64(void)
{
    uint32_t since;
    uint64_t whole = read_clock(&since);
    return whole * PORT_TICK_US + since / ticks_per_us;
}

#ifdef PORT_MILLIS_FROM_TICKS
/* What port_micros64() / 1000 is at the moment of the pending-tick check
 * below, without the timer's count and without a 64-bit division: whole
 * tick periods are counted exactly as read_clock() counts them, and the
 * rest of the microsecond clock cannot change the millisecond
 * (port_millis.h has the arithmetic). */
uint64_t port_millis64(void)
{
    if (!millis_from_periods) {
        return port_micros64() / 1000u;
    }
    uint32_t saved = interrupts_save_off();
    uint64_t whole = periods;
    if (rtos_owns_traps && !world_paused && tick_interrupt_pending()) {
        whole++;
    }
    interrupts_restore(saved);
    return port_periods_to_millis(whole);
}
#endif

#ifdef PORT_PROFILE
uint32_t port_profile_ticks(void)
{
    uint32_t whole = (uint32_t)periods;
    uint32_t since = ticks_before_pause;
    if (rtos_owns_traps && !world_paused) {
        since += rt->timer_since_expiry();
        if (tick_interrupt_pending()) {
            since = rt->timer_since_expiry() % timer_period;
            whole++;
        }
    }
    if (since >= period_ticks) {
        since = period_ticks - 1u;
    }
    return whole * period_ticks + since;
}
#endif

uint32_t port_ticks_per_second(void)
{
    return rt->ticks_per_second;
}

uint32_t port_test_samples(void)
{
    return rt->samples_per_run;
}

int port_scheduler_running(void)
{
    return rtos_owns_traps && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
}

int port_in_interrupt(void)
{
    return in_interrupt;
}

void port_set_tick_hook(void (*hook)(void))
{
    tick_hook = hook;
}

const struct fc_io_host *port_io(void)
{
    return io;
}

void port_set_interrupt_handler(uint32_t source, void (*handler)(void))
{
    if (source == IO_SOURCE_SPI) {
        spi_handler = handler;
    } else if (source == IO_SOURCE_UART) {
        uart_handler = handler;
    } else if (source == IO_SOURCE_BIO_UART) {
        bio_uart_handler = handler;
    }
}

void port_progress(void)
{
    progress_marks++;
}

void port_request_switch_from_interrupt(void)
{
    switch_requested = 1;
}

void port_spin_us(uint32_t us)
{
    const uint32_t wanted = us * ticks_per_us;
    if (!rtos_owns_traps) {
        const uint32_t start = rt->base.ticks();
        while (rt->base.ticks() - start < wanted) {
        }
        return;
    }
    /* The timer reloads every tick period: add up its steps. */
    uint32_t done = 0;
    uint32_t last = rt->timer_since_expiry();
    while (done < wanted) {
        const uint32_t now = rt->timer_since_expiry();
        done += timer_elapsed(last, now);
        last = now;
    }
}

int port_interrupts_on_at_entry(void)
{
    return entry_mie != 0;
}

/* The pause is a FreeRTOS critical section, so that critical sections inside
 * it (malloc, semaphores, printf) do not turn interrupts back on when they
 * end. */
void port_world_pause(void)
{
    for (;;) {
        __asm__ volatile("csrci mstatus, 8");
        if (!tick_interrupt_pending()) {
            break;
        }
        /* Let the handler count that tick first. The core needs a few
         * instructions with interrupts on before it takes one. */
        __asm__ volatile("csrsi mstatus, 8\n nop\n nop\n nop\n nop\n nop\n nop\n nop\n nop");
    }
    taskENTER_CRITICAL();
    ticks_before_pause += rt->timer_since_expiry();
    world_paused = 1;
}

void port_world_resume(void)
{
    /* The tick period that was running goes on where it stopped; the handler
     * returns the timer to full periods at its end. The timer cannot run a
     * period of nearly nothing: read_clock() holds the clock at the end of
     * the tick period for the difference. */
    uint32_t left = period_ticks > ticks_before_pause ? period_ticks - ticks_before_pause : 0;
    if (left < 4u * ticks_per_us) {
        left = 4u * ticks_per_us;
    }
    restore_full_period = 1;
    world_paused = 0;
    timer_start(left);
    taskEXIT_CRITICAL();
}

__attribute__((noreturn)) static void report_and_reset(const char *reason, uint32_t a, uint32_t b);

/* Once a second: ends a test that has not marked progress for
 * PORT_STALL_SECONDS. The tick does not feed the host's watchdog: a tick
 * goes on while threads are deadlocked. The HAL's monitor thread feeds it
 * (AP_HAL_Baochip/Scheduler.cpp), and only while the threads it watches make
 * progress. */
static void guard_tick(void)
{
    if (++guard_ticks < PORT_TICK_HZ) {
        return;
    }
    guard_ticks = 0;
    if (progress_marks != progress_seen) {
        progress_seen = progress_marks;
        stalled_seconds = 0;
    } else if (++stalled_seconds >= PORT_STALL_SECONDS) {
        uint32_t mepc;
        __asm__ volatile("csrr %0, mepc" : "=r"(mepc));
        /* A time-out seen by a tick handler that works, not a fault: the
         * report is worth the wait for the console, which runs with the
         * host's interrupts on and the watchdog unfed. */
        report_and_reset("no_progress", mepc, stalled_seconds);
    }
}

/* *stopwatch is the timer's count since its expiry from which the dispatcher
 * times itself; a restart of the timer starts that count again. */
static BaseType_t tick_interrupt(uint32_t *stopwatch, uint32_t *before_restart)
{
    *stopwatch = rt->timer_take();
    if (restore_full_period) {
        restore_full_period = 0;
        ticks_before_pause = 0;
        *before_restart = timer_elapsed(*stopwatch, rt->timer_since_expiry());
        *stopwatch = 0;
        timer_start(period_ticks);
    }
    periods++;
    guard_tick();
    BaseType_t woken = xTaskIncrementTick();
    void (*hook)(void) = tick_hook;
    if (hook != NULL) {
        hook();
    }
    return woken;
}

/* The chip's interrupt dispatcher: one line, no priorities, no nesting. */
void freertos_risc_v_application_interrupt_handler(uint32_t mcause)
{
    (void)mcause;
    const uint32_t sources = io->irq_sources();
    if (sources & IO_SOURCE_WATCHDOG) {
        /* Nobody fed the watchdog for half its time: the monitor thread does
         * not run. Its next expiry would reset the core alone. */
        port_system_reset();
    }
    if (world_paused) {
        uint32_t mepc;
        __asm__ volatile("csrr %0, mepc" : "=r"(mepc));
        port_fatal("interrupt_in_world_pause", mepc, sources);
    }
    /* The dispatcher times itself with the timer's count since its last
     * expiry, from here to its end. For a tick the first reading is the one
     * that acknowledging the timer returns anyway; one more reading at the
     * end is what the measurement costs. */
    uint32_t stopwatch;
    uint32_t before_restart = 0;
    BaseType_t woken = pdFALSE;
    in_interrupt = 1;
    if (sources & IO_SOURCE_TIMER) {
        woken = tick_interrupt(&stopwatch, &before_restart);
#ifdef PORT_PROFILE
        uint32_t mepc;
        __asm__ volatile("csrr %0, mepc" : "=r"(mepc));
        port_profile_sample(mepc);
#endif
    } else {
        stopwatch = rt->timer_since_expiry();
    }
    if (sources & IO_SOURCE_SPI) {
        void (*handler)(void) = spi_handler;
        if (handler != NULL) {
            handler();
        }
    }
    if (sources & IO_SOURCE_UART) {
        void (*handler)(void) = uart_handler;
        if (handler != NULL) {
            handler();
        }
    }
    if (sources & IO_SOURCE_BIO_UART) {
        void (*handler)(void) = bio_uart_handler;
        if (handler != NULL) {
            handler();
        }
    }
    in_interrupt = 0;
    if (switch_requested) {
        switch_requested = 0;
        woken = pdTRUE;
    }
    const uint32_t spent = before_restart + timer_elapsed(stopwatch, rt->timer_since_expiry());
    interrupt_times.count++;
    interrupt_times.ticks += spent;
    if (xTaskGetCurrentTaskHandle() == idle_thread) {
        interrupt_times.ticks_in_idle += spent;
    }
    portYIELD_FROM_ISR(woken);
}

void port_interrupt_times(struct port_interrupt_times *times)
{
    /* The first call makes the handler tell the idle thread from the others. */
    idle_thread = xTaskGetIdleTaskHandle();
    uint32_t saved = interrupts_save_off();
    *times = interrupt_times;
    interrupts_restore(saved);
}

void vPortSetupTimerInterrupt(void)
{
    /* TIMER0 is started by traps_to_rtos(). */
}

/* ---- console ------------------------------------------------------------- */

static void port_putc(uint32_t c)
{
    if (!rtos_owns_traps) {
        rt->base.putc(c);
        return;
    }
    uint32_t saved = interrupts_save_off();
    if (console_length < CONSOLE_BYTES) {
        console[console_length++] = (char)c;
    } else {
        console_dropped++;
    }
    interrupts_restore(saved);
}

void port_console_write(const char *text, size_t length)
{
    for (size_t i = 0; i < length; i++) {
        port_putc((uint8_t)text[i]);
    }
}

/* Waits until the interrupts that printing causes on the host are over. */
static void settle(void)
{
    uint32_t start = rt->base.ticks();
    while (rt->base.ticks() - start < rt->ticks_per_second / 100u) {
    }
}

static void console_drain(void)
{
    for (uint32_t i = 0; i < console_length; i++) {
        rt->base.putc((uint8_t)console[i]);
    }
    console_length = 0;
    if (console_dropped != 0) {
        printf("PORT error=console_overflow dropped_bytes=%lu\n", (unsigned long)console_dropped);
        console_dropped = 0;
    }
}

/* Outside a world pause this is one of its own, so that the tick period
 * that was running goes on where it stopped. */
void port_console_flush(void)
{
    port_progress();
    if (!rtos_owns_traps) {
        return;
    }
    const int pause_here = !world_paused;
    if (pause_here) {
        port_world_pause();
    }
    traps_to_host();
    console_drain();
    settle();
    /* port_world_resume() starts the timer and turns interrupts on. */
    __asm__ volatile("csrci mstatus, 8");
    __asm__ volatile("csrw mtvec, %0" : : "r"(freertos_risc_v_trap_handler));
    rtos_owns_traps = 1;
    if (pause_here) {
        port_world_resume();
    }
}

/* ---- start and stop ------------------------------------------------------ */

void port_exit(int code)
{
    traps_to_host();
    console_drain();
    blob_exit(code);
}

void port_system_reset(void)
{
    __asm__ volatile("csrci mstatus, 8");
    io->system_reset();
    for (;;) {
    }
}

/* The first step of a fault's report. Returns only when the caller had
 * interrupts on; then the host's console works and the kept output is on
 * its way. With interrupts off there is nothing to wait for (baochip_port.h). */
static void fault_console(void)
{
    if (interrupts_state() == 0) {
        port_system_reset();
    }
    traps_to_host();
    console_drain();
}

/* The last step: the host's console sends the report with its own
 * interrupts. Should that never end, the unfed watchdog's interrupt ends it
 * in the host's trap handler, with a system reset as well. */
__attribute__((noreturn)) static void fault_end(void)
{
    settle();
    port_system_reset();
}

static void report_and_reset(const char *reason, uint32_t a, uint32_t b)
{
    traps_to_host();
    console_drain();
    printf("PORT error=%s a=0x%lx b=0x%lx\n", reason, (unsigned long)a, (unsigned long)b);
    fault_end();
}

void port_fatal(const char *reason, uint32_t a, uint32_t b)
{
    fault_console();
    printf("PORT error=%s a=0x%lx b=0x%lx\n", reason, (unsigned long)a, (unsigned long)b);
    fault_end();
}

void port_panic_exit(void)
{
    fault_console();
    fault_end();
}

/* The benchmark stubs and the C library end here. */
__attribute__((noreturn)) void exit(int code)
{
    port_exit(code);
}

void port_assert_failed(const char *file, int line)
{
    fault_console();
    printf("PORT error=assert file=%s line=%d\n", file, line);
    fault_end();
}

/* A processor exception: interrupts are off and the state it left is not
 * known. No report. */
void freertos_risc_v_application_exception_handler(uint32_t mcause)
{
    (void)mcause;
    port_system_reset();
}

/* Called from the thread switch, with interrupts off. */
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    port_system_reset();
}

/* newlib's malloc is not thread safe by itself: no thread switch inside it. */
static int scheduler_started(void)
{
    return rtos_owns_traps && xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED;
}

void __malloc_lock(struct _reent *reent)
{
    (void)reent;
    if (scheduler_started()) {
        vTaskSuspendAll();
    }
}

void __malloc_unlock(struct _reent *reent)
{
    (void)reent;
    if (scheduler_started()) {
        (void)xTaskResumeAll();
    }
}

void port_start(void (*first_thread)(void *), uint32_t stack_bytes, uint32_t priority)
{
    /* Before the scheduler runs, the end of a FreeRTOS critical section
     * leaves interrupts off. */
    const uint32_t saved = interrupts_state();
    const BaseType_t created =
        xTaskCreate(first_thread, "main", stack_bytes / sizeof(StackType_t), NULL, priority, NULL);
    interrupts_restore(saved);
    if (created != pdPASS) {
        port_fatal("no_memory_for_main_thread", stack_bytes, 0);
    }
    settle();
    traps_to_rtos();
    vTaskStartScheduler();
    port_fatal("scheduler_returned", 0, 0);
}

int blob_main(const struct fc_host *caller)
{
    io = (const struct fc_io_host *)caller;
    rt = &io->rt;
    if (io->magic != IO_HOST_MAGIC) {
        /* A host from before io_host.h: its table ends where the magic would be. */
        const char *text = "PORT error=host_without_io_functions\n";
        while (*text != '\0') {
            caller->putc((uint8_t)*text++);
        }
        return 3;
    }
    if (io->reset_magic != IO_HOST_RESET_MAGIC) {
        const char *text = "PORT error=host_without_system_reset\n";
        while (*text != '\0') {
            caller->putc((uint8_t)*text++);
        }
        return 3;
    }
    /* Starts the watchdog. From here on a hang ends in a reset: the HAL's
     * monitor thread is the only one that feeds it again. */
    io->watchdog_feed();
    period_ticks = rt->ticks_per_second / PORT_TICK_HZ;
    ticks_per_us = rt->ticks_per_second / 1000000u;
#ifdef PORT_MILLIS_FROM_TICKS
    millis_from_periods =
        ticks_per_us != 0 && (period_ticks - 1u) / ticks_per_us < PORT_TICK_US;
#endif
    shim.putc = port_putc;
    shim.ticks = rt->base.ticks;
    shim.empty_cost = caller->empty_cost;
    /* The blob's startup code is C and does not run C++ constructors. Those
     * of ArduPilot's static semaphores run FreeRTOS critical sections, whose
     * end leaves interrupts off as long as the scheduler has not started. */
    entry_mie = interrupts_state();
    for (init_fn *fn = __init_array_start; fn != __init_array_end; fn++) {
        (*fn)();
    }
    interrupts_restore(entry_mie);
    return platform_blob_main(&shim);
}
