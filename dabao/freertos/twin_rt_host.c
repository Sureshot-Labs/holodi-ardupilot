/*
 * QEMU twin of the Dabao host for the FreeRTOS test blob: the same blob
 * machine code as on the board, with the CLINT machine timer of QEMU's virt
 * machine standing in for TIMER0. A functional check before flashing; its
 * times are instruction counts with the timer's 100-instruction resolution
 * and say nothing about the board.
 *
 * Run with -icount shift=0: one instruction is 1 ns of virtual time and the
 * machine timer counts at 10 MHz, so one timer count is 100 instructions.
 * Freestanding: no libc, no floating point.
 */

#include <stdint.h>

#include "rt_host.h"

#define UART_THR (*(volatile uint8_t *)0x10000000u)
#define UART_LSR (*(volatile uint8_t *)0x10000005u)
#define UART_LSR_THR_EMPTY 0x20u

#define SIFIVE_TEST (*(volatile uint32_t *)0x00100000u)
#define SIFIVE_TEST_PASS 0x5555u
#define SIFIVE_TEST_FAIL 0x3333u

#define MTIMECMP_LOW (*(volatile uint32_t *)0x02004000u)
#define MTIMECMP_HIGH (*(volatile uint32_t *)0x02004004u)
#define MTIME_LOW (*(volatile uint32_t *)0x0200bff8u)
#define MIE_MTIE 0x80u

#define INSTRUCTIONS_PER_COUNT 100u
/* One tick is one instruction. Builds that need the emulated processor to
 * look faster (ap_hal_baochip) override these. */
#ifndef TICKS_PER_SECOND
#define TICKS_PER_SECOND 100000000u
#endif
#ifndef SAMPLES_PER_RUN
#define SAMPLES_PER_RUN 2000u
#endif

int blob_entry(const struct fc_host *host);

/* The test ends long before the low word of mtime wraps (429 s). */
static uint32_t period_counts;
static uint32_t next_expiry;

static void uart_putc(uint32_t c)
{
    while (!(UART_LSR & UART_LSR_THR_EMPTY)) {
    }
    UART_THR = (uint8_t)c;
}

static void uart_puts(const char *text)
{
    while (*text != '\0') {
        uart_putc((uint8_t)*text++);
    }
}

static void uart_hex(uint32_t value)
{
    for (int shift = 28; shift >= 0; shift -= 4) {
        uart_putc((uint8_t)"0123456789abcdef"[(value >> shift) & 0xfu]);
    }
}

static uint32_t instructions(void)
{
    uint32_t value;
    __asm__ volatile("csrr %0, minstret" : "=r"(value));
    return value;
}

static void set_compare(uint32_t low)
{
    MTIMECMP_HIGH = 0;
    MTIMECMP_LOW = low;
}

static void timer_stop(void)
{
    __asm__ volatile("csrc mie, %0" : : "r"(MIE_MTIE));
    MTIMECMP_LOW = UINT32_MAX;
    MTIMECMP_HIGH = UINT32_MAX;
}

static void timer_start(uint32_t period_ticks)
{
    timer_stop();
    if (period_ticks == 0) {
        return;
    }
    period_counts = period_ticks / INSTRUCTIONS_PER_COUNT;
    next_expiry = MTIME_LOW + period_counts;
    set_compare(next_expiry);
    __asm__ volatile("csrs mie, %0" : : "r"(MIE_MTIE));
}

static uint32_t timer_take(void)
{
    uint32_t since = (MTIME_LOW - next_expiry) * INSTRUCTIONS_PER_COUNT;
    next_expiry += period_counts;
    set_compare(next_expiry);
    return since;
}

static uint32_t timer_since_expiry(void)
{
    return (MTIME_LOW - (next_expiry - period_counts)) * INSTRUCTIONS_PER_COUNT;
}

__attribute__((noreturn)) static void finish(uint32_t status)
{
    SIFIVE_TEST = status == 0 ? SIFIVE_TEST_PASS : (status << 16) | SIFIVE_TEST_FAIL;
    for (;;) {
    }
}

__attribute__((noreturn)) void twin_trap(uint32_t mcause, uint32_t mepc, uint32_t mtval)
{
    uart_puts("ERROR trap mcause=0x");
    uart_hex(mcause);
    uart_puts(" mepc=0x");
    uart_hex(mepc);
    uart_puts(" mtval=0x");
    uart_hex(mtval);
    uart_putc('\n');
    finish(3);
}

__attribute__((noreturn)) void twin_main(void)
{
    static const struct fc_rt_host host = {
        {uart_putc, instructions, 1},
        timer_start,
        timer_stop,
        timer_take,
        timer_since_expiry,
        TICKS_PER_SECOND,
        SAMPLES_PER_RUN,
        TWIN_EKF_PASSES,
    };
    finish((uint32_t)blob_entry(&host.base) & 0xffu);
}
