/*
 * QEMU twin of the Dabao host: runs the same blob machine code as the board,
 * with ticks() = retired instructions, so every board time has an exact
 * instruction count next to it. Freestanding: no libc, no floating point.
 */

#include <stdint.h>

#include "fc_host.h"

#define UART_THR (*(volatile uint8_t *)0x10000000u)
#define UART_LSR (*(volatile uint8_t *)0x10000005u)
#define UART_LSR_THR_EMPTY 0x20u

#define SIFIVE_TEST (*(volatile uint32_t *)0x00100000u)
#define SIFIVE_TEST_PASS 0x5555u
#define SIFIVE_TEST_FAIL 0x3333u

int blob_entry(const struct fc_host *host);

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
    static const struct fc_host host = {uart_putc, instructions, 1};
    finish((uint32_t)blob_entry(&host) & 0xffu);
}
