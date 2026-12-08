/* QEMU `virt` machine support: UART output, exit, newlib syscalls, minstret. */

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <sys/stat.h>

#include "bench.h"
#include "bench_platform.h"

#define UART_THR (*(volatile uint8_t *)0x10000000u)
#define UART_LSR (*(volatile uint8_t *)0x10000005u)
#define UART_LSR_THR_EMPTY 0x20u

#define SIFIVE_TEST (*(volatile uint32_t *)0x00100000u)
#define SIFIVE_TEST_PASS 0x5555u
#define SIFIVE_TEST_FAIL 0x3333u

#define CSR_READ(csr)                                                                    \
    ({                                                                                   \
        uint32_t value_;                                                                 \
        __asm__ volatile("csrr %0, " #csr : "=r"(value_));                               \
        value_;                                                                          \
    })

extern char __heap_start[];
extern char __heap_end[];

void bench_empty(uint32_t iter);

const int bench_platform_counts = 1;

static uint32_t call_overhead;

static void uart_putc(char c)
{
    while (!(UART_LSR & UART_LSR_THR_EMPTY)) {
    }
    UART_THR = (uint8_t)c;
}

__attribute__((noreturn)) void _exit(int code)
{
    uint32_t status = (uint32_t)code & 0xFFFFu;
    SIFIVE_TEST = status == 0 ? SIFIVE_TEST_PASS : (status << 16) | SIFIVE_TEST_FAIL;
    for (;;) {
    }
}

__attribute__((noreturn)) void rt_trap(uint32_t mcause, uint32_t mepc, uint32_t mtval)
{
    printf("ERROR trap mcause=0x%08" PRIx32 " mepc=0x%08" PRIx32 " mtval=0x%08" PRIx32 "\n",
           mcause, mepc, mtval);
    _exit(3);
}

int _write(int fd, const char *buf, int len)
{
    (void)fd;
    for (int i = 0; i < len; i++) {
        uart_putc(buf[i]);
    }
    return len;
}

void *_sbrk(int increment)
{
    static char *heap_top = __heap_start;
    if (increment > __heap_end - heap_top) {
        errno = ENOMEM;
        return (void *)-1;
    }
    char *previous = heap_top;
    heap_top += increment;
    return previous;
}

int _fstat(int fd, struct stat *st)
{
    (void)fd;
    st->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int fd)
{
    (void)fd;
    return 1;
}

int _close(int fd)
{
    (void)fd;
    errno = EBADF;
    return -1;
}

int _lseek(int fd, int offset, int whence)
{
    (void)fd;
    (void)offset;
    (void)whence;
    errno = ESPIPE;
    return -1;
}

int _read(int fd, char *buf, int len)
{
    (void)fd;
    (void)buf;
    (void)len;
    return 0;
}

int _getpid(void)
{
    return 1;
}

int _kill(int pid, int sig)
{
    (void)pid;
    (void)sig;
    errno = EINVAL;
    return -1;
}

uint64_t bench_instret(void)
{
    uint32_t high;
    uint32_t low;
    uint32_t high_again;
    do {
        high = CSR_READ(minstreth);
        low = CSR_READ(minstret);
        high_again = CSR_READ(minstreth);
    } while (high != high_again);
    return ((uint64_t)high << 32) | low;
}

/* Never inlined, so calibration and measurement share one code path and
 * the fixed cost around fn() is the same constant for both. */
__attribute__((noinline)) static uint32_t count_raw(bench_fn fn, uint32_t iter)
{
    uint64_t start = bench_instret();
    fn(iter);
    uint64_t end = bench_instret();
    return (uint32_t)(end - start);
}

void bench_platform_init(void)
{
    /* bench_empty is exactly one instruction (`ret`). */
    call_overhead = count_raw(bench_empty, 0) - 1;
}

uint32_t bench_count_once(bench_fn fn, uint32_t iter)
{
    return count_raw(fn, iter) - call_overhead;
}
