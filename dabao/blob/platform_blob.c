/*
 * Benchmark platform for a blob: output and time come from the host that
 * called blob_entry() (fc_host.h). Replaces harness/rt/platform_rv32.c and
 * newlib's stdio, which would add about 40 kB to a 96 kB flash slot.
 */

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "bench.h"
#include "bench_platform.h"
#include "fc_host.h"

#define MSTATUS_MIE 8u
#define CALIBRATION_RUNS 32

__attribute__((noreturn)) void blob_exit(int code);
void bench_empty(uint32_t iter);
int main(void);

const char blob_name[32] __attribute__((section(".blob_name"), used)) = BLOB_NAME;

const int bench_platform_counts = 1;

static const struct fc_host *host;
static uint32_t call_overhead;

int blob_main(const struct fc_host *caller)
{
    host = caller;
    return main();
}

__attribute__((noreturn)) void exit(int code)
{
    blob_exit(code);
}

uint64_t bench_instret(void)
{
    return host->ticks();
}

/* Interrupts stay off while a sample runs, so a USB interrupt cannot land
 * inside it. Never inlined: calibration and measurement share one code path.
 * A blob built with BLOB_INTERRUPTIBLE leaves them on: it is the workload
 * under which dabao/io measures interrupt latency, not a benchmark. */
__attribute__((noinline)) static uint32_t count_raw(bench_fn fn, uint32_t iter)
{
    uint32_t (*ticks)(void) = host->ticks;
#ifdef BLOB_INTERRUPTIBLE
    uint32_t start = ticks();
    fn(iter);
    uint32_t end = ticks();
#else
    uint32_t previous;
    __asm__ volatile("csrrci %0, mstatus, 8" : "=r"(previous));
    uint32_t start = ticks();
    fn(iter);
    uint32_t end = ticks();
    __asm__ volatile("csrs mstatus, %0" : : "r"(previous & MSTATUS_MIE));
#endif
    return end - start;
}

void bench_platform_init(void)
{
    uint32_t smallest = UINT32_MAX;
    for (int i = 0; i < CALIBRATION_RUNS; i++) {
        uint32_t raw = count_raw(bench_empty, 0);
        if (raw < smallest) {
            smallest = raw;
        }
    }
    call_overhead = smallest - host->empty_cost;
    printf("CALIB call_overhead=%lu\n", (unsigned long)call_overhead);
}

uint32_t bench_count_once(bench_fn fn, uint32_t iter)
{
    uint32_t raw = count_raw(fn, iter);
    return raw > call_overhead ? raw - call_overhead : 0;
}

/* ---- minimal formatted output ---------------------------------------- */

typedef struct {
    char *buffer; /* NULL: write to the host */
    size_t size;
    size_t length;
} sink_t;

static void emit(sink_t *sink, char c)
{
    if (sink->buffer == NULL) {
        host->putc((uint8_t)c);
    } else if (sink->length + 1 < sink->size) {
        sink->buffer[sink->length] = c;
    }
    sink->length++;
}

static void emit_number(sink_t *sink, unsigned long long value, unsigned base, int negative,
                        int width, char pad)
{
    char digits[24];
    int count = 0;
    do {
        unsigned digit = (unsigned)(value % base);
        digits[count++] = (char)(digit < 10 ? '0' + digit : 'a' + digit - 10);
        value /= base;
    } while (value != 0);
    int length = count + negative;
    if (negative && pad == '0') {
        emit(sink, '-');
    }
    for (; length < width; length++) {
        emit(sink, pad);
    }
    if (negative && pad != '0') {
        emit(sink, '-');
    }
    while (count > 0) {
        emit(sink, digits[--count]);
    }
}

/* Supports %s %c %d %i %u %x with 0/width and l/ll/z. Floating-point
 * conversions consume their argument and print "?": no benchmark that runs
 * on the board prints one. */
static void format(sink_t *sink, const char *fmt, va_list args)
{
    for (; *fmt != '\0'; fmt++) {
        if (*fmt != '%') {
            emit(sink, *fmt);
            continue;
        }
        fmt++;
        char pad = ' ';
        int width = 0;
        int longs = 0;
        if (*fmt == '0') {
            pad = '0';
            fmt++;
        }
        for (; *fmt >= '0' && *fmt <= '9'; fmt++) {
            width = width * 10 + (*fmt - '0');
        }
        if (*fmt == '.') {
            for (fmt++; *fmt >= '0' && *fmt <= '9'; fmt++) {
            }
        }
        for (; *fmt == 'l' || *fmt == 'z'; fmt++) {
            longs += *fmt == 'l';
        }
        switch (*fmt) {
        case 's': {
            const char *text = va_arg(args, const char *);
            while (*text != '\0') {
                emit(sink, *text++);
            }
            break;
        }
        case 'c':
            emit(sink, (char)va_arg(args, int));
            break;
        case 'd':
        case 'i': {
            long long value = longs >= 2 ? va_arg(args, long long) : va_arg(args, long);
            unsigned long long magnitude =
                value < 0 ? 0ull - (unsigned long long)value : (unsigned long long)value;
            emit_number(sink, magnitude, 10, value < 0, width, pad);
            break;
        }
        case 'u':
        case 'x': {
            unsigned long long value =
                longs >= 2 ? va_arg(args, unsigned long long) : va_arg(args, unsigned long);
            emit_number(sink, value, *fmt == 'x' ? 16 : 10, 0, width, pad);
            break;
        }
        case 'e':
        case 'f':
        case 'g':
            (void)va_arg(args, double);
            emit(sink, '?');
            break;
        case '%':
            emit(sink, '%');
            break;
        default:
            emit(sink, '%');
            emit(sink, *fmt);
            break;
        }
    }
}

int printf(const char *fmt, ...)
{
    sink_t sink = {NULL, 0, 0};
    va_list args;
    va_start(args, fmt);
    format(&sink, fmt, args);
    va_end(args);
    return (int)sink.length;
}

int vprintf(const char *fmt, va_list args)
{
    sink_t sink = {NULL, 0, 0};
    format(&sink, fmt, args);
    return (int)sink.length;
}

int snprintf(char *out, size_t size, const char *fmt, ...)
{
    sink_t sink = {out, size, 0};
    va_list args;
    va_start(args, fmt);
    format(&sink, fmt, args);
    va_end(args);
    if (size > 0) {
        out[sink.length < size ? sink.length : size - 1] = '\0';
    }
    return (int)sink.length;
}

int putchar(int c)
{
    host->putc((uint8_t)c);
    return c;
}

int puts(const char *text)
{
    while (*text != '\0') {
        host->putc((uint8_t)*text++);
    }
    host->putc('\n');
    return 0;
}

/* ---- heap for newlib's malloc (blobs that allocate) -------------------- */

extern char __heap_start[];
extern char __heap_end[];

void *_sbrk(ptrdiff_t increment)
{
    static char *brk = __heap_start;
    if (increment > __heap_end - brk) {
        return (void *)-1;
    }
    char *previous = brk;
    brk += increment;
    return previous;
}
