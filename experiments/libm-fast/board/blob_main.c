/* Exhaustive hash run of the integer libm on the chip (README.md in this
 * directory): the loops of a blob for the `fcbench x` command of the
 * bare-metal image (dabao/blob/fc_host.h; blob_entry.c has the entry). For
 * every function selected at compile time
 * (LIBMHASH_FUNCTIONS, a bit mask over enum function) it calls the function
 * on the inputs of hash_plan.h, folds every result and every errno change
 * into the hash, and prints one line per part and one per function:
 *
 *   LIBMHASH begin functions=0x<mask> parts=<n>
 *   LIBMHASH fn=<name> part=<k> a=<hex> b=<hex> ticks=0x<hex>
 *   LIBMHASH fn=<name> part=edges a=<hex> b=<hex> ticks=0x<hex>   (two arguments)
 *   LIBMHASH fn=<name> final inputs=0x<hex> a=<hex> b=<hex> ticks=0x<hex>
 *   LIBMHASH done
 *
 * a and b of a part line are the hash of that part alone (so that a
 * truncated run can be checked), those of the final line the hash over the
 * parts' hashes in order; expected.c prints the same lines without ticks.
 * ticks is what the part took in the host's unit: TIMER0 ticks (CPU cycles)
 * on the board, instructions in QEMU.
 *
 * On the QEMU twin (the host says so through empty_cost) only the first part
 * of every function runs, so that the same machine code can be checked
 * against expected.txt in minutes. */
#include <errno.h>
#include <stdint.h>

#include "fc_host.h"
#include "hash_plan.h"

#ifndef LIBMHASH_FUNCTIONS
#define LIBMHASH_FUNCTIONS 0xffu
#endif

float sinf(float x);
float cosf(float x);
float tanf(float x);
float asinf(float x);
float acosf(float x);
float atanf(float x);
float atan2f(float y, float x);
float fmodf(float x, float y);

int libmhash_run(const struct fc_host *caller);

/* TIMER0 wraps every 12 s at 350 MHz: the counter is read every 2^16 inputs
 * (at most half a second) and the differences are summed. */
#define TICK_STRIDE_LOG2 16

static const struct fc_host *host;
static uint32_t last_ticks;
static uint64_t part_ticks;

union float_bits {
    float value;
    uint32_t bits;
};

static inline float as_float(uint32_t bits)
{
    const union float_bits u = {.bits = bits};
    return u.value;
}

static inline uint32_t as_bits(float value)
{
    const union float_bits u = {.value = value};
    return u.bits;
}

static void put_text(const char *text)
{
    while (*text != '\0') {
        host->putc((uint8_t)*text++);
    }
}

static void put_hex(uint32_t value)
{
    for (int shift = 28; shift >= 0; shift -= 4) {
        host->putc((uint8_t)"0123456789abcdef"[(value >> shift) & 0xfu]);
    }
}

static void put_decimal(uint32_t value)
{
    char digits[10];
    int count = 0;
    do {
        digits[count++] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value != 0);
    while (count > 0) {
        host->putc((uint8_t)digits[--count]);
    }
}

static void put_hash(const struct mix *mix, uint64_t ticks)
{
    put_text(" a=");
    put_hex(mix->a);
    put_text(" b=");
    put_hex(mix->b);
    put_text(" ticks=0x");
    put_hex((uint32_t)(ticks >> 32));
    put_hex((uint32_t)ticks);
    host->putc('\n');
}

static void count_ticks(void)
{
    const uint32_t now = host->ticks();
    part_ticks += now - last_ticks;
    last_ticks = now;
}

static inline void fold_errno(struct mix *mix)
{
    if (errno != 0) {
        mix_fold(mix, errno == EDOM ? ERRNO_EDOM_MARK : ERRNO_OTHER_MARK);
        errno = 0;
    }
}

/* One stretch of 2^16 inputs of a one-argument function: a loop of its own
 * per function, with a direct call as in the vehicle. */
#define UNARY_STRETCH(name, FOLD_ERRNO)                                               \
    __attribute__((noinline)) static void stretch_##name(struct mix *mix, uint32_t first) \
    {                                                                                 \
        uint32_t index = first;                                                       \
        do {                                                                          \
            mix_fold(mix, as_bits(name(as_float(unary_input(index)))));               \
            FOLD_ERRNO;                                                               \
        } while ((++index & ((1u << TICK_STRIDE_LOG2) - 1u)) != 0);                   \
    }

UNARY_STRETCH(sinf, (void)0)
UNARY_STRETCH(cosf, (void)0)
UNARY_STRETCH(tanf, (void)0)
UNARY_STRETCH(asinf, fold_errno(mix))
UNARY_STRETCH(acosf, fold_errno(mix))
UNARY_STRETCH(atanf, (void)0)

static inline void fold_pair(struct mix *mix, uint32_t function, uint32_t first, uint32_t second)
{
    if (function == FN_ATAN2F) {
        mix_fold(mix, as_bits(atan2f(as_float(first), as_float(second))));
    } else {
        mix_fold(mix, as_bits(fmodf(as_float(first), as_float(second))));
    }
    fold_errno(mix);
}

__attribute__((noinline)) static void stretch_pairs(struct mix *mix, uint32_t function,
                                                    uint32_t first_index)
{
    uint32_t index = first_index;
    do {
        uint32_t first, second;
        pair_input(function, index, &first, &second);
        fold_pair(mix, function, first, second);
    } while ((++index & ((1u << TICK_STRIDE_LOG2) - 1u)) != 0);
}

static void stretch(struct mix *mix, uint32_t function, uint32_t first)
{
    switch (function) {
        case FN_SINF:
            stretch_sinf(mix, first);
            break;
        case FN_COSF:
            stretch_cosf(mix, first);
            break;
        case FN_TANF:
            stretch_tanf(mix, first);
            break;
        case FN_ASINF:
            stretch_asinf(mix, first);
            break;
        case FN_ACOSF:
            stretch_acosf(mix, first);
            break;
        case FN_ATANF:
            stretch_atanf(mix, first);
            break;
        default:
            stretch_pairs(mix, function, first);
            break;
    }
}

static void begin_line(uint32_t function)
{
    put_text("LIBMHASH fn=");
    put_text(function_names[function]);
}

/* Prints the hash of a finished part and folds it into the function's. */
static void end_part(struct mix *total, const struct mix *part)
{
    mix_fold(total, part->a);
    mix_fold(total, part->b);
    count_ticks();
    put_hash(part, part_ticks);
}

static void run_function(uint32_t function, uint32_t parts)
{
    const uint32_t binary = function >= FN_FIRST_BINARY;
    const uint32_t part_log2 = binary ? PAIR_PART_LOG2 : UNARY_PART_LOG2;
    struct mix total = mix_part_start(function, PARTS + 1u);
    uint64_t function_ticks = 0;
    uint64_t inputs = 0;
    errno = 0;
    for (uint32_t part = 0; part < parts; part++) {
        struct mix mix = mix_part_start(function, part);
        part_ticks = 0;
        last_ticks = host->ticks();
        const uint32_t first = part << part_log2;
        for (uint32_t offset = 0; offset < (1u << part_log2); offset += 1u << TICK_STRIDE_LOG2) {
            stretch(&mix, function, first + offset);
            count_ticks();
        }
        inputs += 1ull << part_log2;
        begin_line(function);
        put_text(" part=");
        put_decimal(part);
        end_part(&total, &mix);
        function_ticks += part_ticks;
    }
    if (binary) {
        struct mix mix = mix_part_start(function, PARTS);
        part_ticks = 0;
        last_ticks = host->ticks();
        for (uint32_t i = 0; i < EDGE_COUNT; i++) {
            for (uint32_t j = 0; j < EDGE_COUNT; j++) {
                fold_pair(&mix, function, edge_values[i], edge_values[j]);
            }
        }
        inputs += EDGE_COUNT * EDGE_COUNT;
        begin_line(function);
        put_text(" part=edges");
        end_part(&total, &mix);
        function_ticks += part_ticks;
    }
    begin_line(function);
    put_text(" final inputs=0x");
    put_hex((uint32_t)(inputs >> 32));
    put_hex((uint32_t)inputs);
    put_hash(&total, function_ticks);
}

int libmhash_run(const struct fc_host *caller)
{
    host = caller;
    /* The twin counts instructions and says so with empty_cost = 1. */
    const uint32_t parts = host->empty_cost != 0 ? 1u : PARTS;
    put_text("LIBMHASH begin functions=0x");
    put_hex(LIBMHASH_FUNCTIONS);
    put_text(" parts=");
    put_decimal(parts);
    host->putc('\n');
    for (uint32_t function = 0; function < FN_COUNT; function++) {
        if ((LIBMHASH_FUNCTIONS >> function) & 1u) {
            run_function(function, parts);
        }
    }
    put_text("LIBMHASH done\n");
    return 0;
}
