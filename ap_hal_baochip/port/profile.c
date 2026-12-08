/* See profile.h. Output format: copter/profile_report.py reads it. */

#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "baochip_port.h"
#include "profile.h"

#define NO_INSTRUMENT __attribute__((no_instrument_function))

#define FN_SLOTS 1024u
#define STACK_DEPTH 64u
#define TOUCHED_MAX 256u
#define SIGNATURES 64u
#define SERIES 4096u
#define HISTOGRAM_BINS 128u
#define HISTOGRAM_BIN_US 100u
/* A flight phase of 20 s hits 25,000 different places. */
#define PC_SLOTS 40000u
#define PC_PROBES 32u
#define THREADS 8u
#define CALIBRATION_CALLS 1000u
/* A function "did real work" in a root call when its own code ran this long. */
#define BIG_SELF_US 200u

/* Sample key: context << 21 | (offset of the pc in the image) >> 1. */
#define KEY_PC_BITS 21u
#define KEY_PC_HOST ((1u << KEY_PC_BITS) - 1u)
/* Contexts: 0 main thread outside instrumented code, 1 + slot inside it,
 * CONTEXT_THREAD + n for the other threads. */
#define CONTEXT_THREAD (FN_SLOTS + 1u)

extern char __blob_start[];
extern char __data_lma[];
extern char __data_start[];
extern char __data_end[];

struct slot {
    uint32_t function;
    uint32_t calls;
    uint32_t child_calls;
    uint32_t descendant_calls;
    uint64_t inclusive_cpu;
    uint64_t self_cpu;
    uint64_t inclusive_wall;
    uint32_t max_wall;
    uint32_t max_cpu;
    /* Within the current call of the root function. */
    uint32_t generation;
    uint32_t current_self;
    uint16_t current_calls;
    /* 1 + bit number in the signatures once the function did real work. */
    uint8_t big_bit;
};

/* Times of a call are differences of the low 32 bits of the tick count:
 * good for calls shorter than 12 s. */
struct frame {
    struct slot *slot;
    uint32_t wall;
    uint32_t cpu;
    uint32_t child_cpu;
    uint32_t descendants;
};

struct signature {
    uint32_t mask;
    uint32_t count;
    uint64_t wall;
    uint64_t cpu;
    uint32_t max_wall;
};

struct worst_entry {
    uint16_t slot;
    uint16_t calls;
    uint32_t self;
};

static volatile int enabled;
static int calibrating;
static TaskHandle_t main_thread;
static TaskHandle_t idle_thread;
static TaskHandle_t threads[THREADS];

/* The main thread's run time up to the last context switch. */
static int main_running;
static uint64_t switched_in_at;
static uint64_t main_run;

static struct slot slots[FN_SLOTS];
static uint32_t slots_used;
static struct frame stack[STACK_DEPTH];
static uint32_t depth;
static uint32_t stack_errors;

static uint32_t root_function;
static int root_depth = -1;
static uint32_t generation;
static uint16_t touched[TOUCHED_MAX];
static uint32_t touched_count;
static uint32_t touched_overflow;
static uint32_t big_bits;
static uint16_t big_slot[32];
static struct signature signatures[SIGNATURES];
static uint32_t signature_count;
static uint32_t signature_overflow;
static uint16_t series_wall_us[SERIES];
static uint8_t series_signature[SERIES];
static uint32_t series_count;
static uint32_t histogram[HISTOGRAM_BINS];
static uint32_t worst_wall;
static uint32_t worst_cpu;
static struct worst_entry worst[TOUCHED_MAX];
static uint32_t worst_count;

static uint32_t pc_keys[PC_SLOTS];
static uint16_t pc_counts[PC_SLOTS];
static uint32_t samples;
static uint32_t idle_samples;
static uint32_t samples_dropped;

static uint64_t begin_ticks;
static uint64_t begin_main_run;
/* Ticks per 1000 instrumented calls: the whole cost, and the part that the
 * called function's own time contains. */
static uint32_t calibration_total;
static uint32_t calibration_inner;

NO_INSTRUMENT static inline uint32_t interrupts_off(void)
{
    uint32_t previous;
    __asm__ volatile("csrrci %0, mstatus, 8" : "=r"(previous));
    return previous & 8u;
}

NO_INSTRUMENT static inline void interrupts_restore(uint32_t saved)
{
    __asm__ volatile("csrs mstatus, %0" : : "r"(saved));
}

/* Where a code address lies in the image as it is flashed, counted from the
 * blob's start; UINT32_MAX outside the blob. Code that runs from RAM is
 * linked into .data (blob.ld.in, RAM_CODE): its place in the image is where
 * .data is stored. */
NO_INSTRUMENT static inline uint32_t image_offset(uint32_t address)
{
    if (address >= (uint32_t)__blob_start && address < (uint32_t)__data_lma) {
        return address - (uint32_t)__blob_start;
    }
    if (address >= (uint32_t)__data_start && address < (uint32_t)__data_end) {
        return address - (uint32_t)__data_start + ((uint32_t)__data_lma - (uint32_t)__blob_start);
    }
    return UINT32_MAX;
}

NO_INSTRUMENT void port_profile_switched_in(uint64_t now_ticks)
{
    if (main_running) {
        main_run += now_ticks - switched_in_at;
    }
    main_running = main_thread != NULL && xTaskGetCurrentTaskHandle() == main_thread;
    switched_in_at = now_ticks;
}

/* Interrupts are off. */
NO_INSTRUMENT static inline void read_clocks(uint32_t *wall, uint32_t *cpu)
{
    *wall = port_profile_ticks();
    *cpu = calibrating ? *wall : (uint32_t)main_run + (*wall - (uint32_t)switched_in_at);
}

NO_INSTRUMENT static struct slot *slot_of(uint32_t function)
{
    uint32_t index = ((function >> 1) * 2654435761u) >> 22;
    for (uint32_t probe = 0; probe < FN_SLOTS; probe++) {
        struct slot *slot = &slots[index];
        if (slot->function == function) {
            return slot;
        }
        if (slot->function == 0) {
            slot->function = function;
            slots_used++;
            return slot;
        }
        index = (index + 1u) % FN_SLOTS;
    }
    return NULL;
}

/* Whether this call counts: measuring is on, the main thread runs, and with
 * a root function set, the call is the root's or comes from inside it. */
NO_INSTRUMENT static inline int measured(uint32_t function)
{
    if (!enabled) {
        return 0;
    }
    if (calibrating) {
        return 1;
    }
    if (root_function != 0 && root_depth < 0 && function != root_function) {
        return 0;
    }
    return main_running;
}

NO_INSTRUMENT void __cyg_profile_func_enter(void *function, void *call_site)
{
    (void)call_site;
    if (!measured((uint32_t)function)) {
        return;
    }
    const uint32_t saved = interrupts_off();
    struct slot *slot = depth < STACK_DEPTH ? slot_of((uint32_t)function) : NULL;
    if (slot == NULL) {
        stack_errors++;
        depth = 0;
        root_depth = -1;
        interrupts_restore(saved);
        return;
    }
    if (depth > 0) {
        stack[depth - 1u].slot->child_calls++;
    }
    if ((uint32_t)function == root_function && root_depth < 0) {
        root_depth = (int)depth;
        generation++;
        touched_count = 0;
    }
    struct frame *frame = &stack[depth++];
    frame->slot = slot;
    frame->child_cpu = 0;
    frame->descendants = 0;
    read_clocks(&frame->wall, &frame->cpu);
    interrupts_restore(saved);
}

/* The root function returned: which functions did real work in this call. */
NO_INSTRUMENT static void root_call_ended(uint32_t wall, uint32_t cpu)
{
    const uint32_t ticks_per_us = port_ticks_per_second() / 1000000u;
    const uint32_t big = BIG_SELF_US * ticks_per_us;
    uint32_t mask = 0;
    for (uint32_t i = 0; i < touched_count; i++) {
        struct slot *slot = &slots[touched[i]];
        if (slot->current_self < big) {
            continue;
        }
        if (slot->big_bit == 0 && big_bits < 32u) {
            big_slot[big_bits] = touched[i];
            slot->big_bit = (uint8_t)++big_bits;
        }
        if (slot->big_bit != 0) {
            mask |= 1u << (slot->big_bit - 1u);
        }
    }
    uint32_t index = 0;
    while (index < signature_count && signatures[index].mask != mask) {
        index++;
    }
    if (index == signature_count) {
        if (signature_count < SIGNATURES) {
            signatures[signature_count++].mask = mask;
        } else {
            signature_overflow++;
            index = SIGNATURES - 1u;
        }
    }
    struct signature *signature = &signatures[index];
    signature->count++;
    signature->wall += wall;
    signature->cpu += cpu;
    if (wall > signature->max_wall) {
        signature->max_wall = wall;
    }
    const uint32_t wall_us = wall / ticks_per_us;
    series_wall_us[series_count % SERIES] = wall_us > UINT16_MAX ? UINT16_MAX : (uint16_t)wall_us;
    series_signature[series_count % SERIES] = (uint8_t)index;
    series_count++;
    const uint32_t bin = wall_us / HISTOGRAM_BIN_US;
    histogram[bin < HISTOGRAM_BINS ? bin : HISTOGRAM_BINS - 1u]++;
    if (wall > worst_wall) {
        worst_wall = wall;
        worst_cpu = cpu;
        worst_count = touched_count;
        for (uint32_t i = 0; i < touched_count; i++) {
            const struct slot *slot = &slots[touched[i]];
            worst[i].slot = touched[i];
            worst[i].calls = slot->current_calls;
            worst[i].self = slot->current_self;
        }
    }
}

NO_INSTRUMENT void __cyg_profile_func_exit(void *function, void *call_site)
{
    (void)call_site;
    if (!measured((uint32_t)function)) {
        return;
    }
    const uint32_t saved = interrupts_off();
    uint32_t wall;
    uint32_t cpu;
    read_clocks(&wall, &cpu);
    if (depth == 0) {
        /* Entered before measuring began. */
        interrupts_restore(saved);
        return;
    }
    struct frame *frame = &stack[--depth];
    struct slot *slot = frame->slot;
    if (slot->function != (uint32_t)function) {
        stack_errors++;
        depth = 0;
        root_depth = -1;
        interrupts_restore(saved);
        return;
    }
    const uint32_t spent_wall = wall - frame->wall;
    const uint32_t spent_cpu = cpu - frame->cpu;
    const uint32_t self = spent_cpu - frame->child_cpu;
    slot->calls++;
    slot->descendant_calls += frame->descendants;
    slot->inclusive_cpu += spent_cpu;
    slot->self_cpu += self;
    slot->inclusive_wall += spent_wall;
    if (spent_wall > slot->max_wall) {
        slot->max_wall = spent_wall;
    }
    if (spent_cpu > slot->max_cpu) {
        slot->max_cpu = spent_cpu;
    }
    if (depth > 0) {
        stack[depth - 1u].child_cpu += spent_cpu;
        stack[depth - 1u].descendants += frame->descendants + 1u;
    }
    if (root_depth >= 0) {
        if (slot->generation != generation) {
            slot->generation = generation;
            slot->current_self = 0;
            slot->current_calls = 0;
            if (touched_count < TOUCHED_MAX) {
                touched[touched_count++] = (uint16_t)(slot - slots);
            } else {
                touched_overflow++;
            }
        }
        slot->current_self += self;
        slot->current_calls++;
        if ((int)depth == root_depth) {
            root_depth = -1;
            root_call_ended(spent_wall, spent_cpu);
        }
    }
    interrupts_restore(saved);
}

NO_INSTRUMENT static uint32_t thread_context(TaskHandle_t thread)
{
    for (uint32_t i = 0; i < THREADS; i++) {
        if (threads[i] == thread) {
            return CONTEXT_THREAD + i;
        }
        if (threads[i] == NULL) {
            threads[i] = thread;
            return CONTEXT_THREAD + i;
        }
    }
    return CONTEXT_THREAD + THREADS;
}

NO_INSTRUMENT void port_profile_sample(uint32_t mepc)
{
    if (!enabled || calibrating) {
        return;
    }
    samples++;
    const TaskHandle_t thread = xTaskGetCurrentTaskHandle();
    if (thread == idle_thread) {
        idle_samples++;
        return;
    }
    uint32_t context;
    if (thread == main_thread) {
        context = depth > 0 ? 1u + (uint32_t)(stack[depth - 1u].slot - slots) : 0;
    } else {
        context = thread_context(thread);
    }
    const uint32_t offset = image_offset(mepc);
    const uint32_t pc = offset == UINT32_MAX ? KEY_PC_HOST : offset >> 1;
    const uint32_t key = (context << KEY_PC_BITS) | pc;
    uint32_t index = (uint32_t)(((uint64_t)(key * 2654435761u) * PC_SLOTS) >> 32);
    for (uint32_t probe = 0; probe < PC_PROBES; probe++) {
        if (pc_keys[index] == key || pc_keys[index] == 0) {
            pc_keys[index] = key;
            if (pc_counts[index] != UINT16_MAX) {
                pc_counts[index]++;
            }
            return;
        }
        index = (index + 1u) % PC_SLOTS;
    }
    samples_dropped++;
}

/* The compiler's instrumentation of an empty function, written out. */
NO_INSTRUMENT __attribute__((noinline)) static void empty_instrumented(void)
{
    __cyg_profile_func_enter((void *)empty_instrumented, NULL);
    __asm__ volatile("");
    __cyg_profile_func_exit((void *)empty_instrumented, NULL);
}

NO_INSTRUMENT __attribute__((noinline)) static void empty_plain(void)
{
    __asm__ volatile("");
}

NO_INSTRUMENT void port_profile_calibrate(void)
{
    main_thread = xTaskGetHandle("main");
    idle_thread = xTaskGetIdleTaskHandle();
    memset(slots, 0, sizeof(slots));
    slots_used = 0;
    depth = 0;
    calibrating = 1;
    enabled = 1;
    const uint64_t start = port_ticks64();
    for (uint32_t i = 0; i < CALIBRATION_CALLS; i++) {
        empty_plain();
    }
    const uint64_t middle = port_ticks64();
    for (uint32_t i = 0; i < CALIBRATION_CALLS; i++) {
        empty_instrumented();
    }
    const uint64_t end = port_ticks64();
    enabled = 0;
    calibrating = 0;
    const uint64_t plain = middle - start;
    const uint64_t instrumented = end - middle;
    calibration_total = instrumented > plain ? (uint32_t)(instrumented - plain) : 0;
    calibration_inner = (uint32_t)slot_of((uint32_t)empty_instrumented)->inclusive_wall;
}

NO_INSTRUMENT void port_profile_set_root(void *function)
{
    root_function = (uint32_t)function;
}

NO_INSTRUMENT void port_profile_begin(void)
{
    const uint32_t saved = interrupts_off();
    memset(slots, 0, sizeof(slots));
    memset(signatures, 0, sizeof(signatures));
    memset(histogram, 0, sizeof(histogram));
    memset(pc_keys, 0, sizeof(pc_keys));
    memset(pc_counts, 0, sizeof(pc_counts));
    slots_used = 0;
    depth = 0;
    stack_errors = 0;
    root_depth = -1;
    touched_count = 0;
    touched_overflow = 0;
    big_bits = 0;
    signature_count = 0;
    signature_overflow = 0;
    series_count = 0;
    worst_wall = 0;
    worst_count = 0;
    samples = 0;
    idle_samples = 0;
    samples_dropped = 0;
    begin_ticks = port_ticks64();
    begin_main_run = main_run;
    enabled = 1;
    interrupts_restore(saved);
}

/* The console buffer holds 32 KiB: hand it to the host well before that. */
NO_INSTRUMENT static void flush_every(uint32_t *lines, uint32_t limit)
{
    if (++*lines >= limit) {
        *lines = 0;
        port_io()->watchdog_feed();
        port_console_flush();
    }
}

NO_INSTRUMENT static void print_functions(void)
{
    uint32_t lines = 0;
    for (uint32_t i = 0; i < FN_SLOTS; i++) {
        const struct slot *slot = &slots[i];
        if (slot->function == 0 || slot->calls == 0) {
            continue;
        }
        printf("PROF fn slot=%lu at=%lx calls=%lu child_calls=%lu descendant_calls=%lu "
               "inclusive_cpu=%llu self_cpu=%llu inclusive_wall=%llu max_wall=%lu max_cpu=%lu\n",
               (unsigned long)i, (unsigned long)image_offset(slot->function),
               (unsigned long)slot->calls, (unsigned long)slot->child_calls,
               (unsigned long)slot->descendant_calls, (unsigned long long)slot->inclusive_cpu,
               (unsigned long long)slot->self_cpu, (unsigned long long)slot->inclusive_wall,
               (unsigned long)slot->max_wall, (unsigned long)slot->max_cpu);
        flush_every(&lines, 64);
    }
}

NO_INSTRUMENT static void print_root_calls(void)
{
    uint32_t lines = 0;
    for (uint32_t i = 0; i < big_bits; i++) {
        printf("PROF bit bit=%lu slot=%u\n", (unsigned long)i, big_slot[i]);
    }
    for (uint32_t i = 0; i < signature_count; i++) {
        const struct signature *signature = &signatures[i];
        printf("PROF signature index=%lu mask=%lx count=%lu wall=%llu cpu=%llu max_wall=%lu\n",
               (unsigned long)i, (unsigned long)signature->mask, (unsigned long)signature->count,
               (unsigned long long)signature->wall, (unsigned long long)signature->cpu,
               (unsigned long)signature->max_wall);
    }
    printf("PROF worst wall=%lu cpu=%lu\n", (unsigned long)worst_wall, (unsigned long)worst_cpu);
    for (uint32_t i = 0; i < worst_count; i++) {
        printf("PROF worst_fn slot=%u calls=%u self_cpu=%lu\n", worst[i].slot, worst[i].calls,
               (unsigned long)worst[i].self);
        flush_every(&lines, 128);
    }
    printf("PROF histogram bin_us=%u", HISTOGRAM_BIN_US);
    for (uint32_t i = 0; i < HISTOGRAM_BINS; i++) {
        if (histogram[i] != 0) {
            printf(" %lu:%lu", (unsigned long)i, (unsigned long)histogram[i]);
        }
    }
    printf("\n");
    port_console_flush();
    /* Oldest first: wall microseconds and signature of each root call. */
    const uint32_t kept = series_count < SERIES ? series_count : SERIES;
    for (uint32_t i = 0; i < kept; i++) {
        const uint32_t index = (series_count - kept + i) % SERIES;
        if (i % 32u == 0) {
            printf("%sPROF series", i == 0 ? "" : "\n");
            flush_every(&lines, 64);
        }
        printf(" %u:%u", series_wall_us[index], series_signature[index]);
    }
    printf("\n");
    port_console_flush();
}

NO_INSTRUMENT static void print_samples(void)
{
    uint32_t lines = 0;
    uint32_t printed = 0;
    for (uint32_t i = 0; i < THREADS; i++) {
        if (threads[i] != NULL) {
            printf("PROF thread context=%lu name=%s\n", (unsigned long)(CONTEXT_THREAD + i),
                   pcTaskGetName(threads[i]));
        }
    }
    /* Key and count of every place that was hit, in hexadecimal. */
    for (uint32_t i = 0; i < PC_SLOTS; i++) {
        if (pc_keys[i] == 0) {
            continue;
        }
        if (printed++ % 16u == 0) {
            printf("%sPROF pc", printed == 1u ? "" : "\n");
            flush_every(&lines, 64);
        }
        printf(" %lx:%x", (unsigned long)pc_keys[i], pc_counts[i]);
    }
    printf("\n");
    port_console_flush();
}

NO_INSTRUMENT void port_profile_end(const char *phase)
{
    const uint32_t saved = interrupts_off();
    enabled = 0;
    const uint64_t elapsed = port_ticks64() - begin_ticks;
    /* The caller is not the main thread, so main_run is up to date. */
    const uint64_t main_ran = main_run - begin_main_run;
    interrupts_restore(saved);
    printf("PROF begin phase=%s ticks_per_second=%lu elapsed=%llu main_cpu=%llu samples=%lu "
           "idle_samples=%lu samples_dropped=%lu stack_errors=%lu functions=%lu "
           "touched_overflow=%lu signature_overflow=%lu root_calls=%lu key_pc_bits=%u "
           "context_thread=%u calibration_calls=%u calibration_total=%lu calibration_inner=%lu\n",
           phase, (unsigned long)port_ticks_per_second(), (unsigned long long)elapsed,
           (unsigned long long)main_ran, (unsigned long)samples, (unsigned long)idle_samples,
           (unsigned long)samples_dropped, (unsigned long)stack_errors, (unsigned long)slots_used,
           (unsigned long)touched_overflow, (unsigned long)signature_overflow,
           (unsigned long)series_count, KEY_PC_BITS, CONTEXT_THREAD, CALIBRATION_CALLS,
           (unsigned long)calibration_total, (unsigned long)calibration_inner);
    print_functions();
    print_root_calls();
    print_samples();
    printf("PROF end phase=%s\n", phase);
    port_console_flush();
}
