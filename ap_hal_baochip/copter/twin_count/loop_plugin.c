/*
 * QEMU TCG plugin: exact instruction and call counts of the whole image per
 * thread, per top-level function ("region") and per function, plus the call
 * edges between functions, for chosen windows of the simulated flight.
 *
 *   -plugin loop_plugin.dylib,symbols=<file>,tcb=<hex>,switch=<hex>:<hex>,
 *           frame=<hex>,windows=<name>:<first>:<last>[/...],out=<file>
 *
 * symbols  lines "<hex start> <hex size> <flags> ...", sorted by start,
 *          addresses as the twin runs them. Flag 1: executing the start is a
 *          call of the function. Flag 2: the function is a dispatcher.
 * tcb      address of FreeRTOS's pxCurrentTCB
 * switch   address range of the port's trap handler: the running thread is
 *          read from pxCurrentTCB at every block executed in it
 * frame    first instruction of the function that the bench calls once per
 *          frame of the simulated world, starting with frame 0
 * windows  frames <first> (included) to <last> (excluded) are window <name>
 *
 * Regions: each thread is in one region at a time. Code of a dispatcher is
 * that dispatcher's region; the first function entered from a dispatcher is
 * the region until the thread executes dispatcher code again. With
 * AP_Scheduler::run as a dispatcher the regions are its tasks. Interrupt
 * handlers count for the region they interrupt.
 *
 * An edge is counted when a function is entered: caller is the function of
 * the block the thread executed before.
 *
 * Output, all symbols as their line number in the symbol file (from 0; the
 * number of lines stands for "no symbol"):
 *   T <thread> <hex tcb> <name>
 *   W <window> <name> <first> <last>
 *   I <window> <thread> <region> <symbol> <instructions> <calls>
 *   E <window> <thread> <region> <caller> <callee> <calls>
 *
 * One vCPU only.
 */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <qemu-plugin.h>

/* GLib's byte array, which qemu_plugin_read_memory_vaddr() fills; the shim
 * <glib.h> only names the type. QEMU itself brings GLib. */
struct _GByteArray {
    uint8_t *data;
    unsigned int len;
};
GByteArray *g_byte_array_new(void);

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

#define MAX_WINDOWS 8
#define MAX_THREADS 32
#define MAX_CONTEXTS 4096
#define EDGE_SLOTS (1u << 22)
#define SYMBOL_BITS 20
#define SYMBOL_MASK ((1u << SYMBOL_BITS) - 1)
/* Offset of pcTaskName in FreeRTOS's TCB_t on a 32-bit port without MPU:
 * pxTopOfStack, two ListItem_t of 20 bytes, uxPriority, pxStack. */
#define TCB_NAME_OFFSET 52
#define TCB_NAME_BYTES 12

#define FLAG_ENTRY 1u
#define FLAG_DISPATCHER 2u
#define FLAG_SWITCH 4u
#define FLAG_FRAME 8u
#define FLAG_BITS 4
#define COUNT_BITS 12

struct symbol {
    uint64_t start;
    uint64_t size;
    unsigned int flags;
};

struct window {
    char name[32];
    uint64_t first;
    uint64_t last;
};

struct context {
    uint32_t thread;
    uint32_t region;
    uint64_t *instructions[MAX_WINDOWS];
    uint64_t *calls[MAX_WINDOWS];
};

struct thread {
    uint32_t tcb;
    char name[TCB_NAME_BYTES + 1];
    uint32_t region;
    int dispatching;
    uint32_t last_symbol;
    uint32_t context;
};

struct edge {
    uint64_t key;
    uint64_t calls;
};

static struct symbol *symbols;
static size_t symbol_count;
static struct window windows[MAX_WINDOWS];
static size_t window_count;
static struct context contexts[MAX_CONTEXTS];
static size_t context_count;
static struct thread threads[MAX_THREADS];
static size_t thread_count;
static struct edge *edges;
static size_t edge_count;

static uint64_t tcb_address;
static uint64_t switch_start;
static uint64_t switch_end;
static uint64_t frame_address;
static char out_path[512];
static GByteArray *bytes;

static uint64_t frames;
/* Index of the window the flight is in; window_count outside all. */
static size_t window_now;
static struct thread *thread_now;
/* Counters of the running thread's context in window_now; NULL outside. */
static uint64_t *instructions_now;
static uint64_t *calls_now;
static int failed;

static void fail(const char *what)
{
    if (!failed) {
        fprintf(stderr, "loop_plugin: %s; counting stopped\n", what);
    }
    failed = 1;
    instructions_now = NULL;
    calls_now = NULL;
}

/* Index of the symbol that holds `address`; symbol_count if none does. */
static size_t symbol_of(uint64_t address)
{
    size_t low = 0;
    size_t high = symbol_count;
    while (low < high) {
        const size_t middle = (low + high) / 2;
        if (symbols[middle].start <= address) {
            low = middle + 1;
        } else {
            high = middle;
        }
    }
    if (low == 0 || address >= symbols[low - 1].start + symbols[low - 1].size) {
        return symbol_count;
    }
    return low - 1;
}

static uint32_t context_of(uint32_t thread, uint32_t region)
{
    for (size_t i = 0; i < context_count; i++) {
        if (contexts[i].thread == thread && contexts[i].region == region) {
            return (uint32_t)i;
        }
    }
    if (context_count == MAX_CONTEXTS) {
        fail("more contexts than MAX_CONTEXTS");
        return 0;
    }
    contexts[context_count].thread = thread;
    contexts[context_count].region = region;
    return (uint32_t)context_count++;
}

/* After any change of window, thread or region. */
static void refresh(void)
{
    instructions_now = NULL;
    calls_now = NULL;
    if (failed) {
        return;
    }
    struct thread *thread = thread_now;
    thread->context = context_of((uint32_t)(thread - threads), thread->region);
    if (window_now == window_count || failed) {
        return;
    }
    struct context *context = &contexts[thread->context];
    if (context->instructions[window_now] == NULL) {
        context->instructions[window_now] = calloc(symbol_count + 1, sizeof(uint64_t));
        context->calls[window_now] = calloc(symbol_count + 1, sizeof(uint64_t));
        if (context->calls[window_now] == NULL) {
            fail("out of memory");
            return;
        }
    }
    instructions_now = context->instructions[window_now];
    calls_now = context->calls[window_now];
}

static struct thread *new_thread(uint32_t tcb)
{
    struct thread *thread = &threads[thread_count++];
    thread->tcb = tcb;
    thread->region = (uint32_t)symbol_count;
    thread->dispatching = 1;
    thread->last_symbol = (uint32_t)symbol_count;
    snprintf(thread->name, sizeof(thread->name), "?");
    if (tcb != 0 && qemu_plugin_read_memory_vaddr(tcb + TCB_NAME_OFFSET, bytes, TCB_NAME_BYTES)) {
        size_t length = 0;
        while (length < TCB_NAME_BYTES && bytes->data[length] > ' ' && bytes->data[length] < 127) {
            thread->name[length] = (char)bytes->data[length];
            length++;
        }
        if (length > 0) {
            thread->name[length] = '\0';
        }
    }
    return thread;
}

static void read_thread(void)
{
    if (!qemu_plugin_read_memory_vaddr(tcb_address, bytes, 4)) {
        return;
    }
    uint32_t tcb;
    memcpy(&tcb, bytes->data, sizeof(tcb));
    if (tcb == thread_now->tcb || tcb == 0) {
        return;
    }
    struct thread *thread = NULL;
    for (size_t i = 0; i < thread_count; i++) {
        if (threads[i].tcb == tcb) {
            thread = &threads[i];
        }
    }
    if (thread == NULL) {
        if (thread_count == MAX_THREADS) {
            fail("more threads than MAX_THREADS");
            return;
        }
        thread = new_thread(tcb);
    }
    thread_now = thread;
    refresh();
}

static void frame_begun(void)
{
    const uint64_t frame = frames++;
    size_t now = window_count;
    for (size_t i = 0; i < window_count; i++) {
        if (frame >= windows[i].first && frame < windows[i].last) {
            now = i;
        }
    }
    if (now != window_now) {
        window_now = now;
        refresh();
    }
}

static void edge_counted(uint32_t caller, uint32_t callee)
{
    const uint64_t key = ((uint64_t)window_now << 60) | ((uint64_t)thread_now->context << 40) |
                         ((uint64_t)caller << SYMBOL_BITS) | callee;
    size_t slot = (size_t)((key * 0x9e3779b97f4a7c15ull) >> 42) & (EDGE_SLOTS - 1);
    while (edges[slot].calls != 0 && edges[slot].key != key) {
        slot = (slot + 1) & (EDGE_SLOTS - 1);
    }
    if (edges[slot].calls == 0) {
        if (edge_count >= EDGE_SLOTS / 4 * 3) {
            fail("edge table full");
            return;
        }
        edge_count++;
        edges[slot].key = key;
    }
    edges[slot].calls++;
}

/* data: symbol index, flags, instructions of the block. */
static void block_executed(unsigned int cpu, void *data)
{
    (void)cpu;
    const uintptr_t packed = (uintptr_t)data;
    const uint32_t symbol = (uint32_t)(packed >> (FLAG_BITS + COUNT_BITS));
    const unsigned int flags = (packed >> COUNT_BITS) & ((1u << FLAG_BITS) - 1);
    if (flags & (FLAG_SWITCH | FLAG_FRAME)) {
        if (flags & FLAG_SWITCH) {
            read_thread();
        }
        if (flags & FLAG_FRAME) {
            frame_begun();
        }
    }
    struct thread *thread = thread_now;
    if (flags & FLAG_DISPATCHER) {
        if (!thread->dispatching || thread->region != symbol) {
            thread->region = symbol;
            thread->dispatching = 1;
            refresh();
        }
    } else if (thread->dispatching && (flags & FLAG_ENTRY)) {
        thread->region = symbol;
        thread->dispatching = 0;
        refresh();
    }
    if (instructions_now != NULL) {
        instructions_now[symbol] += packed & ((1u << COUNT_BITS) - 1);
        if (flags & FLAG_ENTRY) {
            calls_now[symbol]++;
            edge_counted(thread->last_symbol, symbol);
        }
    }
    thread->last_symbol = symbol;
}

static void block_translated(qemu_plugin_id_t id, struct qemu_plugin_tb *tb)
{
    (void)id;
    const uint64_t start = qemu_plugin_tb_vaddr(tb);
    const size_t instructions = qemu_plugin_tb_n_insns(tb);
    const size_t symbol = symbol_of(start);
    unsigned int flags = 0;
    if (symbol != symbol_count) {
        flags |= symbols[symbol].flags & FLAG_DISPATCHER;
        if ((symbols[symbol].flags & FLAG_ENTRY) && symbols[symbol].start == start) {
            flags |= FLAG_ENTRY;
        }
    }
    if (start >= switch_start && start < switch_end) {
        flags |= FLAG_SWITCH;
    }
    if (start == frame_address) {
        flags |= FLAG_FRAME;
    }
    if (instructions >= (1u << COUNT_BITS)) {
        fail("block longer than the counter holds");
    }
    qemu_plugin_register_vcpu_tb_exec_cb(
        tb, block_executed, QEMU_PLUGIN_CB_NO_REGS,
        (void *)(uintptr_t)(((uint64_t)symbol << (FLAG_BITS + COUNT_BITS)) |
                            ((uint64_t)flags << COUNT_BITS) | instructions));
}

static void finished(qemu_plugin_id_t id, void *data)
{
    (void)id;
    (void)data;
    FILE *out = fopen(out_path, "w");
    if (out == NULL) {
        perror(out_path);
        return;
    }
    fprintf(out, "# frames %" PRIu64 " symbols %zu failed %d\n", frames, symbol_count, failed);
    for (size_t t = 0; t < thread_count; t++) {
        fprintf(out, "T %zu %x %s\n", t, threads[t].tcb, threads[t].name);
    }
    for (size_t w = 0; w < window_count; w++) {
        fprintf(out, "W %zu %s %" PRIu64 " %" PRIu64 "\n", w, windows[w].name, windows[w].first,
                windows[w].last);
    }
    for (size_t c = 0; c < context_count; c++) {
        const struct context *context = &contexts[c];
        for (size_t w = 0; w < window_count; w++) {
            if (context->instructions[w] == NULL) {
                continue;
            }
            for (size_t i = 0; i <= symbol_count; i++) {
                if (context->instructions[w][i] != 0 || context->calls[w][i] != 0) {
                    fprintf(out, "I %zu %u %u %zu %" PRIu64 " %" PRIu64 "\n", w, context->thread,
                            context->region, i, context->instructions[w][i],
                            context->calls[w][i]);
                }
            }
        }
    }
    for (size_t slot = 0; slot < EDGE_SLOTS; slot++) {
        if (edges[slot].calls == 0) {
            continue;
        }
        const uint64_t key = edges[slot].key;
        const struct context *context = &contexts[(key >> 40) & 0xfffffu];
        fprintf(out, "E %u %u %u %u %u %" PRIu64 "\n", (unsigned int)(key >> 60), context->thread,
                context->region, (unsigned int)((key >> SYMBOL_BITS) & SYMBOL_MASK),
                (unsigned int)(key & SYMBOL_MASK), edges[slot].calls);
    }
    fclose(out);
}

static int read_symbols(const char *path)
{
    FILE *in = fopen(path, "r");
    if (in == NULL) {
        perror(path);
        return -1;
    }
    size_t capacity = 0;
    char line[1024];
    while (fgets(line, sizeof(line), in) != NULL) {
        if (symbol_count == capacity) {
            capacity = capacity == 0 ? 16384 : capacity * 2;
            symbols = realloc(symbols, capacity * sizeof(*symbols));
        }
        struct symbol *symbol = &symbols[symbol_count];
        if (sscanf(line, "%" SCNx64 " %" SCNx64 " %u", &symbol->start, &symbol->size,
                   &symbol->flags) != 3) {
            fprintf(stderr, "loop_plugin: bad symbol line: %s", line);
            fclose(in);
            return -1;
        }
        symbol_count++;
    }
    fclose(in);
    return symbol_count < SYMBOL_MASK ? 0 : -1;
}

static int read_windows(char *text)
{
    for (char *item = strtok(text, "/"); item != NULL; item = strtok(NULL, "/")) {
        if (window_count == MAX_WINDOWS) {
            return -1;
        }
        struct window *window = &windows[window_count];
        if (sscanf(item, "%31[^:]:%" SCNu64 ":%" SCNu64, window->name, &window->first,
                   &window->last) != 3) {
            return -1;
        }
        window_count++;
    }
    return 0;
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id, const qemu_info_t *info, int argc,
                                           char **argv)
{
    (void)info;
    for (int i = 0; i < argc; i++) {
        char *value = strchr(argv[i], '=');
        if (value == NULL) {
            return -1;
        }
        *value++ = '\0';
        if (strcmp(argv[i], "symbols") == 0) {
            if (read_symbols(value) != 0) {
                return -1;
            }
        } else if (strcmp(argv[i], "tcb") == 0) {
            tcb_address = strtoull(value, NULL, 16);
        } else if (strcmp(argv[i], "switch") == 0) {
            if (sscanf(value, "%" SCNx64 ":%" SCNx64, &switch_start, &switch_end) != 2) {
                return -1;
            }
        } else if (strcmp(argv[i], "frame") == 0) {
            frame_address = strtoull(value, NULL, 16);
        } else if (strcmp(argv[i], "windows") == 0) {
            if (read_windows(value) != 0) {
                return -1;
            }
        } else if (strcmp(argv[i], "out") == 0) {
            snprintf(out_path, sizeof(out_path), "%s", value);
        } else {
            fprintf(stderr, "loop_plugin: unknown argument %s\n", argv[i]);
            return -1;
        }
    }
    if (symbol_count == 0 || tcb_address == 0 || switch_end == 0 || frame_address == 0 ||
        window_count == 0 || out_path[0] == '\0') {
        fprintf(stderr, "loop_plugin: symbols, tcb, switch, frame, windows and out are required\n");
        return -1;
    }
    edges = calloc(EDGE_SLOTS, sizeof(*edges));
    bytes = g_byte_array_new();
    if (edges == NULL || bytes == NULL) {
        return -1;
    }
    window_now = window_count;
    /* What runs before the scheduler's first thread. */
    thread_now = new_thread(0);
    snprintf(thread_now->name, sizeof(thread_now->name), "(boot)");
    refresh();
    qemu_plugin_register_vcpu_tb_trans_cb(id, block_translated);
    qemu_plugin_register_atexit_cb(id, finished, NULL);
    return 0;
}
