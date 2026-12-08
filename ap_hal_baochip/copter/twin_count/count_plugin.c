/*
 * QEMU TCG plugin: exact instruction and call counts per function while the
 * twin is inside one root function, for chosen windows of root calls.
 *
 *   -plugin count_plugin.dylib,symbols=<file>,root=<hex>,stop=<hex>,
 *           suspend=<hex>[/<hex>...],resume=<hex>[/<hex>...],
 *           windows=<name>:<first>:<last>[/<name>:<first>:<last>...],out=<file>
 *
 * symbols  lines "<hex start> <hex size> <entry: 0|1> <name>", sorted by
 *          start, addresses as the twin runs them; entry 1 marks an address
 *          whose execution is a call of the function
 * root     first instruction of the root function: counting is on from here
 * stop     first instruction of the function that runs after the root has
 *          returned (the next scheduler task): counting is off from here
 * suspend  first instructions of functions with which a thread that
 *          preempts the root begins its work: nothing counts from here ...
 * resume   ... until one of these functions is entered (the call with which
 *          that thread ends its work)
 * windows  root calls <first> to <last> (counted from 1 over the whole run)
 *          belong to window <name>
 *
 * Interrupt handlers and the thread switches around a preemption count for
 * the root. One vCPU only.
 */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <qemu-plugin.h>

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

#define MAX_WINDOWS 8
#define MAX_TOGGLES 8
#define NAME_BYTES 200

struct symbol {
    uint64_t start;
    uint64_t size;
    int entry;
    char name[NAME_BYTES];
};

struct window {
    char name[32];
    uint64_t first;
    uint64_t last;
    uint64_t root_calls;
    uint64_t *instructions;
    uint64_t *calls;
};

static struct symbol *symbols;
static size_t symbol_count;
static struct window windows[MAX_WINDOWS];
static size_t window_count;
static uint64_t root_address;
static uint64_t stop_address;
static char out_path[512];

static uint64_t suspend_addresses[MAX_TOGGLES];
static size_t suspend_count;
static uint64_t resume_addresses[MAX_TOGGLES];
static size_t resume_count;

static uint64_t root_calls;
/* The window of the root call that is running; NULL outside the root. */
static struct window *in_root;
/* in_root, or NULL while another thread has preempted the root. */
static struct window *active;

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

static void root_entered(unsigned int cpu, void *data)
{
    (void)cpu;
    (void)data;
    root_calls++;
    in_root = NULL;
    for (size_t i = 0; i < window_count; i++) {
        if (root_calls >= windows[i].first && root_calls <= windows[i].last) {
            in_root = &windows[i];
            in_root->root_calls++;
        }
    }
    active = in_root;
}

static void root_left(unsigned int cpu, void *data)
{
    (void)cpu;
    (void)data;
    in_root = NULL;
    active = NULL;
}

static void suspended(unsigned int cpu, void *data)
{
    (void)cpu;
    (void)data;
    active = NULL;
}

static void resumed(unsigned int cpu, void *data)
{
    (void)cpu;
    (void)data;
    active = in_root;
}

static int listed(const uint64_t *addresses, size_t count, uint64_t address)
{
    for (size_t i = 0; i < count; i++) {
        if (addresses[i] == address) {
            return 1;
        }
    }
    return 0;
}

/* data: symbol index << 16 | instructions of the block. */
static void block_executed(unsigned int cpu, void *data)
{
    (void)cpu;
    if (active != NULL) {
        const uintptr_t packed = (uintptr_t)data;
        active->instructions[packed >> 16] += packed & 0xffffu;
    }
}

static void function_entered(unsigned int cpu, void *data)
{
    (void)cpu;
    if (active != NULL) {
        active->calls[(uintptr_t)data]++;
    }
}

static void block_translated(qemu_plugin_id_t id, struct qemu_plugin_tb *tb)
{
    (void)id;
    const uint64_t start = qemu_plugin_tb_vaddr(tb);
    const size_t instructions = qemu_plugin_tb_n_insns(tb);
    /* The toggles are registered before the count, so the root's first
     * block counts and the stop function's does not. */
    if (start == root_address) {
        qemu_plugin_register_vcpu_tb_exec_cb(tb, root_entered, QEMU_PLUGIN_CB_NO_REGS, NULL);
    }
    if (start == stop_address) {
        qemu_plugin_register_vcpu_tb_exec_cb(tb, root_left, QEMU_PLUGIN_CB_NO_REGS, NULL);
    }
    if (listed(suspend_addresses, suspend_count, start)) {
        qemu_plugin_register_vcpu_tb_exec_cb(tb, suspended, QEMU_PLUGIN_CB_NO_REGS, NULL);
    }
    if (listed(resume_addresses, resume_count, start)) {
        qemu_plugin_register_vcpu_tb_exec_cb(tb, resumed, QEMU_PLUGIN_CB_NO_REGS, NULL);
    }
    const size_t symbol = symbol_of(start);
    qemu_plugin_register_vcpu_tb_exec_cb(
        tb, block_executed, QEMU_PLUGIN_CB_NO_REGS,
        (void *)(uintptr_t)(((uint64_t)symbol << 16) | (instructions & 0xffffu)));
    if (symbol != symbol_count && symbols[symbol].entry && symbols[symbol].start == start) {
        qemu_plugin_register_vcpu_tb_exec_cb(tb, function_entered, QEMU_PLUGIN_CB_NO_REGS,
                                             (void *)(uintptr_t)symbol);
    }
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
    fprintf(out, "# root calls in the whole run: %" PRIu64 "\n", root_calls);
    for (size_t w = 0; w < window_count; w++) {
        const struct window *window = &windows[w];
        fprintf(out, "window %s root_calls %" PRIu64 "\n", window->name, window->root_calls);
        for (size_t i = 0; i <= symbol_count; i++) {
            if (window->instructions[i] != 0 || window->calls[i] != 0) {
                fprintf(out, "%" PRIu64 " %" PRIu64 " %s\n", window->instructions[i],
                        window->calls[i], i == symbol_count ? "(no symbol)" : symbols[i].name);
            }
        }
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
    char line[512];
    while (fgets(line, sizeof(line), in) != NULL) {
        if (symbol_count == capacity) {
            capacity = capacity == 0 ? 16384 : capacity * 2;
            symbols = realloc(symbols, capacity * sizeof(*symbols));
        }
        struct symbol *symbol = &symbols[symbol_count];
        int name_at = 0;
        if (sscanf(line, "%" SCNx64 " %" SCNx64 " %d %n", &symbol->start, &symbol->size,
                   &symbol->entry, &name_at) != 3) {
            continue;
        }
        line[strcspn(line, "\n")] = '\0';
        snprintf(symbol->name, sizeof(symbol->name), "%s", line + name_at);
        symbol_count++;
    }
    fclose(in);
    return 0;
}

static size_t read_addresses(char *text, uint64_t *addresses)
{
    size_t count = 0;
    for (char *item = strtok(text, "/"); item != NULL && count < MAX_TOGGLES;
         item = strtok(NULL, "/")) {
        addresses[count++] = strtoull(item, NULL, 16);
    }
    return count;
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
        } else if (strcmp(argv[i], "root") == 0) {
            root_address = strtoull(value, NULL, 16);
        } else if (strcmp(argv[i], "stop") == 0) {
            stop_address = strtoull(value, NULL, 16);
        } else if (strcmp(argv[i], "suspend") == 0) {
            suspend_count = read_addresses(value, suspend_addresses);
        } else if (strcmp(argv[i], "resume") == 0) {
            resume_count = read_addresses(value, resume_addresses);
        } else if (strcmp(argv[i], "windows") == 0) {
            if (read_windows(value) != 0) {
                return -1;
            }
        } else if (strcmp(argv[i], "out") == 0) {
            snprintf(out_path, sizeof(out_path), "%s", value);
        } else {
            fprintf(stderr, "count_plugin: unknown argument %s\n", argv[i]);
            return -1;
        }
    }
    if (symbol_count == 0 || root_address == 0 || stop_address == 0 || out_path[0] == '\0') {
        fprintf(stderr, "count_plugin: symbols, root, stop and out are required\n");
        return -1;
    }
    for (size_t w = 0; w < window_count; w++) {
        windows[w].instructions = calloc(symbol_count + 1, sizeof(uint64_t));
        windows[w].calls = calloc(symbol_count + 1, sizeof(uint64_t));
    }
    qemu_plugin_register_vcpu_tb_trans_cb(id, block_translated);
    qemu_plugin_register_atexit_cb(id, finished, NULL);
    return 0;
}
