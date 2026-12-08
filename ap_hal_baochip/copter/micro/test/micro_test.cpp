// Test of the `-micro` replacements (../micro_math.cpp, port/port_millis.h)
// against ArduPilot's own functions, bit for bit: the originals are the text
// that gen_micro.py cuts out of ArduPilot's sources (micro_reference.inc),
// compiled here. Built for the host (many cases) and for rv32 in QEMU (the
// vehicle's compiler flags and soft-float routines, with the instructions per
// call); run.sh builds and runs both.
//
//   micro_test <random constrain triples per class> <lowpass calls>
//
// Output: one MICRO line per check; exit status 1 on any mismatch.
//
// On the host the originals compute in hardware float, and the low-pass
// coefficient in double where the vehicle's flags make it float. That does
// not weaken the host test: the constrain replacement returns one of its
// arguments or the original's result, and the low-pass replacement only ever
// returns what the original returned for the same bit patterns.

#include <cfloat>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <type_traits>

#include "port_millis.h"

// ---- what the cut-out originals need from ArduPilot ------------------------

using std::isnan;

class AP_Float
{
};

#define AP_INTERNALERROR_ENABLED 1

class AP_InternalError
{
public:
    enum class error_t : uint32_t {
        constraining_nan = (1U << 10),
        invalid_arg_or_result = (1U << 29),
    };
    void error(error_t error, uint16_t line);
};

namespace AP {
AP_InternalError &internalerror();
}

#define INTERNAL_ERROR(error_number) AP::internalerror().error(error_number, __LINE__);

#undef M_PI
#include "micro_reference.inc"

// ---- the replacements and what they need -----------------------------------

typedef void *TaskHandle_t;
extern "C" {
float micro_real_constrain_value_line(float amt, float low, float high, uint32_t line);
float micro_real_calc_lowpass_alpha_dt(float dt, float cutoff_freq);
float micro_constrain_value_line(float amt, float low, float high, uint32_t line);
float micro_calc_lowpass_alpha_dt(float dt, float cutoff_freq);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
int port_in_interrupt(void);
int port_scheduler_running(void);
void micro_test_critical(int enter);
}

namespace {

// Every internal error report since the last reset: how many, and a hash of
// their codes and lines in order.
struct ErrorLog {
    uint32_t count;
    uint32_t hash;
};
ErrorLog errors;
AP_InternalError internal_error;

// The simulated FreeRTOS and port.
int thread_tags[16];
TaskHandle_t current_thread;
int in_interrupt;
int scheduler_running = 1;
int critical_depth;
uint32_t critical_sections;

uint32_t real_lowpass_calls;
bool failed;

struct Rng {
    uint64_t state;
};

// xorshift64* (Vigna).
uint64_t rng_next(Rng &rng)
{
    uint64_t x = rng.state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    rng.state = x;
    return x * 0x2545f4914f6cdd1dull;
}

uint32_t rng_bits(Rng &rng)
{
    return uint32_t(rng_next(rng) >> 32);
}

uint32_t rng_below(Rng &rng, uint32_t limit)
{
    return rng_bits(rng) % limit;
}

uint32_t bits_of(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

float float_of(uint32_t bits)
{
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

uint32_t pack(uint32_t sign, uint32_t exponent, uint32_t fraction)
{
    return (sign << 31) | (exponent << 23) | (fraction & 0x7fffffu);
}

// Zeros, subnormals, the normal range's ends, infinities, quiet and
// signalling NaNs, and values next to powers of two; all with both signs.
const uint32_t EDGE_CAPACITY = 96;
uint32_t edge_values(uint32_t *out)
{
    static const uint32_t specials[] = {
        0x00000000u, 0x00000001u, 0x00000002u, 0x00400000u, 0x007ffffeu, 0x007fffffu, 0x7f800000u,
        0x7f800001u, 0x7fa00000u, 0x7fbfffffu, 0x7fc00000u, 0x7fc00001u, 0x7fffffffu,
    };
    static const uint32_t exponents[] = {1, 2, 126, 127, 128, 254};
    static const uint32_t fractions[] = {0x000000u, 0x000001u, 0x400000u, 0x7fffffu};
    uint32_t count = 0;
    for (uint32_t sign = 0; sign < 2; sign++) {
        for (uint32_t special : specials) {
            out[count++] = special | (sign << 31);
        }
        for (uint32_t exponent : exponents) {
            for (uint32_t fraction : fractions) {
                out[count++] = pack(sign, exponent, fraction);
            }
        }
    }
    return count;
}

uint64_t instructions()
{
#ifdef __riscv
    uint32_t low;
    __asm__ volatile("csrr %0, minstret" : "=r"(low));
    return low;
#else
    return 0;
#endif
}

// Instructions of the original and of the replacement, call and return
// included (rv32 only; the counter's 32 bits are enough for one call).
struct Cost {
    uint64_t original;
    uint64_t replacement;
    uint32_t calls;
};

void print_cost(const Cost &cost)
{
#ifdef __riscv
    const uint32_t calls = cost.calls != 0 ? cost.calls : 1;
    printf(" original_instructions_x10=%" PRIu32 " replacement_instructions_x10=%" PRIu32,
           uint32_t(cost.original * 10 / calls), uint32_t(cost.replacement * 10 / calls));
#else
    (void)cost;
#endif
}

// ---- constrain_value_line<float> -------------------------------------------

struct Tally {
    uint64_t cases;
    uint64_t mismatches;
    Cost cost;
};

// Never inlined, so that both sides are called the same way.
__attribute__((noinline)) float original_constrain(float amt, float low, float high, uint32_t line)
{
    return constrain_value_line<float>(amt, low, high, line);
}

void constrain_check(Tally &tally, uint32_t amt, uint32_t low, uint32_t high, uint32_t line)
{
    errors = {};
    uint64_t start = instructions();
    const uint32_t expected =
        bits_of(original_constrain(float_of(amt), float_of(low), float_of(high), line));
    tally.cost.original += uint32_t(instructions() - start);
    const ErrorLog expected_errors = errors;
    errors = {};
    start = instructions();
    const uint32_t actual =
        bits_of(micro_constrain_value_line(float_of(amt), float_of(low), float_of(high), line));
    tally.cost.replacement += uint32_t(instructions() - start);
    tally.cost.calls++;
    tally.cases++;
    if (actual != expected || errors.count != expected_errors.count ||
        errors.hash != expected_errors.hash) {
        if (tally.mismatches++ == 0) {
            printf("MICRO constrain_first_mismatch amt=0x%08" PRIx32 " low=0x%08" PRIx32
                   " high=0x%08" PRIx32 " original=0x%08" PRIx32 " replacement=0x%08" PRIx32
                   " original_errors=%" PRIu32 " replacement_errors=%" PRIu32 "\n",
                   amt, low, high, expected, actual, expected_errors.count, errors.count);
        }
    }
}

void constrain_report(const char *name, const Tally &tally)
{
    printf("MICRO constrain class=%s cases=%" PRIu64 " mismatches=%" PRIu64, name, tally.cases,
           tally.mismatches);
    print_cost(tally.cost);
    printf("\n");
    failed = failed || tally.mismatches != 0;
}

// A finite value of ordinary size, either sign.
uint32_t typical(Rng &rng)
{
    return pack(rng_bits(rng) & 1, 110 + rng_below(rng, 31), rng_bits(rng));
}

void constrain_tests(uint64_t random_cases)
{
    static uint32_t edges[EDGE_CAPACITY];
    const uint32_t edge_count = edge_values(edges);
    Tally edge = {};
    for (uint32_t i = 0; i < edge_count; i++) {
        for (uint32_t j = 0; j < edge_count; j++) {
            for (uint32_t k = 0; k < edge_count; k++) {
                constrain_check(edge, edges[i], edges[j], edges[k], i * 7 + k);
            }
        }
    }
    constrain_report("edge_triples", edge);

    Rng rng = {0x9e3779b97f4a7c15ull};
    Tally uniform = {};
    for (uint64_t i = 0; i < random_cases; i++) {
        constrain_check(uniform, rng_bits(rng), rng_bits(rng), rng_bits(rng), rng_bits(rng));
    }
    constrain_report("uniform_bits", uniform);

    // The use in the vehicle: finite values, mostly low <= high.
    Tally usual = {};
    for (uint64_t i = 0; i < random_cases; i++) {
        constrain_check(usual, typical(rng), typical(rng) | 0x80000000u,
                        typical(rng) & 0x7fffffffu, rng_bits(rng) & 0xffffu);
    }
    constrain_report("typical", usual);

    // Three values a few units in the last place apart, around any value and
    // around zero, with signs flipped at random: equal values, -0 against +0,
    // limits in the wrong order.
    Tally near = {};
    for (uint64_t i = 0; i < random_cases; i++) {
        const uint32_t base = (rng_bits(rng) & 3) == 0 ? rng_below(rng, 4) : rng_bits(rng);
        uint32_t values[3];
        for (uint32_t &value : values) {
            value = (base + rng_below(rng, 4)) ^ ((rng_bits(rng) & 7) == 0 ? 0x80000000u : 0);
        }
        constrain_check(near, values[0], values[1], values[2], rng_bits(rng));
    }
    constrain_report("near_each_other", near);

    Tally nans = {};
    for (uint64_t i = 0; i < random_cases; i++) {
        uint32_t values[3];
        for (uint32_t &value : values) {
            value = (rng_bits(rng) & 3) == 0 ? pack(rng_bits(rng) & 1, 255, rng_bits(rng) | 1)
                                              : typical(rng);
        }
        constrain_check(nans, values[0], values[1], values[2], rng_bits(rng));
    }
    constrain_report("with_nans", nans);
}

// ---- calc_lowpass_alpha_dt -------------------------------------------------

struct Pair {
    uint32_t dt;
    uint32_t cutoff;
};

struct LowpassTally {
    uint64_t calls;
    uint64_t mismatches;
    Cost cost;
};
LowpassTally lowpass;

const uint32_t POOL_CAPACITY = 40;
Pair pool[POOL_CAPACITY];
uint32_t pool_size;
uint32_t threads_in_use = 1;
Rng lowpass_rng = {0xd1b54a32d192ed03ull};
int preemption_depth;

// What the vehicle passes (a loop time and a cut-off frequency) or, one time
// in four, anything: negative values (the original reports an error for each
// call), zeros, infinities, NaNs.
Pair random_pair(Rng &rng)
{
    static uint32_t edges[EDGE_CAPACITY];
    static uint32_t edge_count;
    if (edge_count == 0) {
        edge_count = edge_values(edges);
    }
    Pair pair;
    if ((rng_bits(rng) & 3) == 0) {
        pair.dt = edges[rng_below(rng, edge_count)];
        pair.cutoff = edges[rng_below(rng, edge_count)];
    } else {
        pair.dt = bits_of(0.0025f) + rng_below(rng, 8);
        pair.cutoff = bits_of(float(1 + rng_below(rng, 100)));
    }
    return pair;
}

__attribute__((noinline)) float original_lowpass(float dt, float cutoff_freq)
{
    return calc_lowpass_alpha_dt(dt, cutoff_freq);
}

void lowpass_check(Pair pair)
{
    const ErrorLog outer_errors = errors;
    errors = {};
    uint64_t start = instructions();
    const uint32_t expected = bits_of(original_lowpass(float_of(pair.dt), float_of(pair.cutoff)));
    const uint32_t original_cost = uint32_t(instructions() - start);
    const ErrorLog expected_errors = errors;
    errors = {};
    const int nested_before = preemption_depth;
    start = instructions();
    const uint32_t actual =
        bits_of(micro_calc_lowpass_alpha_dt(float_of(pair.dt), float_of(pair.cutoff)));
    const uint32_t replacement_cost = uint32_t(instructions() - start);
    // A call that the test "preempted" in the middle has the other
    // thread's instructions in its count.
    if (preemption_depth == nested_before && nested_before == 0) {
        lowpass.cost.original += original_cost;
        lowpass.cost.replacement += replacement_cost;
        lowpass.cost.calls++;
    }
    lowpass.calls++;
    if (actual != expected || errors.count != expected_errors.count ||
        errors.hash != expected_errors.hash) {
        if (lowpass.mismatches++ == 0) {
            printf("MICRO lowpass_first_mismatch dt=0x%08" PRIx32 " cutoff=0x%08" PRIx32
                   " original=0x%08" PRIx32 " replacement=0x%08" PRIx32 " original_errors=%" PRIu32
                   " replacement_errors=%" PRIu32 "\n",
                   pair.dt, pair.cutoff, expected, actual, expected_errors.count, errors.count);
        }
    }
    errors = outer_errors;
}

// Where the replacement calls the original, another thread or an interrupt
// handler may run and call the replacement itself, as the 1 kHz timer thread
// does to the main loop.
void maybe_preempt()
{
    if (preemption_depth != 0 || !scheduler_running || in_interrupt ||
        rng_below(lowpass_rng, 4) != 0) {
        return;
    }
    const TaskHandle_t thread = current_thread;
    const int interrupt = in_interrupt;
    const ErrorLog outer_errors = errors;
    preemption_depth = 1;
    if (rng_below(lowpass_rng, 8) == 0) {
        in_interrupt = 1;
    } else {
        current_thread = &thread_tags[rng_below(lowpass_rng, threads_in_use)];
    }
    const uint32_t calls = 1 + rng_below(lowpass_rng, 3);
    for (uint32_t i = 0; i < calls; i++) {
        lowpass_check(pool[rng_below(lowpass_rng, pool_size)]);
    }
    current_thread = thread;
    in_interrupt = interrupt;
    errors = outer_errors;
    // Keeps the outer call out of the cost figures.
    preemption_depth = 2;
}

void lowpass_tests(uint64_t calls)
{
    Rng &rng = lowpass_rng;
    pool_size = POOL_CAPACITY;
    for (Pair &pair : pool) {
        pair = random_pair(rng);
    }

    // Before the scheduler runs and in an interrupt handler: no cache, no
    // critical section, every call reaches the original.
    current_thread = &thread_tags[0];
    scheduler_running = 0;
    uint32_t before = real_lowpass_calls;
    for (uint32_t i = 0; i < 1000; i++) {
        lowpass_check(pool[i % 4]);
    }
    scheduler_running = 1;
    in_interrupt = 1;
    for (uint32_t i = 0; i < 1000; i++) {
        lowpass_check(pool[i % 4]);
    }
    in_interrupt = 0;
    const bool uncached_ok = real_lowpass_calls - before == 2000 && critical_sections == 0;
    printf("MICRO lowpass class=no_cache_contexts calls=2000 reached_original=%" PRIu32
           " critical_sections=%" PRIu32 " result=%s\n",
           real_lowpass_calls - before, critical_sections, uncached_ok ? "ok" : "FAIL");
    failed = failed || !uncached_ok;

    // Threads taking turns at random, more of them than there are caches in
    // some rounds, each round with its own pool of argument pairs.
    before = real_lowpass_calls;
    const uint64_t counted_before = lowpass.calls;
    for (uint64_t done = 0; done < calls;) {
        threads_in_use = 1 + rng_below(rng, 9);
        pool_size = 1 + rng_below(rng, POOL_CAPACITY);
        for (uint32_t i = 0; i < pool_size; i++) {
            pool[i] = random_pair(rng);
        }
        const uint32_t round = 2000 + rng_below(rng, 4000);
        for (uint32_t i = 0; i < round; i++, done++) {
            if (rng_below(rng, 3) == 0) {
                current_thread = &thread_tags[rng_below(rng, threads_in_use)];
            }
            preemption_depth = 0;
            lowpass_check(rng_below(rng, 16) == 0 ? random_pair(rng)
                                                 : pool[rng_below(rng, pool_size)]);
        }
    }
    const uint64_t replaced_calls = lowpass.calls - counted_before;
    const uint32_t reached = real_lowpass_calls - before;
    printf("MICRO lowpass class=threads_taking_turns calls=%" PRIu64 " mismatches=%" PRIu64
           " reached_original=%" PRIu32 " critical_sections=%" PRIu32 " critical_depth=%d",
           replaced_calls, lowpass.mismatches, reached, critical_sections, critical_depth);
    print_cost(lowpass.cost);
    printf("\n");
    // One critical section per claimed cache at most, and the cache must
    // answer some calls or it tests nothing.
    failed = failed || lowpass.mismatches != 0 || critical_depth != 0 || critical_sections > 6 ||
             reached >= replaced_calls;
}

// ---- port_periods_to_millis ------------------------------------------------

#ifdef __riscv
const uint64_t MILLIS_SWEEP = 2000;
#else
const uint64_t MILLIS_SWEEP = 200000;
#endif

void millis_check(uint64_t whole, uint64_t &cases, uint64_t &mismatches)
{
    const uint64_t actual = port_periods_to_millis(whole);
    // Every microsecond a tick period has.
    for (uint64_t rest = 0; rest < PORT_TICK_US; rest++) {
        cases++;
        mismatches += (whole * PORT_TICK_US + rest) / 1000u != actual;
    }
}

void millis_tests(uint64_t random_cases)
{
    uint64_t cases = 0;
    uint64_t mismatches = 0;
    // From the start, across 2^32 periods (where the 64-bit division takes
    // over) and 2^33, and up to the largest count whose microseconds fit.
    const uint64_t starts[] = {0, (1ull << 32) - MILLIS_SWEEP / 2, (1ull << 33) - MILLIS_SWEEP / 2,
                               UINT64_MAX / PORT_TICK_US - MILLIS_SWEEP};
    for (uint64_t start : starts) {
        for (uint64_t whole = start; whole < start + MILLIS_SWEEP; whole++) {
            millis_check(whole, cases, mismatches);
        }
    }
    Rng rng = {0x2545f4914f6cdd1dull};
    for (uint64_t i = 0; i < random_cases / PORT_TICK_US; i++) {
        millis_check(rng_next(rng) % (UINT64_MAX / PORT_TICK_US), cases, mismatches);
        millis_check(rng_bits(rng), cases, mismatches);
    }
    printf("MICRO millis cases=%" PRIu64 " mismatches=%" PRIu64 "\n", cases, mismatches);
    failed = failed || mismatches != 0;
}

}

void AP_InternalError::error(error_t error, uint16_t line)
{
    errors.count++;
    errors.hash = errors.hash * 31u + (uint32_t(error) ^ line);
}

AP_InternalError &AP::internalerror()
{
    return internal_error;
}

float micro_real_constrain_value_line(float amt, float low, float high, uint32_t line)
{
    return constrain_value_line<float>(amt, low, high, line);
}

float micro_real_calc_lowpass_alpha_dt(float dt, float cutoff_freq)
{
    real_lowpass_calls++;
    maybe_preempt();
    return calc_lowpass_alpha_dt(dt, cutoff_freq);
}

TaskHandle_t xTaskGetCurrentTaskHandle(void)
{
    return current_thread;
}

int port_in_interrupt(void)
{
    return in_interrupt;
}

int port_scheduler_running(void)
{
    return scheduler_running;
}

void micro_test_critical(int enter)
{
    critical_depth += enter ? 1 : -1;
    critical_sections += enter ? 1u : 0u;
}

#ifdef __riscv
extern "C" void bench_platform_init(void);
#endif

int main(int argc, char **argv)
{
#ifdef __riscv
    (void)argc;
    (void)argv;
    bench_platform_init();
    const uint64_t constrain_cases = MICRO_QEMU_CASES;
    const uint64_t lowpass_calls = MICRO_QEMU_CASES;
#else
    if (argc != 3) {
        fprintf(stderr, "usage: %s <random constrain triples per class> <lowpass calls>\n",
                argv[0]);
        return 64;
    }
    const uint64_t constrain_cases = strtoull(argv[1], nullptr, 10);
    const uint64_t lowpass_calls = strtoull(argv[2], nullptr, 10);
#endif
    constrain_tests(constrain_cases);
    lowpass_tests(lowpass_calls);
    millis_tests(constrain_cases);
    printf("MICRO result=%s\n", failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}
