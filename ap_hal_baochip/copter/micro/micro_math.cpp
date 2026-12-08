// The `-micro` option's replacements for two AP_Math functions that the main
// loop calls about 120 times per loop. build.sh links them with
// --wrap=<mangled name>: calls from other objects come here, and
// ArduPilot's own definition stays in the image under __real_<name>, where
// the cases that need its arithmetic or its error report still go. Results
// are bit for bit those of ArduPilot's functions (test/run.sh).
//
//   constrain_value_line<float>   what constrain_float() expands to
//   calc_lowpass_alpha_dt         the filter coefficient of the PIDs and
//                                 low-pass filters

#include <stdint.h>
#include <string.h>

#ifdef MICRO_HOST_TEST
// The test supplies the originals and plays FreeRTOS and the port.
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
#define taskENTER_CRITICAL() micro_test_critical(1)
#define taskEXIT_CRITICAL() micro_test_critical(0)
#else
#include "FreeRTOS.h"
#include "task.h"

#include "baochip_port.h"

extern "C" {
float micro_real_constrain_value_line(float amt, float low, float high, uint32_t line) __asm__(
    "__real__Z20constrain_value_lineIfET_S0_S0_S0_m");
float micro_real_calc_lowpass_alpha_dt(float dt, float cutoff_freq) __asm__(
    "__real__Z21calc_lowpass_alpha_dtff");
float micro_constrain_value_line(float amt, float low, float high, uint32_t line) __asm__(
    "__wrap__Z20constrain_value_lineIfET_S0_S0_S0_m");
float micro_calc_lowpass_alpha_dt(float dt, float cutoff_freq) __asm__(
    "__wrap__Z21calc_lowpass_alpha_dtff");
}
#endif

namespace {

const uint32_t SIGN = 0x80000000u;

inline uint32_t bits_of(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

inline bool is_nan(uint32_t bits)
{
    return (bits << 1) > 0xFF000000u;
}

// An integer that orders like the float it comes from, for everything that
// is not a NaN: -0 and +0 both give 0, as they compare equal.
inline int32_t ordered(uint32_t bits)
{
    return (bits & SIGN) != 0 ? int32_t(SIGN - bits) : int32_t(bits);
}

// ---- calc_lowpass_alpha_dt ------------------------------------------------
//
// The function is pure for arguments without a sign bit (with one it may
// report an internal error, so those calls always go to the original): the
// result for a pair of bit patterns is remembered and returned for the same
// pair.
//
// Several threads call it (the main loop, the 1 kHz timer thread that
// preempts it, the rate thread). Each thread gets a cache of its own, found
// by its FreeRTOS handle, so no cache is ever read or written by two
// contexts and a thread switch in the middle of a look-up or an update
// cannot show another thread a half-written entry. A thread only finds a
// cache whose `owner` is its own handle, and only that thread ever stores
// that value; claiming a free cache is the one step that two threads could
// do at once, and it is a critical section (once per thread). Interrupt
// handlers and the time before the scheduler runs use no cache. A thread
// that ends leaves its cache claimed; a later thread that FreeRTOS gives
// the same handle inherits it, which is as exclusive.

const uint32_t CACHE_THREADS = 6;
// The main loop uses about eight pairs per loop, and on the board its `dt`
// (the measured loop time) differs from loop to loop: one loop's pairs must
// fit beside each other.
const uint32_t CACHE_ENTRIES = 12;

struct Entry {
    uint32_t dt;
    uint32_t cutoff;
    float alpha;
};

struct ThreadCache {
    TaskHandle_t owner;
    uint32_t used;
    uint32_t next;
    Entry entries[CACHE_ENTRIES];
};

ThreadCache caches[CACHE_THREADS];

__attribute__((noinline)) ThreadCache *claim_cache(TaskHandle_t self)
{
    // Before the scheduler runs, the end of a FreeRTOS critical section
    // leaves interrupts off.
    if (self == nullptr || !port_scheduler_running()) {
        return nullptr;
    }
    // A thread that finds every cache taken stays without one, and must not
    // pay for a critical section in each of its calls: look first.
    bool any_free = false;
    for (const ThreadCache &cache : caches) {
        any_free = any_free || cache.owner == nullptr;
    }
    if (!any_free) {
        return nullptr;
    }
    ThreadCache *claimed = nullptr;
    taskENTER_CRITICAL();
    for (ThreadCache &cache : caches) {
        if (cache.owner == nullptr) {
            cache.owner = self;
            claimed = &cache;
            break;
        }
    }
    taskEXIT_CRITICAL();
    return claimed;
}

inline ThreadCache *own_cache()
{
    if (port_in_interrupt()) {
        return nullptr;
    }
    const TaskHandle_t self = xTaskGetCurrentTaskHandle();
    if (self != nullptr) {
        for (ThreadCache &cache : caches) {
            if (cache.owner == self) {
                return &cache;
            }
        }
    }
    return claim_cache(self);
}

}

// ArduPilot's function returns (low + high) / 2 with an internal error for a
// NaN `amt`, and otherwise the result of two float comparisons, which are
// false whenever a limit is a NaN. Without any NaN the comparisons are
// those of the ordered integers, and the value returned is one of the
// arguments, unchanged; every call with a NaN goes to the original.
float micro_constrain_value_line(float amt, float low, float high, uint32_t line)
{
    const uint32_t amt_bits = bits_of(amt);
    const uint32_t low_bits = bits_of(low);
    const uint32_t high_bits = bits_of(high);
    if (is_nan(amt_bits) || is_nan(low_bits) || is_nan(high_bits)) {
        return micro_real_constrain_value_line(amt, low, high, line);
    }
    const int32_t value = ordered(amt_bits);
    if (value < ordered(low_bits)) {
        return low;
    }
    if (value > ordered(high_bits)) {
        return high;
    }
    return amt;
}

float micro_calc_lowpass_alpha_dt(float dt, float cutoff_freq)
{
    const uint32_t dt_bits = bits_of(dt);
    const uint32_t cutoff_bits = bits_of(cutoff_freq);
    if (((dt_bits | cutoff_bits) & SIGN) != 0) {
        return micro_real_calc_lowpass_alpha_dt(dt, cutoff_freq);
    }
    ThreadCache *cache = own_cache();
    if (cache == nullptr) {
        return micro_real_calc_lowpass_alpha_dt(dt, cutoff_freq);
    }
    for (uint32_t i = 0; i < cache->used; i++) {
        const Entry &entry = cache->entries[i];
        if (entry.cutoff == cutoff_bits && entry.dt == dt_bits) {
            return entry.alpha;
        }
    }
    const float alpha = micro_real_calc_lowpass_alpha_dt(dt, cutoff_freq);
    // The oldest entry gives way.
    Entry &entry = cache->entries[cache->next];
    entry.dt = dt_bits;
    entry.cutoff = cutoff_bits;
    entry.alpha = alpha;
    cache->next = cache->next + 1 < CACHE_ENTRIES ? cache->next + 1 : 0;
    if (cache->used < CACHE_ENTRIES) {
        cache->used++;
    }
    return alpha;
}
