/*
 * FreeRTOS on a Baochip-1x: how long from a timer interrupt until a
 * high-priority task runs, while lower-priority tasks compute?
 *
 * The pattern is the one an ArduCopter port needs: a timer (or IMU) interrupt
 * wakes the rate thread, the main loop runs below it, and the EKF runs below
 * both and needs up to 6.5 ms for one update.
 *
 * Tasks, highest priority first:
 *   controller  sequences the runs and prints; blocked while a run records
 *   high        woken by every timer interrupt; records how late it starts
 *   medium      woken every 2.5 ms, computes for about 0.5 ms (main loop)
 *   low / ekf   a soft-float loop, or ArduPilot's EKF3 flying its scenario
 *
 * The blob runs as an fcbench blob (../blob): it takes over the trap vector
 * while FreeRTOS runs and hands it back to print and to exit. Hardware access
 * goes through struct fc_rt_host, so the same machine code runs in QEMU.
 *
 * Output, all times in the host's timer ticks:
 *   RTBENCH quiet|yield|pi ...            kernel costs without interrupts
 *   RTBENCH run id=<n> ...                one latency run
 *   RTBENCH isr|wake|handoff id=<n> ...   expiry to handler, expiry to the
 *                                         high task, handler to the high task
 *   RTBENCH body|mwake id=<n> ...         handler duration, medium task start
 *   RTBENCH mem ...                       stacks and heap
 */

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include "rt_host.h"

#define KERNEL_TICK_HZ configTICK_RATE_HZ
#define MEDIUM_PERIOD_US 2500u
#define MEDIUM_WORK_DIVISOR 2000u /* work for 1/2000 s = 0.5 ms */
#define WARMUP_SAMPLES 16u
#define YIELD_ROUNDS 20000u
#define CALIBRATION_CHUNKS 4000u
#define PI_WORK_CHUNKS 200u

/* Histogram of a latency: bins of 8 ticks, the last one collects the rest. */
#define BIN_SHIFT 3
#define BINS 2048u

enum priority {
    PRIORITY_LOW = 1,
    PRIORITY_MEDIUM = 2,
    PRIORITY_HIGH = 3,
    PRIORITY_CONTROLLER = 4,
};

struct dist {
    uint32_t n;
    uint32_t min;
    uint32_t max;
    uint64_t sum;
    uint32_t hist[BINS];
};

struct range {
    uint32_t n;
    uint32_t min;
    uint32_t max;
    uint64_t sum;
};

struct task {
    const char *name;
    TaskHandle_t handle;
    StaticTask_t tcb;
    StackType_t *stack;
    uint32_t stack_words;
};

struct run_plan {
    uint32_t rate_hz;
    const char *load;
    int low;
    int medium;
    int ekf;
    uint32_t ekf_passes;
};

extern void freertos_risc_v_trap_handler(void);
__attribute__((noreturn)) void blob_exit(int code);
int platform_blob_main(const struct fc_host *host);
void *_sbrk(ptrdiff_t increment);
/* ArduPilot's EKF3 flown through the whole simulated flight (benches/ardupilot/ekf3). */
void bench_main(void);
extern char __heap_start[];

static const struct fc_rt_host *rt;
static struct fc_host shim;
static uint32_t host_mtvec;
static volatile int rtos_owns_traps;
static volatile int timer_is_periodic;
static uint32_t fake_clock;

#define STACK(name, words) static StackType_t name##_stack[words]
STACK(controller, 2048);
STACK(high, 1024);
STACK(medium, 1024);
STACK(low, 1024);
STACK(ekf, 16384);
STACK(ping, 512);
STACK(pong, 512);
STACK(pi_low, 512);
STACK(pi_mid, 512);
STACK(pi_high, 512);

#define TASK(name) {#name, NULL, {0}, name##_stack, sizeof(name##_stack) / sizeof(StackType_t)}
static struct task controller_task = TASK(controller);
static struct task high_task = TASK(high);
static struct task medium_task = TASK(medium);
static struct task low_task = TASK(low);
static struct task ekf_task = TASK(ekf);
static struct task ping_task = TASK(ping);
static struct task pong_task = TASK(pong);
static struct task pi_low_task = TASK(pi_low);
static struct task pi_mid_task = TASK(pi_mid);
static struct task pi_high_task = TASK(pi_high);

/* One latency run. Written by the controller while the timer is stopped. */
static struct dist isr_dist;
static struct dist wake_dist;
static struct dist handoff_dist;
static struct range body_tick;
static struct range body_plain;
static struct range medium_wake;
static volatile int run_active;
static volatile int medium_enabled;
static volatile uint32_t isr_count;
static volatile uint32_t last_isr_since;
static volatile uint32_t overruns;
static volatile uint32_t warmup;
static volatile uint32_t samples;
static volatile uint32_t low_chunks;
static volatile uint32_t medium_jobs;
static volatile uint32_t ekf_passes_done;
static uint32_t target_samples;
static uint32_t required_ekf_passes;
static uint32_t irqs_per_kernel_tick;
static uint32_t kernel_tick_phase;
static uint32_t period_us;
static uint32_t medium_phase_us;
static uint32_t medium_chunks;

/* Kernel costs measured without interrupts. */
static uint32_t chunk_total_ticks;
static uint32_t yield_ticks;
static SemaphoreHandle_t pi_lock;
static char pi_order[3];
static uint32_t pi_order_length;
static uint32_t pi_low_priority_while_held;
static uint32_t pi_high_blocked_ticks;

/* ---- traps: FreeRTOS or the host ---------------------------------------- */

static inline void interrupts_off(void)
{
    __asm__ volatile("csrci mstatus, 8");
}

static inline void interrupts_on(void)
{
    __asm__ volatile("csrsi mstatus, 8");
}

/* Leaves interrupts off. period_ticks as for fc_rt_host.timer_start(). */
static void traps_to_rtos(uint32_t period_ticks)
{
    interrupts_off();
    if (!rtos_owns_traps) {
        __asm__ volatile("csrr %0, mtvec" : "=r"(host_mtvec));
        __asm__ volatile("csrw mtvec, %0" : : "r"(freertos_risc_v_trap_handler));
        rtos_owns_traps = 1;
    }
    timer_is_periodic = period_ticks != 0;
    rt->timer_start(period_ticks);
}

/* The host handles interrupts again, so its console works. A task that calls
 * this must not use a FreeRTOS call that can switch tasks until it has
 * called traps_to_rtos() again. */
static void traps_to_host(void)
{
    interrupts_off();
    rt->timer_stop();
    timer_is_periodic = 0;
    if (rtos_owns_traps) {
        __asm__ volatile("csrw mtvec, %0" : : "r"(host_mtvec));
        rtos_owns_traps = 0;
    }
    interrupts_on();
}

/* Waits until the interrupts that printing causes on the host are over. */
static void settle(void)
{
    uint32_t start = rt->base.ticks();
    while (rt->base.ticks() - start < rt->ticks_per_second / 100u) {
    }
}

/* The EKF3 benchmark prints its own report; only the host-mode output of
 * this file reaches the console. */
static void shim_putc(uint32_t c)
{
    if (!rtos_owns_traps) {
        rt->base.putc(c);
    }
}

/* The EKF3 benchmark times its calls; the timer is busy, so it gets a clock
 * that only counts. */
static uint32_t shim_ticks(void)
{
    if (timer_is_periodic) {
        fake_clock += 1000u;
        return fake_clock;
    }
    return rt->base.ticks();
}

int blob_main(const struct fc_host *caller)
{
    rt = (const struct fc_rt_host *)caller;
    shim.putc = shim_putc;
    shim.ticks = shim_ticks;
    shim.empty_cost = caller->empty_cost;
    return platform_blob_main(&shim);
}

__attribute__((noreturn)) static void stop(const char *reason, uint32_t a, uint32_t b, int code)
{
    traps_to_host();
    printf("RTBENCH error=%s a=0x%lx b=0x%lx\n", reason, (unsigned long)a, (unsigned long)b);
    blob_exit(code);
}

/* The EKF3 benchmark calls exit() when its filter fails. */
__attribute__((noreturn)) void exit(int code)
{
    stop("exit", (uint32_t)code, 0, code);
}

void rt_assert_failed(const char *file, int line)
{
    traps_to_host();
    printf("RTBENCH error=assert file=%s line=%d\n", file, line);
    blob_exit(3);
}

void freertos_risc_v_application_exception_handler(uint32_t mcause)
{
    uint32_t mepc;
    __asm__ volatile("csrr %0, mepc" : "=r"(mepc));
    stop("exception", mcause, mepc, 4);
}

void vPortSetupTimerInterrupt(void)
{
    /* The timer belongs to the test: see traps_to_rtos(). */
}

/* ---- statistics ---------------------------------------------------------- */

static void dist_reset(struct dist *dist)
{
    dist->n = 0;
    dist->min = UINT32_MAX;
    dist->max = 0;
    dist->sum = 0;
    for (uint32_t i = 0; i < BINS; i++) {
        dist->hist[i] = 0;
    }
}

static inline void dist_add(struct dist *dist, uint32_t value)
{
    uint32_t bin = value >> BIN_SHIFT;
    dist->n++;
    dist->sum += value;
    if (value < dist->min) {
        dist->min = value;
    }
    if (value > dist->max) {
        dist->max = value;
    }
    dist->hist[bin < BINS ? bin : BINS - 1u]++;
}

/* Upper edge of the bin below which `permille` of 1000 samples lie, so up to
 * one bin width above the true percentile, but never above the maximum. */
static uint32_t dist_percentile(const struct dist *dist, uint32_t permille)
{
    uint64_t wanted = ((uint64_t)dist->n * permille + 999u) / 1000u;
    uint64_t seen = 0;
    for (uint32_t bin = 0; bin < BINS - 1u; bin++) {
        seen += dist->hist[bin];
        if (seen >= wanted) {
            uint32_t edge = (bin + 1u) << BIN_SHIFT;
            return edge < dist->max ? edge : dist->max;
        }
    }
    return dist->max;
}

static void dist_print(const char *name, uint32_t id, const struct dist *dist)
{
    uint32_t n = dist->n != 0 ? dist->n : 1u;
    printf("RTBENCH %s id=%lu n=%lu min=%lu mean=%lu p50=%lu p99=%lu p999=%lu max=%lu over=%lu\n",
           name, (unsigned long)id, (unsigned long)dist->n, (unsigned long)dist->min,
           (unsigned long)(dist->sum / n), (unsigned long)dist_percentile(dist, 500),
           (unsigned long)dist_percentile(dist, 990), (unsigned long)dist_percentile(dist, 999),
           (unsigned long)dist->max, (unsigned long)dist->hist[BINS - 1u]);
}

static void range_reset(struct range *range)
{
    range->n = 0;
    range->min = UINT32_MAX;
    range->max = 0;
    range->sum = 0;
}

static inline void range_add(struct range *range, uint32_t value)
{
    range->n++;
    range->sum += value;
    if (value < range->min) {
        range->min = value;
    }
    if (value > range->max) {
        range->max = value;
    }
}

static void range_print(const char *name, uint32_t id, const struct range *range)
{
    uint32_t n = range->n != 0 ? range->n : 1u;
    printf("RTBENCH %s id=%lu n=%lu min=%lu mean=%lu max=%lu\n", name, (unsigned long)id,
           (unsigned long)range->n, (unsigned long)(range->n != 0 ? range->min : 0),
           (unsigned long)(range->sum / n), (unsigned long)range->max);
}

/* ---- workload ------------------------------------------------------------ */

static volatile float seed_x = 1.5f;
static volatile float seed_y = 0.75f;
static volatile float chunk_sink;

/* A fixed piece of soft-float work: every call costs the same. */
__attribute__((noinline)) static void float_chunk(void)
{
    float x = seed_x;
    float y = seed_y;
    for (int i = 0; i < 16; i++) {
        x = x * 1.0001f + y * 0.25f;
        y = y / 1.0003f - x * 0.125f;
    }
    chunk_sink = x + y;
}

static void low_fn(void *argument)
{
    (void)argument;
    for (;;) {
        float_chunk();
        low_chunks++;
    }
}

static void ekf_fn(void *argument)
{
    (void)argument;
    for (;;) {
        bench_main();
        ekf_passes_done++;
    }
}

static void medium_fn(void *argument)
{
    (void)argument;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint32_t since = rt->timer_since_expiry();
        if (!medium_enabled || !run_active) {
            continue;
        }
        range_add(&medium_wake, since);
        for (uint32_t i = 0; i < medium_chunks; i++) {
            float_chunk();
        }
        medium_jobs++;
    }
}

/* ---- the measured path --------------------------------------------------- */

void freertos_risc_v_application_interrupt_handler(uint32_t mcause)
{
    uint32_t since = rt->timer_take();
    BaseType_t woken = pdFALSE;
    int kernel_tick = 0;
    (void)mcause;

    last_isr_since = since;
    isr_count++;
    if (++kernel_tick_phase >= irqs_per_kernel_tick) {
        kernel_tick_phase = 0;
        kernel_tick = 1;
        if (xTaskIncrementTick() != pdFALSE) {
            woken = pdTRUE;
        }
    }
    if (medium_enabled) {
        medium_phase_us += period_us;
        if (medium_phase_us >= MEDIUM_PERIOD_US) {
            medium_phase_us -= MEDIUM_PERIOD_US;
            vTaskNotifyGiveFromISR(medium_task.handle, &woken);
        }
    }
    vTaskNotifyGiveFromISR(high_task.handle, &woken);
    if (run_active) {
        dist_add(&isr_dist, since);
        range_add(kernel_tick ? &body_tick : &body_plain, rt->timer_since_expiry() - since);
    }
    portYIELD_FROM_ISR(woken);
}

static void high_fn(void *argument)
{
    (void)argument;
    for (;;) {
        uint32_t pending = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint32_t since = rt->timer_since_expiry();
        uint32_t isr_since = last_isr_since;
        if (!run_active) {
            continue;
        }
        if (warmup != 0) {
            warmup--;
            continue;
        }
        if (pending > 1u) {
            overruns += pending - 1u;
        }
        dist_add(&wake_dist, since);
        dist_add(&handoff_dist, since - isr_since);
        samples++;
        if (samples >= target_samples && ekf_passes_done >= required_ekf_passes) {
            run_active = 0;
            xTaskNotifyGive(controller_task.handle);
        }
    }
}

/* ---- kernel costs without interrupts ------------------------------------- */

/* Two tasks of equal priority that do nothing but yield to each other. */
static void ping_fn(void *argument)
{
    (void)argument;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint32_t start = rt->base.ticks();
        for (uint32_t i = 0; i < YIELD_ROUNDS; i++) {
            taskYIELD();
        }
        yield_ticks = rt->base.ticks() - start;
        vTaskSuspend(pong_task.handle);
        xTaskNotifyGive(controller_task.handle);
    }
}

static void pong_fn(void *argument)
{
    (void)argument;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    for (;;) {
        taskYIELD();
    }
}

/* Priority inversion: the low task holds a lock that the high task wants,
 * while the medium task is ready to run. With a mutex the low task inherits
 * the high priority, so the high task gets the lock before the medium task
 * runs ("HM"). With a plain semaphore the medium task runs first ("MH"). */
static void pi_low_fn(void *argument)
{
    (void)argument;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        pi_order_length = 0;
        xSemaphoreTake(pi_lock, portMAX_DELAY);
        xTaskNotifyGive(pi_high_task.handle); /* runs at once and blocks on the lock */
        pi_low_priority_while_held = (uint32_t)uxTaskPriorityGet(NULL);
        xTaskNotifyGive(pi_mid_task.handle);
        for (uint32_t i = 0; i < PI_WORK_CHUNKS; i++) {
            float_chunk();
        }
        xSemaphoreGive(pi_lock);
        xTaskNotifyGive(controller_task.handle);
    }
}

static void pi_mid_fn(void *argument)
{
    (void)argument;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        pi_order[pi_order_length++] = 'M';
    }
}

static void pi_high_fn(void *argument)
{
    (void)argument;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint32_t start = rt->base.ticks();
        xSemaphoreTake(pi_lock, portMAX_DELAY);
        pi_high_blocked_ticks = rt->base.ticks() - start;
        pi_order[pi_order_length++] = 'H';
        xSemaphoreGive(pi_lock);
    }
}

static void priority_inversion(const char *lock_name, SemaphoreHandle_t lock)
{
    pi_lock = lock;
    xTaskNotifyGive(pi_low_task.handle);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    pi_order[pi_order_length] = '\0';
    traps_to_host();
    printf("RTBENCH pi lock=%s order=%s low_priority_while_held=%lu high_blocked_ticks=%lu "
           "work_chunks=%u\n",
           lock_name, pi_order, (unsigned long)pi_low_priority_while_held,
           (unsigned long)pi_high_blocked_ticks, PI_WORK_CHUNKS);
    settle();
    traps_to_rtos(0);
    interrupts_on();
}

static void quiet_tests(void)
{
    static StaticSemaphore_t mutex_memory;
    static StaticSemaphore_t semaphore_memory;

    uint32_t start = rt->base.ticks();
    for (uint32_t i = 0; i < CALIBRATION_CHUNKS; i++) {
        float_chunk();
    }
    chunk_total_ticks = rt->base.ticks() - start;
    medium_chunks = (uint32_t)((uint64_t)rt->ticks_per_second * CALIBRATION_CHUNKS /
                               MEDIUM_WORK_DIVISOR / chunk_total_ticks);

    xTaskNotifyGive(pong_task.handle);
    xTaskNotifyGive(ping_task.handle);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    traps_to_host();
    printf("RTBENCH quiet chunks=%u chunk_total_ticks=%lu medium_chunks=%lu\n", CALIBRATION_CHUNKS,
           (unsigned long)chunk_total_ticks, (unsigned long)medium_chunks);
    printf("RTBENCH yield switches=%u ticks=%lu\n", 2u * YIELD_ROUNDS, (unsigned long)yield_ticks);
    settle();
    traps_to_rtos(0);
    interrupts_on();

    SemaphoreHandle_t semaphore = xSemaphoreCreateBinaryStatic(&semaphore_memory);
    xSemaphoreGive(semaphore);
    priority_inversion("mutex", xSemaphoreCreateMutexStatic(&mutex_memory));
    priority_inversion("semaphore", semaphore);
}

/* ---- runs ---------------------------------------------------------------- */

static void run(uint32_t id, const struct run_plan *plan)
{
    uint32_t period_ticks = rt->ticks_per_second / plan->rate_hz;

    dist_reset(&isr_dist);
    dist_reset(&wake_dist);
    dist_reset(&handoff_dist);
    range_reset(&body_tick);
    range_reset(&body_plain);
    range_reset(&medium_wake);
    isr_count = 0;
    overruns = 0;
    samples = 0;
    low_chunks = 0;
    medium_jobs = 0;
    warmup = WARMUP_SAMPLES;
    target_samples = rt->samples_per_run;
    required_ekf_passes = plan->ekf_passes;
    irqs_per_kernel_tick = plan->rate_hz / KERNEL_TICK_HZ;
    kernel_tick_phase = 0;
    period_us = 1000000u / plan->rate_hz;
    medium_phase_us = 0;
    medium_enabled = plan->medium;
    uint32_t passes_before = ekf_passes_done;
    if (plan->low) {
        vTaskResume(low_task.handle);
    }
    if (plan->ekf) {
        vTaskResume(ekf_task.handle);
    }

    run_active = 1;
    traps_to_rtos(period_ticks);
    interrupts_on();
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    interrupts_off();
    uint32_t interrupts = isr_count;
    traps_to_rtos(0);
    interrupts_on();
    vTaskSuspend(low_task.handle);
    vTaskSuspend(ekf_task.handle);

    traps_to_host();
    printf("RTBENCH run id=%lu rate_hz=%lu period_ticks=%lu load=%s samples=%lu interrupts=%lu "
           "overruns=%lu low_chunks=%lu medium_jobs=%lu ekf_passes=%lu\n",
           (unsigned long)id, (unsigned long)plan->rate_hz, (unsigned long)period_ticks, plan->load,
           (unsigned long)samples, (unsigned long)interrupts, (unsigned long)overruns,
           (unsigned long)low_chunks, (unsigned long)medium_jobs,
           (unsigned long)(ekf_passes_done - passes_before));
    dist_print("isr", id, &isr_dist);
    dist_print("wake", id, &wake_dist);
    dist_print("handoff", id, &handoff_dist);
    range_print("body_tick", id, &body_tick);
    range_print("body_plain", id, &body_plain);
    range_print("mwake", id, &medium_wake);
    settle();
    traps_to_rtos(0);
    interrupts_on();
}

static void print_memory(void)
{
    struct task *tasks[] = {&controller_task, &high_task,   &medium_task, &low_task,    &ekf_task,
                            &ping_task,       &pong_task,   &pi_low_task, &pi_mid_task, &pi_high_task};
    for (size_t i = 0; i < sizeof(tasks) / sizeof(tasks[0]); i++) {
        printf("RTBENCH mem task=%s stack_bytes=%lu stack_never_used_bytes=%lu\n", tasks[i]->name,
               (unsigned long)(tasks[i]->stack_words * sizeof(StackType_t)),
               (unsigned long)(uxTaskGetStackHighWaterMark(tasks[i]->handle) * sizeof(StackType_t)));
    }
    printf("RTBENCH mem tcb_bytes=%lu semaphore_bytes=%lu isr_stack_bytes=%lu ekf_heap_bytes=%lu\n",
           (unsigned long)sizeof(StaticTask_t), (unsigned long)sizeof(StaticSemaphore_t),
           (unsigned long)(configISR_STACK_SIZE_WORDS * sizeof(StackType_t)),
           (unsigned long)((char *)_sbrk(0) - __heap_start));
}

static void controller_fn(void *argument)
{
    /* The first EKF3 run lasts until the wanted number of complete flights is
     * done, so it sees every phase of the flight; the flight then goes on
     * through the second run. */
    const struct run_plan plans[] = {
        {1000, "idle", 0, 0, 0, 0},
        {8000, "idle", 0, 0, 0, 0},
        {1000, "low", 1, 0, 0, 0},
        {8000, "low", 1, 0, 0, 0},
        {1000, "low+medium", 1, 1, 0, 0},
        {8000, "low+medium", 1, 1, 0, 0},
        {8000, "ekf3+medium", 0, 1, 1, rt->ekf_passes},
        {1000, "ekf3+medium", 0, 1, 1, 0},
    };
    (void)argument;

    vTaskSuspend(low_task.handle);
    vTaskSuspend(ekf_task.handle);
    quiet_tests();
    for (uint32_t id = 0; id < sizeof(plans) / sizeof(plans[0]); id++) {
        run(id, &plans[id]);
    }
    traps_to_host();
    print_memory();
    printf("RTBENCH end\n");
    blob_exit(0);
}

static void create(struct task *task, TaskFunction_t function, UBaseType_t priority)
{
    task->handle = xTaskCreateStatic(function, task->name, task->stack_words, NULL, priority,
                                     task->stack, &task->tcb);
}

int main(void)
{
    printf("RTBENCH start version=1 ticks_per_second=%lu samples_per_run=%lu kernel_tick_hz=%u "
           "bin_ticks=%u bins=%u\n",
           (unsigned long)rt->ticks_per_second, (unsigned long)rt->samples_per_run, KERNEL_TICK_HZ,
           1u << BIN_SHIFT, BINS);
    create(&controller_task, controller_fn, PRIORITY_CONTROLLER);
    create(&high_task, high_fn, PRIORITY_HIGH);
    create(&medium_task, medium_fn, PRIORITY_MEDIUM);
    create(&low_task, low_fn, PRIORITY_LOW);
    create(&ekf_task, ekf_fn, PRIORITY_LOW);
    create(&ping_task, ping_fn, PRIORITY_HIGH);
    create(&pong_task, pong_fn, PRIORITY_HIGH);
    create(&pi_low_task, pi_low_fn, PRIORITY_LOW);
    create(&pi_mid_task, pi_mid_fn, PRIORITY_MEDIUM);
    create(&pi_high_task, pi_high_fn, PRIORITY_HIGH);
    settle();
    traps_to_rtos(0);
    vTaskStartScheduler();
    stop("scheduler_returned", 0, 0, 5);
}
