// See Bench.h. Output, one record per line:
//   STATE   every five seconds: what the vehicle reports over MAVLink next
//           to the true state of the simulated flight
//   COPTER accuracy  per phase: the same comparison for every ATTITUDE and
//           GLOBAL_POSITION_INT message of the phase, as largest and RMS error
//   COPTER  the measurements of each phase of the flight when it ends, the
//           ground station's log, memory use
// Times are microseconds of the vehicle's clock, which stands still while
// this thread works.

#include "Bench.h"

#include <stdio.h>
#include <string.h>

// The per-task timing lives in AP_Scheduler's PerfInfo; the task tables that
// give the tasks their names are private.
#define private public
#include <AP_Scheduler/AP_Scheduler.h>
#undef private

#include <AP_GPS/AP_GPS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL_Baochip/RCOutput.h>
#include <AP_HAL_Baochip/Storage.h>

#include "FreeRTOS.h"
#include "task.h"

#include "RateProbe.h"
#include "SimGCS.h"
#include "SimUART.h"
#include "SimWorld.h"
#include "baochip_port.h"
#ifdef PORT_PROFILE
#include "profile.h"
#endif
#include "scenario.h"
#include "stats.h"

extern const AP_HAL::HAL &hal;

#if BAOCHIP_FXP
// copter/fxp/fxp_vehicle.cpp: the fixed-point EKF3 kernels' range counters.
void baochip_fxp_report();
#endif

extern "C" {
void *_sbrk(ptrdiff_t increment);
extern char __heap_start[];
extern char __data_start[];
extern char __bss_end[];
#ifdef PORT_PROFILE
// AP_AHRS::update(bool), all of Copter::read_AHRS: the function whose calls
// the profiler classifies.
void profile_root() __asm__("_ZN7AP_AHRS6updateEb");
#endif
}

namespace {

const uint32_t BENCH_STACK_BYTES = 16384;
const uint32_t FRAME_TICKS = PORT_TICK_HZ / Sim::FRAME_HZ;
const uint32_t GCS_FRAMES = Sim::FRAME_HZ / 100u;
const uint32_t TASK_SAMPLE_FRAMES = Sim::FRAME_HZ / 10u;
const uint32_t STATE_FRAMES = 5u * Sim::FRAME_HZ;
#if BAOCHIP_SIM_LONG_S
// build.sh's `-long` cases: the vehicle stays in the last flight mode until
// this time. No phase is measured after the scenario's end.
const uint32_t END_FRAME = uint32_t(BAOCHIP_SIM_LONG_S) * Sim::FRAME_HZ;
// What a Dabao's host and a twin of the whole run pass as port_test_samples().
const uint32_t WHOLE_RUN_SAMPLES = 100000;
#else
const uint32_t END_FRAME = uint32_t(SCENARIO_END_S * Sim::FRAME_HZ);
#endif
const uint32_t MAX_TASKS = 128;
const uint32_t MAX_THREADS = 24;
const uint32_t LOOP_US = 1000000u / Sim::FRAME_HZ;
const double HOME_LAT_DEG = 44.4268;
const double HOME_LNG_DEG = 26.1025;

// The parts of the flight that are measured, in seconds of the scenario.
// Between them the vehicle changes state (arming, take-off, mode change).
const struct {
    const char *name;
    float start_s;
    float end_s;
} PHASES[] = {
    // EKF3 aligned, not yet using GPS
    {"disarmed_no_gps", 15.0f, 35.0f},
    // EKF3 using GPS, vehicle at rest: what a board does waiting on the ground
    {"disarmed", 45.0f, 59.0f},
    // armed, climbing to 10 m in Stabilize
    {"climb_stabilize", 63.0f, 70.0f},
    // circling, Stabilize
    {"flight_stabilize", 71.0f, 87.0f},
#if BAOCHIP_SIM_AUTO
    // Auto, a waypoint mission: waypoint navigation and position controller
    {"flight_auto", 90.0f, 109.5f},
#else
    // circling, Loiter: position controller running
    {"flight_loiter", 90.0f, 109.5f},
#endif
};
const int NO_PHASE = -1;

// The frame at which the run ends: the scenario's, or fewer in a short twin.
uint32_t end_frame()
{
#if BAOCHIP_SIM_LONG_S
    if (port_test_samples() >= WHOLE_RUN_SAMPLES) {
        return END_FRAME;
    }
#endif
    return port_test_samples() < END_FRAME ? port_test_samples() : END_FRAME;
}

struct TaskTotals {
    uint32_t runs;
    uint64_t total_us;
    // The longest run that is known to be one of this phase.
    uint32_t max_us;
    // ArduPilot's running maximum from before the phase, when the task ran in
    // the phase without exceeding it: no run of the phase was longer.
    uint32_t max_bound_us;
    uint32_t overruns;
};

struct ThreadTime {
    TaskHandle_t handle;
    uint64_t run_ticks;
};

bool started;
// The vehicle's clock at frame 0. Frame n begins FRAME_US * n later: the
// bench thread counts frames, one per wake-up.
uint64_t frame_zero_us;
uint32_t last_frame = UINT32_MAX;
// Wake-ups of the bench thread that came after their time.
uint32_t late_frames;

// Main loop period, measured at the simulated IMU's update().
Stats loop_period(0, 10);
volatile bool loop_recording;
uint64_t loop_last_us;
uint32_t loops_over_3ms;
uint32_t loops_over_5ms;
uint32_t loops_total;

volatile uint32_t log_pages;

int phase = NO_PHASE;
bool phase_done[ARRAY_SIZE(PHASES)];
uint64_t phase_start_ticks;
uint32_t phase_start_log_pages;
uint32_t phase_start_mavlink_bytes;
TaskTotals totals[MAX_TASKS];
AP::PerfInfo::TaskInfo previous[MAX_TASKS];
// ArduPilot's running maximum per task when the phase began.
uint16_t max_at_phase_start[MAX_TASKS];
uint32_t resets_seen;
uint32_t extra_loop_us_max;
uint64_t extra_loop_us_sum;
uint32_t extra_loop_samples;
// The error of the vehicle's reported state against the truth, over the
// messages of the phase: roll, pitch, yaw in 1/100 degree, or north, east, up
// in centimetres.
struct ErrorTotals {
    uint32_t count;
    uint32_t largest[3];
    uint64_t sum_of_squares[3];
};
ErrorTotals attitude_errors;
// Every ATTITUDE message of the phase, kept until the phase's report: when
// the yaw error is large, not only how large.
struct YawSample {
    uint32_t t_ms;
    int16_t true_cdeg;
    int16_t error_cdeg;
};
const uint32_t YAW_TRACE_MAX = 128;
YawSample yaw_trace[YAW_TRACE_MAX];
uint32_t yaw_trace_count;
ErrorTotals position_errors;
ThreadTime thread_start[MAX_THREADS];
uint32_t thread_start_count;
struct port_interrupt_times interrupts_start;
// Set with the clock stopped, acted on after it runs again.
bool want_thread_snapshot;
bool want_thread_report;
uint64_t report_elapsed_ticks;
const char *report_phase_name;

#ifdef PORT_MILLIS_FROM_TICKS
// The `-micro` cases' millisecond clock (port_millis64) against the
// microsecond clock it must agree with, in the contexts a host test cannot
// reach: with the clock stopped, with it running, and with interrupts off
// while a tick waits to be counted.
const uint32_t MILLIS_PENDING_FRAMES = 64;
const uint32_t MILLIS_RUNNING_FRAMES = 64;
uint32_t millis_checks_paused;
uint32_t millis_checks_running;
uint32_t millis_checks_pending;
uint32_t millis_pending_new_ms;
uint32_t millis_failures;

// The clock may advance between the three readings; in a world pause it
// cannot, and the two clocks have to be equal.
void check_millis()
{
    const uint64_t before = port_micros64() / 1000u;
    const uint64_t fast = port_millis64();
    const uint64_t after = port_micros64() / 1000u;
    millis_failures += fast < before || fast > after;
}

// In the first frames, long before anything is measured: holds a tick back
// with interrupts off (at most one tick period). The wait before it moves
// the held tick through all ten places inside a millisecond, so some of
// them begin a new millisecond.
void check_millis_tick_pending(uint32_t frame)
{
    vTaskDelay(frame % (1000u / PORT_TICK_US));
    taskENTER_CRITICAL();
    const uint64_t counted = port_micros64() / 1000u;
    while (!port_io()->timer_expired()) {
    }
    millis_pending_new_ms += port_micros64() / 1000u != counted;
    check_millis();
    millis_checks_pending++;
    taskEXIT_CRITICAL();
}
#endif

uint32_t time_ms_of(uint32_t frame)
{
    return uint32_t(uint64_t(frame) * 1000u / Sim::FRAME_HZ);
}

// AP_Scheduler numbers its tasks in the order it runs them: the vehicle's and
// the common table merged by priority (AP_Scheduler::run()).
const AP_Scheduler::Task *task_at(const AP_Scheduler &scheduler, uint8_t index)
{
    uint8_t vehicle = 0;
    uint8_t common = 0;
    const AP_Scheduler::Task *task = nullptr;
    for (uint8_t i = 0; i <= index; i++) {
        bool take_vehicle;
        if (vehicle < scheduler._num_vehicle_tasks && common < scheduler._num_common_tasks) {
            take_vehicle =
                scheduler._vehicle_tasks[vehicle].priority <= scheduler._common_tasks[common].priority;
        } else {
            take_vehicle = vehicle < scheduler._num_vehicle_tasks;
        }
        task = take_vehicle ? &scheduler._vehicle_tasks[vehicle++] : &scheduler._common_tasks[common++];
    }
    return task;
}

// ArduPilot clears its per-task counters every ten seconds
// (AP_Scheduler::update_logging). This adds up what they gained since the
// last look, ten times a second; what a task did between a look and a clear
// (at most 0.1 s in 10 s) is lost. The report says how much that was: a
// fast task runs once per loop, so its runs against the loops of the phase.
//
// The counters are only read. The main thread may be in the middle of
// updating one when this thread looks, which can put one run of one task
// into the next look instead of this one.
void sample_tasks()
{
    AP_Scheduler *scheduler = AP_Scheduler::get_singleton();
    if (scheduler == nullptr || !scheduler->perf_info.has_task_info()) {
        return;
    }
    const uint32_t count = scheduler->_num_tasks < MAX_TASKS ? scheduler->_num_tasks : MAX_TASKS;
    // ArduPilot clears all tasks at once; a task that runs in every loop
    // always shows it, one that runs seldom may not.
    bool reset = false;
    for (uint32_t i = 0; i < count; i++) {
        reset = reset || scheduler->perf_info.get_task_info(uint8_t(i))->tick_count <
                             previous[i].tick_count;
    }
    for (uint32_t i = 0; i < count; i++) {
        const AP::PerfInfo::TaskInfo now = *scheduler->perf_info.get_task_info(uint8_t(i));
        const AP::PerfInfo::TaskInfo &before = previous[i];
        TaskTotals &total = totals[i];
        if (!reset) {
            total.runs += now.tick_count - before.tick_count;
            total.total_us += now.elapsed_time_us - before.elapsed_time_us;
            total.overruns += uint16_t(now.overrun_count - before.overrun_count);
        } else {
            total.runs += now.tick_count;
            total.total_us += now.elapsed_time_us;
            total.overruns += now.overrun_count;
            // From here on ArduPilot's maximum is one of this phase.
            max_at_phase_start[i] = 0;
        }
        if (now.max_time_us > max_at_phase_start[i]) {
            if (now.max_time_us > total.max_us) {
                total.max_us = now.max_time_us;
            }
        } else if (total.runs != 0) {
            total.max_bound_us = max_at_phase_start[i];
        }
        previous[i] = now;
    }
    resets_seen += reset;
    const uint32_t extra = scheduler->get_extra_loop_us();
    extra_loop_us_max = extra > extra_loop_us_max ? extra : extra_loop_us_max;
    extra_loop_us_sum += extra;
    extra_loop_samples++;
}

// Square root of the mean square, in tenths of the errors' unit, rounded
// down: integers only.
uint32_t rms_x10(const ErrorTotals &totals, uint32_t axis)
{
    if (totals.count == 0) {
        return 0;
    }
    const uint64_t mean_square_x100 = totals.sum_of_squares[axis] * 100u / totals.count;
    uint64_t root = 0;
    for (uint64_t bit = 1ull << 31; bit != 0; bit >>= 1) {
        if ((root + bit) * (root + bit) <= mean_square_x100) {
            root += bit;
        }
    }
    return uint32_t(root);
}

void print_accuracy(const char *name)
{
    uint32_t rms[6];
    for (uint32_t axis = 0; axis < 3; axis++) {
        rms[axis] = rms_x10(attitude_errors, axis);
        rms[3 + axis] = rms_x10(position_errors, axis);
    }
    printf("COPTER accuracy phase=%s attitude_n=%lu attitude_cdeg_max=%lu,%lu,%lu "
           "attitude_cdeg_rms=%lu.%lu,%lu.%lu,%lu.%lu position_n=%lu position_cm_max=%lu,%lu,%lu "
           "position_cm_rms=%lu.%lu,%lu.%lu,%lu.%lu\n",
           name, (unsigned long)attitude_errors.count, (unsigned long)attitude_errors.largest[0],
           (unsigned long)attitude_errors.largest[1], (unsigned long)attitude_errors.largest[2],
           (unsigned long)(rms[0] / 10u), (unsigned long)(rms[0] % 10u),
           (unsigned long)(rms[1] / 10u), (unsigned long)(rms[1] % 10u),
           (unsigned long)(rms[2] / 10u), (unsigned long)(rms[2] % 10u),
           (unsigned long)position_errors.count, (unsigned long)position_errors.largest[0],
           (unsigned long)position_errors.largest[1], (unsigned long)position_errors.largest[2],
           (unsigned long)(rms[3] / 10u), (unsigned long)(rms[3] % 10u),
           (unsigned long)(rms[4] / 10u), (unsigned long)(rms[4] % 10u),
           (unsigned long)(rms[5] / 10u), (unsigned long)(rms[5] % 10u));
    for (uint32_t i = 0; i < yaw_trace_count; i++) {
        printf("COPTER yaw_trace phase=%s t_ms=%lu true_cdeg=%d error_cdeg=%d\n", name,
               (unsigned long)yaw_trace[i].t_ms, int(yaw_trace[i].true_cdeg),
               int(yaw_trace[i].error_cdeg));
    }
}

void begin_phase(int index)
{
    phase = index;
    memset(totals, 0, sizeof(totals));
    memset(previous, 0, sizeof(previous));
    memset(max_at_phase_start, 0, sizeof(max_at_phase_start));
    resets_seen = 0;
    extra_loop_us_max = 0;
    extra_loop_us_sum = 0;
    extra_loop_samples = 0;
    // What ArduPilot's counters hold now is from before the phase: the
    // phase's numbers are what they gain from here on.
    // (PerfInfo's accessors are not const; nothing here writes.)
    AP_Scheduler *scheduler = AP_Scheduler::get_singleton();
    if (scheduler != nullptr && scheduler->perf_info.has_task_info()) {
        const uint32_t count =
            scheduler->_num_tasks < MAX_TASKS ? scheduler->_num_tasks : MAX_TASKS;
        for (uint32_t i = 0; i < count; i++) {
            previous[i] = *scheduler->perf_info.get_task_info(uint8_t(i));
            max_at_phase_start[i] = previous[i].max_time_us;
        }
    }
    attitude_errors = {};
    yaw_trace_count = 0;
    position_errors = {};
    loop_period.reset();
    loops_over_3ms = 0;
    loops_over_5ms = 0;
    loop_last_us = 0;
    loop_recording = true;
    phase_start_ticks = port_ticks64();
    phase_start_log_pages = log_pages;
    phase_start_mavlink_bytes = Sim::telemetry.bytes;
    want_thread_snapshot = true;
#ifdef PORT_PROFILE
    port_profile_begin();
#endif
    printf("COPTER phase_begin name=%s t_ms=%lu armed=%d custom_mode=%lu\n", PHASES[index].name,
           (unsigned long)time_ms_of(Sim::world.frame), int(Sim::telemetry.armed),
           (unsigned long)Sim::telemetry.custom_mode);
}

void end_phase()
{
    loop_recording = false;
    sample_tasks();
    const char *name = PHASES[phase].name;
#ifdef PORT_PROFILE
    port_profile_end(name);
#endif
    const uint64_t elapsed_ticks = port_ticks64() - phase_start_ticks;
    const uint32_t elapsed_us = uint32_t(elapsed_ticks / (port_ticks_per_second() / 1000000u));
    printf("COPTER phase name=%s elapsed_us=%lu loops=%lu armed=%d custom_mode=%lu "
           "counter_clears=%lu\n",
           name, (unsigned long)elapsed_us, (unsigned long)loop_period.n, int(Sim::telemetry.armed),
           (unsigned long)Sim::telemetry.custom_mode, (unsigned long)resets_seen);
    char fields[64];
    snprintf(fields, sizeof(fields), "phase=%s", name);
    loop_period.print("COPTER loop_period_us", fields);
    printf("COPTER loop_late phase=%s over_3000us=%lu over_5000us=%lu\n", name,
           (unsigned long)loops_over_3ms, (unsigned long)loops_over_5ms);
    printf("COPTER sched phase=%s extra_loop_us_max=%lu extra_loop_us_mean=%lu load_permille=%u\n",
           name, (unsigned long)extra_loop_us_max,
           (unsigned long)(extra_loop_samples != 0 ? extra_loop_us_sum / extra_loop_samples : 0),
           unsigned(Sim::telemetry.load_permille));
    printf("COPTER io phase=%s log_pages=%lu mavlink_out_bytes=%lu\n", name,
           (unsigned long)(log_pages - phase_start_log_pages),
           (unsigned long)(Sim::telemetry.bytes - phase_start_mavlink_bytes));
    print_accuracy(name);
    RateProbe::end_phase(name);
    const AP_Scheduler *scheduler = AP_Scheduler::get_singleton();
    if (scheduler != nullptr) {
        const uint32_t count = scheduler->_num_tasks < MAX_TASKS ? scheduler->_num_tasks : MAX_TASKS;
        for (uint32_t i = 0; i < count; i++) {
            const AP_Scheduler::Task *task = task_at(*scheduler, uint8_t(i));
            printf("COPTER task phase=%s index=%lu name=%s rate_mhz=%lu budget_us=%u priority=%u "
                   "runs=%lu total_us=%lu max_us=%lu max_is_upper_bound=%d overruns=%lu\n",
                   name, (unsigned long)i, task->name, (unsigned long)(task->rate_hz * 1000.0f),
                   unsigned(task->max_time_micros), unsigned(task->priority),
                   (unsigned long)totals[i].runs, (unsigned long)totals[i].total_us,
                   (unsigned long)(totals[i].max_us > totals[i].max_bound_us
                                       ? totals[i].max_us
                                       : totals[i].max_bound_us),
                   int(totals[i].max_bound_us > totals[i].max_us),
                   (unsigned long)totals[i].overruns);
        }
    }
    phase_done[phase] = true;
    phase = NO_PHASE;
    report_elapsed_ticks = elapsed_ticks;
    report_phase_name = name;
    want_thread_report = true;
}

void snapshot_threads()
{
    TaskStatus_t status[MAX_THREADS];
    thread_start_count = uint32_t(uxTaskGetSystemState(status, MAX_THREADS, nullptr));
    for (uint32_t i = 0; i < thread_start_count; i++) {
        thread_start[i].handle = status[i].xHandle;
        thread_start[i].run_ticks = status[i].ulRunTimeCounter;
    }
    port_interrupt_times(&interrupts_start);
}

// Processor time of every thread since snapshot_threads(), in 1/1000 percent,
// and of the interrupt handlers, whose time is inside the threads' times.
void report_threads()
{
    TaskStatus_t status[MAX_THREADS];
    const uint32_t count = uint32_t(uxTaskGetSystemState(status, MAX_THREADS, nullptr));
    struct port_interrupt_times interrupts;
    port_interrupt_times(&interrupts);
    const uint64_t handler_ticks = interrupts.ticks - interrupts_start.ticks;
    const uint64_t handler_count = interrupts.count - interrupts_start.count;
    printf("COPTER interrupts phase=%s count=%lu cpu_millipercent=%lu "
           "of_that_in_idle_millipercent=%lu mean_ns=%lu\n",
           report_phase_name, (unsigned long)handler_count,
           (unsigned long)(handler_ticks * 100000u / report_elapsed_ticks),
           (unsigned long)((interrupts.ticks_in_idle - interrupts_start.ticks_in_idle) * 100000u /
                           report_elapsed_ticks),
           (unsigned long)(handler_count != 0
                               ? handler_ticks * 1000u / (port_ticks_per_second() / 1000000u) /
                                     handler_count
                               : 0));
    for (uint32_t i = 0; i < count; i++) {
        uint64_t before = 0;
        for (uint32_t j = 0; j < thread_start_count; j++) {
            if (thread_start[j].handle == status[i].xHandle) {
                before = thread_start[j].run_ticks;
            }
        }
        const uint64_t ran = status[i].ulRunTimeCounter - before;
        printf("COPTER thread phase=%s name=%s level=%lu cpu_millipercent=%lu "
               "stack_never_used_bytes=%lu\n",
               report_phase_name, status[i].pcTaskName, (unsigned long)status[i].uxBasePriority,
               (unsigned long)(ran * 100000u / report_elapsed_ticks),
               (unsigned long)(status[i].usStackHighWaterMark * sizeof(StackType_t)));
    }
}

void report_memory()
{
    printf("COPTER memory data_and_bss_bytes=%lu heap_used_bytes=%lu heap_free_bytes=%lu\n",
           (unsigned long)(__bss_end - __data_start),
           (unsigned long)(static_cast<char *>(_sbrk(0)) - __heap_start),
           (unsigned long)hal.util->available_memory());
}

// The frame that was current at `boot_ms` of the vehicle's clock.
uint32_t frame_at(uint32_t boot_ms, uint32_t latest_frame)
{
    const uint64_t time_us = uint64_t(boot_ms) * 1000u;
    if (time_us <= frame_zero_us) {
        return 0;
    }
    const uint64_t frame = (time_us - frame_zero_us + Sim::FRAME_US / 2u) / Sim::FRAME_US;
    return frame < latest_frame ? uint32_t(frame) : latest_frame;
}

// The vehicle's reported attitude and the true one, in 1/100 degree.
void attitude_cdeg(const Sim::Telemetry &t, const scenario_truth &truth, long reported[3],
                   long actual[3])
{
    reported[0] = long(degrees(t.roll_rad) * 100.0f);
    reported[1] = long(degrees(t.pitch_rad) * 100.0f);
    reported[2] = long(degrees(t.yaw_rad) * 100.0f);
    for (uint32_t axis = 0; axis < 3; axis++) {
        actual[axis] = long(degrees(float(truth.euler[axis])) * 100.0f);
    }
}

// The vehicle's reported position and the true one, in centimetres north,
// east and up of the start. Until the vehicle reports a position, north and
// east are 0; the return value says whether it does.
bool position_cm(const Sim::Telemetry &t, const scenario_truth &truth, long reported[3],
                 long actual[3])
{
    const float cm_per_e7 = 1.113195f;
    float north_cm = 0.0f;
    float east_cm = 0.0f;
    const bool known = t.position_seen && t.lat_e7 != 0;
    if (known) {
        north_cm = float(t.lat_e7 - int32_t(HOME_LAT_DEG * 1e7)) * cm_per_e7;
        east_cm = float(t.lon_e7 - int32_t(HOME_LNG_DEG * 1e7)) * cm_per_e7 *
                  cosf(radians(float(HOME_LAT_DEG)));
    }
    reported[0] = long(north_cm);
    reported[1] = long(east_cm);
    reported[2] = long(t.relative_alt_mm / 10);
    actual[0] = long(truth.pos_ned[0] * 100.0);
    actual[1] = long(truth.pos_ned[1] * 100.0);
    actual[2] = long(-truth.pos_ned[2] * 100.0);
    return known;
}

// A message counts for the running phase when its own time is inside it: the
// link is slow, and the first messages of a phase are from before it.
bool in_phase(uint32_t message_frame)
{
    return phase != NO_PHASE &&
           float(message_frame) / float(Sim::FRAME_HZ) >= PHASES[phase].start_s;
}

void add_errors(ErrorTotals &totals, const long reported[3], const long actual[3], bool angles)
{
    for (uint32_t axis = 0; axis < 3; axis++) {
        long error = reported[axis] - actual[axis];
        if (angles) {
            // The shorter way round: -180.00 and 179.99 degrees are 0.01 apart.
            error = ((error + 18000) % 36000 + 36000) % 36000 - 18000;
        }
        const uint32_t size = uint32_t(error < 0 ? -error : error);
        if (size > totals.largest[axis]) {
            totals.largest[axis] = size;
        }
        totals.sum_of_squares[axis] += uint64_t(size) * size;
    }
    totals.count++;
}

// What the vehicle reports next to the truth. Angles in 1/100 degree,
// positions in centimetres north, east and up of the start. Each message is
// compared with the true state at the message's own time stamp
// (time_boot_ms), not with the state at the time of printing: the link is
// slow and a message can be a quarter second old.
void print_state(uint32_t frame)
{
    const Sim::Telemetry &t = Sim::telemetry;
    scenario_truth attitude_truth;
    scenario_truth position_truth;
    const uint32_t attitude_frame = frame_at(t.attitude_boot_ms, frame);
    const uint32_t position_frame = frame_at(t.position_boot_ms, frame);
    scenario_truth_at(attitude_frame, attitude_truth);
    scenario_truth_at(position_frame, position_truth);
    long attitude[3];
    long true_attitude[3];
    long position[3];
    long true_position[3];
    attitude_cdeg(t, attitude_truth, attitude, true_attitude);
    position_cm(t, position_truth, position, true_position);
    // The age that the vehicle's AP_GPS gives a fix when it arrives; the
    // simulated receiver sends fixes of Sim::GPS_LAG_MS.
    float gps_lag_s = 0.0f;
    const bool gps_lag_known = AP::gps().get_lag(0, gps_lag_s);
    printf("STATE t_ms=%lu armed=%d mode=%lu status=%u ekf_flags=0x%04x gps_fix=%u sats=%u "
           "load_permille=%u sensors_unhealthy=0x%08lx gps_lag_ms=%ld gps_lag_known=%d\n",
           (unsigned long)time_ms_of(frame), int(t.armed), (unsigned long)t.custom_mode,
           unsigned(t.system_status), unsigned(t.ekf_flags), unsigned(t.gps_fix_type),
           unsigned(t.gps_satellites), unsigned(t.load_permille),
           (unsigned long)(t.sensors_enabled & ~t.sensors_healthy), lrintf(gps_lag_s * 1000.0f),
           int(gps_lag_known));
    printf("STATE t_ms=%lu attitude_cdeg=%ld,%ld,%ld true_cdeg=%ld,%ld,%ld attitude_age_ms=%lu\n",
           (unsigned long)time_ms_of(frame), attitude[0], attitude[1], attitude[2],
           true_attitude[0], true_attitude[1], true_attitude[2],
           (unsigned long)(time_ms_of(frame) - time_ms_of(attitude_frame)));
    printf("STATE t_ms=%lu position_cm=%ld,%ld,%ld true_cm=%ld,%ld,%ld valid=%d "
           "position_age_ms=%lu\n",
           (unsigned long)time_ms_of(frame), position[0], position[1], position[2],
           true_position[0], true_position[1], true_position[2], int(t.position_seen),
           (unsigned long)(time_ms_of(frame) - time_ms_of(position_frame)));
    printf("STATE t_ms=%lu rc_us=%u,%u,%u,%u motors_us=%u,%u,%u,%u throttle_percent=%u loops=%lu "
           "log_pages=%lu heap_used_bytes=%lu\n",
           (unsigned long)time_ms_of(frame), unsigned(t.rc_us[0]), unsigned(t.rc_us[1]),
           unsigned(t.rc_us[2]), unsigned(t.rc_us[3]), unsigned(t.servo_us[0]),
           unsigned(t.servo_us[1]), unsigned(t.servo_us[2]), unsigned(t.servo_us[3]),
           unsigned(t.throttle_percent),
           (unsigned long)loops_total, (unsigned long)log_pages,
           (unsigned long)(static_cast<char *>(_sbrk(0)) - __heap_start));
}

__attribute__((noreturn)) void finish(uint32_t frame)
{
    print_state(frame);
    Sim::gcs_report();
    printf("COPTER log pages=%lu page_bytes=256\n", (unsigned long)log_pages);
    printf("COPTER storage bytes_written=%lu\n",
           (unsigned long)static_cast<Baochip::Storage *>(hal.storage)->bytes_written());
    const Baochip::RCOutput *rcout = RateProbe::driver();
    printf("COPTER dshot frames_sent=%lu frames_ended=%lu frames_waited=%lu frames_skipped=%lu\n",
           (unsigned long)rcout->frames_sent(), (unsigned long)rcout->frames_ended(),
           (unsigned long)rcout->frames_waited(), (unsigned long)rcout->frames_skipped());
    printf("COPTER run frames=%lu loops=%lu late_frames=%lu\n", (unsigned long)frame,
           (unsigned long)loops_total, (unsigned long)late_frames);
    report_memory();
#ifdef PORT_MILLIS_FROM_TICKS
    printf("COPTER millis_check paused=%lu running=%lu tick_pending=%lu "
           "tick_pending_new_ms=%lu failures=%lu\n",
           (unsigned long)millis_checks_paused, (unsigned long)millis_checks_running,
           (unsigned long)millis_checks_pending, (unsigned long)millis_pending_new_ms,
           (unsigned long)millis_failures);
#endif
#if BAOCHIP_FXP
    baochip_fxp_report();
#endif
    printf("HALTEST end\n");
    port_exit(0);
}

// With the clock stopped: one frame of the world and whatever is due.
void work(uint32_t frame)
{
    Sim::step(frame, Sim::gps_port.to_vehicle);
    // Nothing answers the driver's configuration messages.
    Sim::gps_port.from_vehicle.clear();
    if (frame / GCS_FRAMES != last_frame / GCS_FRAMES) {
        Sim::gcs_service(frame);
    }
    const float time_s = float(frame) / float(Sim::FRAME_HZ);
    if (phase != NO_PHASE && time_s >= PHASES[phase].end_s) {
        end_phase();
    }
    if (phase == NO_PHASE && !want_thread_report) {
        for (uint32_t i = 0; i < ARRAY_SIZE(PHASES); i++) {
            if (!phase_done[i] && time_s >= PHASES[i].start_s && time_s < PHASES[i].end_s) {
                begin_phase(int(i));
                break;
            }
        }
    } else if (phase != NO_PHASE && frame / TASK_SAMPLE_FRAMES != last_frame / TASK_SAMPLE_FRAMES) {
        sample_tasks();
    }
    if (frame / STATE_FRAMES != last_frame / STATE_FRAMES) {
        print_state(frame);
        port_console_flush();
    }
#ifdef PORT_MILLIS_FROM_TICKS
    check_millis();
    millis_checks_paused++;
#endif
    last_frame = frame;
    port_progress();
}

// One frame per wake-up, 25 ticks apart, counted: no frame is skipped or
// computed twice whatever the clock reads when the thread runs.
void bench_thread(void *)
{
#ifdef PORT_PROFILE
    port_profile_calibrate();
    port_profile_set_root(reinterpret_cast<void *>(profile_root));
#endif
    TickType_t wake = xTaskGetTickCount();
    frame_zero_us = uint64_t(wake) * PORT_TICK_US;
    const uint32_t last_frame_of_run = end_frame();
    // Bench::start() computed frame 0.
    for (uint32_t frame = 1;; frame++) {
        late_frames += xTaskDelayUntil(&wake, FRAME_TICKS) == pdFALSE;
        port_world_pause();
        if (frame >= last_frame_of_run) {
            if (phase != NO_PHASE) {
                end_phase();
            }
            port_world_resume();
            if (want_thread_report) {
                report_threads();
            }
            finish(frame);
        }
        work(frame);
        port_world_resume();
#ifdef PORT_MILLIS_FROM_TICKS
        if (frame <= MILLIS_PENDING_FRAMES) {
            check_millis_tick_pending(frame);
        } else if (frame % MILLIS_RUNNING_FRAMES == 0) {
            check_millis();
            millis_checks_running++;
        }
#endif
        if (want_thread_snapshot) {
            want_thread_snapshot = false;
            snapshot_threads();
            // The snapshot keeps every thread from running for about a
            // millisecond of the vehicle's time: the motor frames are
            // recorded from here on.
            RateProbe::begin_phase();
        }
        if (want_thread_report) {
            report_threads();
            report_memory();
            want_thread_report = false;
        }
    }
}

}

namespace Bench {

void start()
{
    if (started) {
        return;
    }
    started = true;
    RateProbe::install();
    port_world_pause();
    work(0);
    port_world_resume();
    printf("COPTER start loop_hz=%lu end_frame=%lu tick_hz=%u gps_fix_age_ms=%lu "
           "baro_age_ms=%lu\n",
           (unsigned long)Sim::FRAME_HZ,
           (unsigned long)end_frame(),
           unsigned(PORT_TICK_HZ), (unsigned long)Sim::GPS_LAG_MS, (unsigned long)Sim::BARO_LAG_MS);
    // Above every vehicle thread: the world must not wait for the vehicle.
    if (xTaskCreate(bench_thread, "bench", BENCH_STACK_BYTES / sizeof(StackType_t), nullptr,
                    configMAX_PRIORITIES - 1, nullptr) != pdPASS) {
        AP_HAL::panic("no memory for the bench thread");
    }
}

void note_main_loop()
{
    const uint64_t now = port_micros64();
    loops_total++;
    if (loop_recording) {
        if (loop_last_us != 0) {
            const uint32_t period = uint32_t(now - loop_last_us);
            loop_period.add(int32_t(period));
            loops_over_3ms += period > 3000u;
            loops_over_5ms += period > 5000u;
        }
        loop_last_us = now;
    }
}

void note_log_page()
{
    log_pages++;
}

void note_attitude(uint32_t frame)
{
    const uint32_t message_frame = frame_at(Sim::telemetry.attitude_boot_ms, frame);
    if (!in_phase(message_frame)) {
        return;
    }
    scenario_truth truth;
    scenario_truth_at(message_frame, truth);
    long reported[3];
    long actual[3];
    attitude_cdeg(Sim::telemetry, truth, reported, actual);
    add_errors(attitude_errors, reported, actual, true);
    if (yaw_trace_count < YAW_TRACE_MAX) {
        const long error = ((reported[2] - actual[2] + 18000) % 36000 + 36000) % 36000 - 18000;
        yaw_trace[yaw_trace_count++] = {time_ms_of(message_frame), int16_t(actual[2]),
                                        int16_t(error)};
    }
}

void note_position(uint32_t frame)
{
    const uint32_t message_frame = frame_at(Sim::telemetry.position_boot_ms, frame);
    if (!in_phase(message_frame)) {
        return;
    }
    scenario_truth truth;
    scenario_truth_at(message_frame, truth);
    long reported[3];
    long actual[3];
    // Before the vehicle has a position there is nothing to compare.
    if (position_cm(Sim::telemetry, truth, reported, actual)) {
        add_errors(position_errors, reported, actual, false);
    }
}

}
