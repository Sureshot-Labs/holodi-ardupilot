// See RateProbe.h. Output at the end of each phase of the flight:
//   COPTER rate_probe          gyro samples, what the rate buffer did with
//                              them, motor pushes per thread, the probe's own
//                              cost, where the first DShot edge lies
//   COPTER dshot_period_ticks  time between two pushes of the same thread
//   COPTER dshot_latency_ticks gyro sample to the return of the push that
//                              answers it
//   COPTER slow_frame          the first frames of the phase that left more
//                              than SLOW_US after their sample
// Times are counts of the port's timer (ticks_per_us in the first record):
// converting each one on the board would cost a 64-bit division per value.

#include "RateProbe.h"

#include <stdio.h>
#include <string.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL_Baochip/RCOutput.h>
#include <AP_Math/AP_Math.h>

// The rate buffer's decimation and fill level are private.
#define private public
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_InertialSensor/AP_InertialSensor_rate_config.h>
#include <AP_InertialSensor/FastRateBuffer.h>
#undef private

#include "FreeRTOS.h"
#include "task.h"

#include "baochip_port.h"
#include "stats.h"

extern const AP_HAL::HAL &hal;

namespace {

enum Caller : uint8_t { CALLER_RATE, CALLER_MAIN, CALLER_OTHER, CALLER_COUNT };
const char *const CALLER_NAMES[CALLER_COUNT] = {"rate", "main", "other"};

// Samples queued for the rate thread and not yet answered: the rate buffer
// holds 8.
const uint32_t RING = 16;
// Gyro samples are counted per decimation 1, 2, 3 and "4 or more".
const uint32_t DECIMATIONS = 4;
// A frame that leaves this long after its gyro sample is recorded by itself.
const uint32_t SLOW_US = 500;
const uint32_t SLOW_FRAMES = 8;
// The test's thread reads the threads' run times when a phase begins, which
// keeps the vehicle's threads from running for about a millisecond. Periods
// and latencies are recorded from this long after that.
const uint32_t SETTLE_US = 5000;
// Histogram bins of 10 us (up to 10.2 ms) and 5 us (up to 5.1 ms) at the
// timer's nominal 350 counts per microsecond.
const uint32_t PERIOD_BIN_TICKS = 3500;
const uint32_t LATENCY_BIN_TICKS = 1750;

struct SlowFrame {
    // The sample's time since the phase's recording began.
    uint64_t at_ticks;
    uint32_t latency_ticks;
    uint32_t to_cork_ticks;
    uint8_t main_level;
};

struct CallerStats {
    Stats period{0, PERIOD_BIN_TICKS};
    Stats latency{0, LATENCY_BIN_TICKS};
    uint32_t pushes;
    uint64_t last_push_ticks;
    uint64_t probe_ticks;
};

Baochip::RCOutput *motor_driver;
TaskHandle_t rate_task;
TaskHandle_t main_task;
uint32_t ticks_per_us;

volatile bool recording;
uint64_t recording_since_ticks;
CallerStats callers[CALLER_COUNT];

// Gyro samples, written by the timer thread.
uint64_t latest_sample_ticks;
uint64_t main_loop_sample_ticks;
uint64_t queued_ticks[RING];
uint32_t queued;
uint32_t answered;
uint32_t gyro_samples;
uint32_t samples_at_decimation[DECIMATIONS];
uint32_t samples_queued;
uint32_t samples_dropped;
uint32_t most_waiting;
uint64_t sample_probe_ticks;

// Motor pushes.
uint32_t frames_sent_seen;
uint32_t unmatched;
uint64_t cork_ticks[CALLER_COUNT];
// When the last push that sent a frame returned, and the one before it.
uint64_t return_ticks;
uint64_t return_before_ticks;
SlowFrame slow_frames[SLOW_FRAMES];
uint32_t slow_frame_count;

Caller current_caller()
{
    const TaskHandle_t self = xTaskGetCurrentTaskHandle();
    if (self == rate_task) {
        return CALLER_RATE;
    }
    if (self == main_task) {
        return CALLER_MAIN;
    }
    // Copter names its rate thread "rate".
    if (rate_task == nullptr && strcmp(pcTaskGetName(self), "rate") == 0) {
        rate_task = self;
        return CALLER_RATE;
    }
    if (main_task == nullptr && hal.scheduler->in_main_thread()) {
        main_task = self;
        return CALLER_MAIN;
    }
    return CALLER_OTHER;
}

// The gyro sample that the push of `caller` answers. The rate thread takes
// the queued samples in order, one per push; the main loop uses the sample
// that the front end published at the loop's start.
bool sample_answered(Caller caller, uint64_t &sample_ticks)
{
    if (caller == CALLER_MAIN) {
        sample_ticks = main_loop_sample_ticks;
        return sample_ticks != 0;
    }
    if (caller != CALLER_RATE) {
        return false;
    }
    if (answered == queued || queued - answered > RING) {
        unmatched++;
        answered = queued;
        return false;
    }
    sample_ticks = queued_ticks[answered % RING];
    answered++;
    return true;
}

void note_slow_frame(Caller caller, uint64_t sample_ticks, uint32_t latency_ticks)
{
    if (slow_frame_count >= SLOW_FRAMES) {
        slow_frame_count++;
        return;
    }
    SlowFrame &frame = slow_frames[slow_frame_count++];
    frame.at_ticks = sample_ticks - recording_since_ticks;
    frame.latency_ticks = latency_ticks;
    frame.to_cork_ticks = uint32_t(cork_ticks[caller] - sample_ticks);
    frame.main_level = main_task != nullptr ? uint8_t(uxTaskPriorityGet(main_task)) : 0;
}

// After a push of the driver has returned.
void note_push()
{
    const uint64_t now = port_ticks64();
    const Caller caller = current_caller();
    CallerStats &stats = callers[caller];
    const uint32_t sent = motor_driver->frames_sent();
    uint64_t sample_ticks = 0;
    const bool have_sample = sample_answered(caller, sample_ticks);
    // No frame leaves while no DShot mode is set.
    if (sent != frames_sent_seen) {
        frames_sent_seen = sent;
        return_before_ticks = return_ticks;
        return_ticks = now;
        if (recording) {
            stats.pushes++;
            if (stats.last_push_ticks >= recording_since_ticks) {
                stats.period.add(int32_t(now - stats.last_push_ticks));
            }
            stats.last_push_ticks = now;
            // Only frames whose sample is one of the phase.
            if (have_sample && sample_ticks >= recording_since_ticks) {
                const uint32_t latency_ticks = uint32_t(now - sample_ticks);
                stats.latency.add(int32_t(latency_ticks));
                if (latency_ticks > SLOW_US * ticks_per_us) {
                    note_slow_frame(caller, sample_ticks, latency_ticks);
                }
            }
        }
    }
    stats.probe_ticks += port_ticks64() - now;
}

// How long before a push returned its frame's first edge left the pins,
// from the generator's report of the frame before the last one. False when
// that report is not the one of the push before the last.
bool first_edge_before_return(int32_t &ticks)
{
    Baochip::DshotFrameTimes times;
    if (return_before_ticks == 0 ||
        motor_driver->frames_ended() + 1 != motor_driver->frames_sent() ||
        !motor_driver->last_ended_frame(times)) {
        return false;
    }
    const uint64_t prepare_ticks = uint64_t(times.prepare_clocks) * port_ticks_per_second() /
                                   motor_driver->generator_clock_hz();
    ticks = int32_t(int64_t(return_before_ticks) - int64_t(times.sent_ticks + prepare_ticks));
    // A push that this thread cut into gives no figure.
    return ticks > -int32_t(100u * ticks_per_us) && ticks < int32_t(100u * ticks_per_us);
}

// Passes every call on to the HAL's driver. The calls that the driver does
// not override keep AP_HAL::RCOutput's defaults here as there.
class ProbedRCOutput : public AP_HAL::RCOutput {
public:
    void init() override { motor_driver->init(); }
    void set_freq(uint32_t chmask, uint16_t freq_hz) override
    {
        motor_driver->set_freq(chmask, freq_hz);
    }
    uint16_t get_freq(uint8_t chan) override { return motor_driver->get_freq(chan); }
    void enable_ch(uint8_t chan) override { motor_driver->enable_ch(chan); }
    void disable_ch(uint8_t chan) override { motor_driver->disable_ch(chan); }
    void write(uint8_t chan, uint16_t period_us) override { motor_driver->write(chan, period_us); }
    void cork() override
    {
        cork_ticks[current_caller()] = port_ticks64();
        motor_driver->cork();
    }
    void push() override
    {
        motor_driver->push();
        note_push();
    }
    uint16_t read(uint8_t chan) override { return motor_driver->read(chan); }
    void read(uint16_t *period_us, uint8_t len) override { motor_driver->read(period_us, len); }
    void set_output_mode(uint32_t mask, enum output_mode mode) override
    {
        motor_driver->set_output_mode(mask, mode);
    }
    enum output_mode get_output_mode(uint32_t &mask) override
    {
        return motor_driver->get_output_mode(mask);
    }
};

ProbedRCOutput probed_rcout;

}

namespace RateProbe {

void install()
{
    if (motor_driver != nullptr) {
        return;
    }
    motor_driver = static_cast<Baochip::RCOutput *>(hal.rcout);
    ticks_per_us = port_ticks_per_second() / 1000000u;
    AP_HAL::get_HAL_mutable().rcout = &probed_rcout;
}

const Baochip::RCOutput *driver()
{
    return motor_driver;
}

void note_gyro_sample(const AP_InertialSensor &imu)
{
    const uint64_t now = port_ticks64();
    latest_sample_ticks = now;
    gyro_samples++;
#if AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED
    // What AP_InertialSensor::push_next_gyro_sample() is about to do with
    // this sample: skip it (decimation), queue it for the rate thread, or
    // drop it because the rate thread is eight samples behind. (The vehicle
    // has one IMU, so this sample is the primary gyro's, the one the rate
    // buffer takes.)
    const FastRateBuffer *buffer = imu.fast_rate_buffer;
    if (imu.fast_rate_buffer_enabled && buffer != nullptr && buffer->rate_decimation > 0) {
        const uint32_t decimation = buffer->rate_decimation;
        samples_at_decimation[MIN(decimation, DECIMATIONS) - 1]++;
        if (uint32_t(buffer->rate_decimation_count) + 1u >= decimation) {
            const uint32_t waiting = buffer->_rate_loop_gyro_window.available();
            most_waiting = MAX(most_waiting, waiting);
            if (buffer->_rate_loop_gyro_window.space() == 0) {
                samples_dropped++;
            } else {
                queued_ticks[queued % RING] = now;
                queued++;
                samples_queued++;
            }
        }
    }
#else
    (void)imu;
#endif
    sample_probe_ticks += port_ticks64() - now;
}

void note_main_loop_sample()
{
    main_loop_sample_ticks = latest_sample_ticks;
}

void begin_phase()
{
    for (CallerStats &stats : callers) {
        stats.period.reset();
        stats.latency.reset();
        stats.pushes = 0;
        stats.last_push_ticks = 0;
        stats.probe_ticks = 0;
    }
    gyro_samples = 0;
    memset(samples_at_decimation, 0, sizeof(samples_at_decimation));
    samples_queued = 0;
    samples_dropped = 0;
    most_waiting = 0;
    sample_probe_ticks = 0;
    unmatched = 0;
    slow_frame_count = 0;
    recording_since_ticks = port_ticks64() + uint64_t(SETTLE_US) * ticks_per_us;
    recording = true;
}

void end_phase(const char *name)
{
    recording = false;
    uint64_t probe_ticks = 0;
    uint32_t pushes = 0;
    for (const CallerStats &stats : callers) {
        probe_ticks += stats.probe_ticks;
        pushes += stats.pushes;
    }
    int32_t edge_before_return = 0;
    const bool edge_known = first_edge_before_return(edge_before_return);
    printf("COPTER rate_probe phase=%s ticks_per_us=%lu gyro_samples=%lu decimation_1=%lu "
           "decimation_2=%lu decimation_3=%lu decimation_more=%lu queued=%lu dropped=%lu "
           "most_waiting=%lu pushes_rate=%lu pushes_main=%lu pushes_other=%lu unmatched=%lu "
           "probe_ticks_per_push=%lu probe_ticks_per_sample=%lu slow_us=%lu slow_frames=%lu "
           "first_edge_known=%d first_edge_before_return_ticks=%ld\n",
           name, (unsigned long)ticks_per_us, (unsigned long)gyro_samples,
           (unsigned long)samples_at_decimation[0], (unsigned long)samples_at_decimation[1],
           (unsigned long)samples_at_decimation[2], (unsigned long)samples_at_decimation[3],
           (unsigned long)samples_queued, (unsigned long)samples_dropped,
           (unsigned long)most_waiting, (unsigned long)callers[CALLER_RATE].pushes,
           (unsigned long)callers[CALLER_MAIN].pushes, (unsigned long)callers[CALLER_OTHER].pushes,
           (unsigned long)unmatched, (unsigned long)(pushes != 0 ? probe_ticks / pushes : 0),
           (unsigned long)(gyro_samples != 0 ? sample_probe_ticks / gyro_samples : 0),
           (unsigned long)SLOW_US, (unsigned long)slow_frame_count, int(edge_known),
           long(edge_before_return));
    for (uint32_t i = 0; i < CALLER_OTHER; i++) {
        char fields[64];
        snprintf(fields, sizeof(fields), "phase=%s thread=%s", name, CALLER_NAMES[i]);
        callers[i].period.print("COPTER dshot_period_ticks", fields);
        callers[i].latency.print("COPTER dshot_latency_ticks", fields);
    }
    for (uint32_t i = 0; i < MIN(slow_frame_count, SLOW_FRAMES); i++) {
        const SlowFrame &frame = slow_frames[i];
        printf("COPTER slow_frame phase=%s at_us=%lu latency_ticks=%lu sample_to_cork_ticks=%lu "
               "main_level=%u\n",
               name, (unsigned long)(frame.at_ticks / ticks_per_us),
               (unsigned long)frame.latency_ticks, (unsigned long)frame.to_cork_ticks,
               unsigned(frame.main_level));
    }
}

}
