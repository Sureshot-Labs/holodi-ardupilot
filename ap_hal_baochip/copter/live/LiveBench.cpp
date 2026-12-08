// The live cases' own thread, in place of copter/Bench.cpp (same Bench.h).
// There is no script: whatever happens to the vehicle comes from the ground
// station on serial0. The thread
//   - sends the simulated GPS receiver's fix five times a second,
//   - accepts the stored accelerometer and compass calibration once, as the
//     scripted cases' ground station does by command (SimGCS.cpp),
//   - measures: idle time, main loop rate and the world model's cost, per
//     stretch of time in which the vehicle stayed in one mode,
//   - ends the run: after BAOCHIP_LIVE_SECONDS, or when the ground station
//     holds RC channel 8 high (an RC override; the channel has no function).
// It runs below the main loop and in the vehicle's own time, so what it and
// the world model cost is part of the load it reports.
//
// Output, one record per line, printed when the run ends (printing stops the
// processor's interrupts, which would lose bytes on the UART):
//   LIVE event    the vehicle armed, disarmed or changed mode
//   LIVE segment  the measurements of one stretch, the true state at its end
//                 and what the vehicle estimates
//   LIVE uart     the UART driver's counters
//   LIVE run      how and when the run ended

#include "Bench.h"

#include <stdio.h>

#include <AP_AHRS/AP_AHRS.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL_Baochip/HostUART.h>
#include <AP_HAL_Baochip/Scheduler.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <RC_Channel/RC_Channel.h>

#include "FreeRTOS.h"
#include "task.h"

#include "LiveWorld.h"
#include "SimUART.h"
#include "SimWorld.h"
#include "baochip_port.h"

#ifndef BAOCHIP_LIVE_SECONDS
#define BAOCHIP_LIVE_SECONDS 600
#endif

extern const AP_HAL::HAL &hal;

extern "C" {
void *_sbrk(ptrdiff_t increment);
extern char __heap_start[];
extern char __data_start[];
extern char __bss_end[];
}

namespace {

const uint32_t STACK_BYTES = 16384;
// The thread wakes ten times a second.
const uint32_t WAKE_TICKS = PORT_TICK_HZ / 10u;
const uint32_t GPS_WAKES = 2;
const uint32_t NAV_PVT_BYTES = 100;
// A stretch without a change of mode is measured in pieces of this length.
const uint32_t SEGMENT_MS = 15000;
const uint32_t ACCEPT_CALIBRATION_MS = 8000;
const uint32_t LATE_LOOP_US = 3000;
// The ground station ends the run with this RC channel above this value.
const uint8_t END_CHANNEL = 8;
const uint16_t END_PWM_US = 1800;
// What a Dabao's host passes as port_test_samples(); a twin that passes
// fewer runs that many 2.5 ms frames.
const uint32_t WHOLE_RUN_SAMPLES = 100000;

bool started;
bool calibration_accepted;
volatile uint32_t log_pages;

// Main loop periods, written by the main thread.
struct Loops {
    uint32_t count;
    uint32_t late;
    uint32_t longest_us;
};
Loops loops;
uint32_t loop_last_us;
uint32_t loops_total;

struct Mark {
    uint32_t ms;
    uint64_t ticks;
    uint64_t idle_ticks;
    Live::Cost model;
};
Mark segment_start;
bool state_known;
bool armed;
uint8_t mode;

uint32_t end_ms()
{
    if (port_test_samples() < WHOLE_RUN_SAMPLES) {
        return uint32_t(uint64_t(port_test_samples()) * 1000u / Sim::FRAME_HZ);
    }
    return uint32_t(BAOCHIP_LIVE_SECONDS) * 1000u;
}

void mark(Mark &out, uint32_t now_ms)
{
    out.ms = now_ms;
    out.ticks = port_ticks64();
    out.idle_ticks = ulTaskGetIdleRunTimeCounter();
    Live::cost(out.model);
}

long cdeg(float rad)
{
    return lrintf(degrees(rad) * 100.0f);
}

void end_segment(uint32_t now_ms)
{
    Mark now;
    mark(now, now_ms);
    taskENTER_CRITICAL();
    const Loops seen = loops;
    loops = {};
    taskEXIT_CRITICAL();
    const uint64_t ticks = now.ticks - segment_start.ticks;
    const uint32_t steps = now.model.steps - segment_start.model.steps;
    const uint64_t model_ticks = now.model.ticks - segment_start.model.ticks;
    const uint32_t ticks_per_us = port_ticks_per_second() / 1000000u;
    Live::Truth truth;
    Live::truth(truth);
    Vector3f estimate;
    bool estimate_valid;
    float estimate_rpy[3];
    {
        AP_AHRS &ahrs = AP::ahrs();
        WITH_SEMAPHORE(ahrs.get_semaphore());
        estimate_valid = ahrs.get_relative_position_NED_origin_float(estimate);
        estimate_rpy[0] = ahrs.get_roll_rad();
        estimate_rpy[1] = ahrs.get_pitch_rad();
        estimate_rpy[2] = ahrs.get_yaw_rad();
    }
    if (!estimate_valid) {
        estimate.zero();
    }
    printf("LIVE segment t_ms=%lu dur_ms=%lu armed=%d mode=%u loops=%lu over_3ms=%lu "
           "loop_max_us=%lu idle_permille=%lu model_permille=%lu model_step_ns=%lu\n",
           (unsigned long)now_ms, (unsigned long)(now_ms - segment_start.ms), int(armed),
           unsigned(mode), (unsigned long)seen.count, (unsigned long)seen.late,
           (unsigned long)seen.longest_us,
           (unsigned long)((now.idle_ticks - segment_start.idle_ticks) * 1000u / ticks),
           (unsigned long)(model_ticks * 1000u / ticks),
           (unsigned long)(steps != 0 ? model_ticks * 1000u / ticks_per_us / steps : 0));
    printf("LIVE state t_ms=%lu on_ground=%d true_ned_cm=%ld,%ld,%ld est_ned_cm=%ld,%ld,%ld "
           "est_valid=%d true_rpy_cdeg=%ld,%ld,%ld est_rpy_cdeg=%ld,%ld,%ld\n",
           (unsigned long)now_ms, int(truth.on_ground), lrintf(truth.position_m[0] * 100.0f),
           lrintf(truth.position_m[1] * 100.0f), lrintf(truth.position_m[2] * 100.0f),
           lrintf(estimate.x * 100.0f), lrintf(estimate.y * 100.0f), lrintf(estimate.z * 100.0f),
           int(estimate_valid), cdeg(truth.euler_rad[0]), cdeg(truth.euler_rad[1]),
           cdeg(truth.euler_rad[2]), cdeg(estimate_rpy[0]), cdeg(estimate_rpy[1]),
           cdeg(estimate_rpy[2]));
    segment_start = now;
}

// Looks at the vehicle: a change of mode or of arming ends the segment.
void observe(uint32_t now_ms)
{
    const bool armed_now = hal.util->get_soft_armed();
    const uint8_t mode_now = AP::vehicle()->get_mode();
    if (!state_known) {
        state_known = true;
        armed = armed_now;
        mode = mode_now;
        mark(segment_start, now_ms);
        // The loops are measured from here on: the period that ends now began
        // in setup().
        taskENTER_CRITICAL();
        loops = {};
        loop_last_us = 0;
        taskEXIT_CRITICAL();
        printf("LIVE event t_ms=%lu armed=%d mode=%u\n", (unsigned long)now_ms, int(armed),
               unsigned(mode));
        return;
    }
    const bool changed = armed_now != armed || mode_now != mode;
    if (changed || now_ms - segment_start.ms >= SEGMENT_MS) {
        end_segment(now_ms);
    }
    if (changed) {
        armed = armed_now;
        mode = mode_now;
        printf("LIVE event t_ms=%lu armed=%d mode=%u\n", (unsigned long)now_ms, int(armed),
               unsigned(mode));
    }
}

void send_gps_fix(uint32_t now_ms)
{
    // Nothing answers the driver's configuration messages.
    uint8_t discard[64];
    while (Sim::gps_port.from_vehicle.read(discard, sizeof(discard)) != 0) {
    }
    if (Sim::gps_port.to_vehicle.space() < NAV_PVT_BYTES) {
        return;
    }
    // Before the world is that old the vehicle stands where it started.
    double position_m[3];
    double velocity_ms[3];
    (void)Live::state_before(Sim::GPS_LAG_MS, position_m, velocity_ms);
    Sim::queue_gps_fix(Sim::gps_port.to_vehicle, now_ms, position_m, velocity_ms);
}

// Parameter storage starts empty, so the calibration that defaults.parm
// holds is not tied to a sensor yet: what MAV_CMD_PREFLIGHT_CALIBRATION with
// 76 does (GCS_MAVLINK::_handle_command_preflight_calibration).
void accept_calibration(uint32_t now_ms)
{
    AP::ins().force_save_calibration();
    AP::compass().force_save_calibration();
    calibration_accepted = true;
    printf("LIVE calibration_accepted t_ms=%lu\n", (unsigned long)now_ms);
}

__attribute__((noreturn)) void finish(uint32_t now_ms, const char *reason)
{
    if (state_known) {
        end_segment(now_ms);
    }
    Baochip::HostUART *uart = Baochip::HostUART::get();
    if (uart != nullptr) {
        Baochip::HostUART::Counters c;
        uart->counters(c);
        printf("LIVE uart baud=%lu actual_baud=%lu rx_bytes=%lu tx_bytes=%lu interrupts=%lu "
               "interrupt_bytes=%lu poll_bytes=%lu line_errors=%lu ring_overruns=%lu\n",
               (unsigned long)uart->get_baud_rate(), (unsigned long)c.actual_baud,
               (unsigned long)uart->get_total_rx_bytes(), (unsigned long)c.tx_bytes,
               (unsigned long)c.interrupts, (unsigned long)c.interrupt_bytes,
               (unsigned long)c.poll_bytes, (unsigned long)c.line_errors,
               (unsigned long)c.ring_overruns);
    }
    printf("LIVE run t_ms=%lu end=%s loops=%lu log_pages=%lu\n", (unsigned long)now_ms, reason,
           (unsigned long)loops_total, (unsigned long)log_pages);
    printf("COPTER memory data_and_bss_bytes=%lu heap_used_bytes=%lu heap_free_bytes=%lu\n",
           (unsigned long)(__bss_end - __data_start),
           (unsigned long)(static_cast<char *>(_sbrk(0)) - __heap_start),
           (unsigned long)hal.util->available_memory());
    printf("HALTEST end\n");
    port_exit(0);
}

void live_thread(void *)
{
    TickType_t wake = xTaskGetTickCount();
    const uint32_t last_ms = end_ms();
    for (uint32_t wakes = 1;; wakes++) {
        xTaskDelayUntil(&wake, WAKE_TICKS);
        port_progress();
        const uint32_t now_ms = AP_HAL::millis();
        if (wakes % GPS_WAKES == 0) {
            send_gps_fix(now_ms);
        }
        if (Baochip::HostUART::get() == nullptr) {
            printf("LIVE error=no_host_uart\n");
            finish(now_ms, "no_host_uart");
        }
        if (!hal.scheduler->is_system_initialized()) {
            continue;
        }
        if (!calibration_accepted && now_ms >= ACCEPT_CALIBRATION_MS) {
            accept_calibration(now_ms);
        }
        observe(now_ms);
        if (RC_Channels::get_radio_in(END_CHANNEL - 1) > END_PWM_US) {
            finish(now_ms, "rc_channel_8");
        }
        if (now_ms >= last_ms) {
            finish(now_ms, port_test_samples() < WHOLE_RUN_SAMPLES ? "samples" : "time");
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
    Live::world_start();
    printf("LIVE start end_ms=%lu tick_hz=%u gps_fix_age_ms=%lu baro_age_ms=%lu\n",
           (unsigned long)end_ms(), unsigned(PORT_TICK_HZ), (unsigned long)Sim::GPS_LAG_MS,
           (unsigned long)Sim::BARO_LAG_MS);
    // Below the main loop: its work must not hold the vehicle up.
    if (xTaskCreate(live_thread, "live", STACK_BYTES / sizeof(StackType_t), nullptr,
                    Baochip::PRIORITY_LEVEL_MAIN - 1, nullptr) != pdPASS) {
        AP_HAL::panic("no memory for the live thread");
    }
}

void note_main_loop()
{
    const uint32_t now_us = AP_HAL::micros();
    loops_total++;
    if (loop_last_us != 0) {
        const uint32_t period_us = now_us - loop_last_us;
        loops.count++;
        loops.late += period_us > LATE_LOOP_US;
        if (period_us > loops.longest_us) {
            loops.longest_us = period_us;
        }
    }
    loop_last_us = now_us;
}

void note_log_page()
{
    log_pages++;
}

}
