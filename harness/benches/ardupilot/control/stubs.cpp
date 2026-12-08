// Stand-ins for the vehicle parts that the attitude controller and the motor
// mixer reach but that are outside this benchmark.

#define private public
#define protected public
#include <AP_AHRS/AP_AHRS.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Scheduler/AP_Scheduler.h>
#undef private
#undef protected

#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Notify/AP_Notify.h>
#include <RC_Channel/RC_Channel.h>

#include "scenario.h"

// The estimator, the inertial sensor front end, the scheduler and the battery
// monitor are only read for their latest results here. Zero-filled objects
// hold those results without linking the estimator, the sensor drivers and
// the task scheduler; main.cpp fills in attitude and gyro every frame.
alignas(AP_AHRS) static uint8_t ahrs_storage[sizeof(AP_AHRS)];
alignas(AP_InertialSensor) static uint8_t ins_storage[sizeof(AP_InertialSensor)];
alignas(AP_Scheduler) static uint8_t scheduler_storage[sizeof(AP_Scheduler)];
alignas(AP_BattMonitor) static uint8_t battery_storage[sizeof(AP_BattMonitor)];

AP_AHRS &bench_ahrs()
{
    AP_AHRS *ahrs = reinterpret_cast<AP_AHRS *>(ahrs_storage);
    AP_AHRS::_singleton = ahrs;
    return *ahrs;
}

AP_InertialSensor &bench_ins() { return *reinterpret_cast<AP_InertialSensor *>(ins_storage); }

namespace AP {

AP_InertialSensor &ins() { return bench_ins(); }

AP_Scheduler &scheduler()
{
    AP_Scheduler *scheduler = reinterpret_cast<AP_Scheduler *>(scheduler_storage);
    scheduler->perf_info.filtered_loop_time = 1.0f / SCENARIO_LOOP_HZ;
    return *scheduler;
}

AP_BattMonitor &battery() { return *reinterpret_cast<AP_BattMonitor *>(battery_storage); }

}

// A 4S pack with no current sensor.
float AP_BattMonitor::voltage(uint8_t) const { return 15.8f; }
float AP_BattMonitor::voltage_resting_estimate(uint8_t) const { return 15.8f; }
bool AP_BattMonitor::current_amps(float &, const uint8_t) const { return false; }

struct AP_Notify::notify_flags_and_values_type AP_Notify::flags;

void AP_BoardConfig::config_error(const char *reason, ...)
{
    AP_HAL::panic("config error: %s", reason);
}

// Radio passthrough to servo outputs is not configured; a call stops the run.
RC_Channels &rc() { AP_HAL::panic("rc() called"); }
float RC_Channel::norm_input_dz() const { AP_HAL::panic("RC_Channel::norm_input_dz() called"); }
float RC_Channel::norm_input_ignore_trim() const
{
    AP_HAL::panic("RC_Channel::norm_input_ignore_trim() called");
}
