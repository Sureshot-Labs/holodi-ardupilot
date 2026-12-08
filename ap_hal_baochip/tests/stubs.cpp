// Stand-ins for the vehicle parts that the attitude controller, the motor
// mixer and EKF3's data layer reach but that are outside this test. They are
// those of harness/benches/ardupilot/{control,ekf3,imu}/stubs.cpp, without
// the inertial sensor stand-in: here the real front end runs.

#define private public
#define protected public
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Scheduler/AP_Scheduler.h>
#undef private
#undef protected

#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Notify/AP_Notify.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <AP_VisualOdom/AP_VisualOdom.h>
#include <RC_Channel/RC_Channel.h>

#include "scenario.h"

// The attitude estimator, the task scheduler and the battery monitor are only
// read for their latest results. Zero-filled objects hold those results;
// vehicle.cpp fills in the attitude every frame.
alignas(AP_AHRS) static uint8_t ahrs_storage[sizeof(AP_AHRS)];
alignas(AP_Scheduler) static uint8_t scheduler_storage[sizeof(AP_Scheduler)];
alignas(AP_BattMonitor) static uint8_t battery_storage[sizeof(AP_BattMonitor)];

AP_AHRS &bench_ahrs()
{
    AP_AHRS *ahrs = reinterpret_cast<AP_AHRS *>(ahrs_storage);
    AP_AHRS::_singleton = ahrs;
    return *ahrs;
}

namespace AP {

AP_Scheduler &scheduler()
{
    AP_Scheduler *scheduler = reinterpret_cast<AP_Scheduler *>(scheduler_storage);
    scheduler->perf_info.filtered_loop_time = 1.0f / SCENARIO_LOOP_HZ;
    return *scheduler;
}

AP_BattMonitor &battery() { return *reinterpret_cast<AP_BattMonitor *>(battery_storage); }

// Not present on this vehicle.
RangeFinder *rangefinder() { return nullptr; }
AP_VisualOdom *visualodom() { return nullptr; }

}

// A 4S pack with no current sensor.
float AP_BattMonitor::voltage(uint8_t) const { return 15.8f; }
float AP_BattMonitor::voltage_resting_estimate(uint8_t) const { return 15.8f; }
bool AP_BattMonitor::current_amps(float &, const uint8_t) const { return false; }

struct AP_Notify::notify_flags_and_values_type AP_Notify::flags;
struct AP_Notify::notify_events_type AP_Notify::events;

void AP_BoardConfig::config_error(const char *reason, ...)
{
    AP_HAL::panic("config error: %s", reason);
}

// Unreachable in this test; a call stops the run.
RC_Channels &rc() { AP_HAL::panic("rc() called"); }
float RC_Channel::norm_input_dz() const { AP_HAL::panic("RC_Channel::norm_input_dz() called"); }
float RC_Channel::norm_input_ignore_trim() const
{
    AP_HAL::panic("RC_Channel::norm_input_ignore_trim() called");
}

float RangeFinder::max_distance_orient(enum Rotation) const
{
    AP_HAL::panic("RangeFinder::max_distance_orient() called");
}

float RangeFinder::ground_clearance_orient(enum Rotation) const
{
    AP_HAL::panic("RangeFinder::ground_clearance_orient() called");
}

void AP_VisualOdom::align_position_to_ahrs(bool, bool)
{
    AP_HAL::panic("AP_VisualOdom::align_position_to_ahrs() called");
}
