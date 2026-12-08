// Sensor front ends that ArduPilot's data abstraction layer names in a replay
// build, where sensor data arrives as log structures.

#include <AP_HAL/AP_HAL.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_RangeFinder/AP_RangeFinder.h>
#include <AP_VisualOdom/AP_VisualOdom.h>

namespace AP {

// The replay path asks the inertial sensor front end for one thing: the IMU
// position offset parameter. A zero-filled object answers "no offset" without
// linking the sensor drivers.
alignas(AP_InertialSensor) uint8_t ins_storage[sizeof(AP_InertialSensor)];
AP_InertialSensor &ins() { return *reinterpret_cast<AP_InertialSensor *>(ins_storage); }

// Not present on this vehicle.
RangeFinder *rangefinder() { return nullptr; }
AP_VisualOdom *visualodom() { return nullptr; }

}

// Unreachable without a rangefinder or visual odometry; a call stops the run.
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
