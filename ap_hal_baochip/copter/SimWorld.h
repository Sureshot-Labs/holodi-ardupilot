// The simulated world of the whole-vehicle test: the flight of
// harness/benches/ardupilot/common/scenario.cpp (60 s at rest, climb to 10 m,
// 40 s of circling), turned into what the sensors of a quadcopter would read.
//
// The trajectory is prescribed. Nothing the vehicle does to its motors
// changes it: the controllers run open loop.
#pragma once

#include <stdint.h>

#include <AP_HAL/utility/RingBuffer.h>
#include <AP_Math/AP_Math.h>

namespace Sim {

const uint32_t FRAME_HZ = 400;
const uint32_t FRAME_US = 1000000u / FRAME_HZ;

// How old a measurement is when the vehicle gets it. ArduPilot's EKF3 dates
// each sensor's data back by a fixed time, so the world has to deliver data
// of that age or the filter fuses it at the wrong moment.
// GPS: what the u-blox driver assumes for a receiver whose generation it
// does not know (AP_GPS_UBLOX::get_lag(), GPS_AUTO_CONFIG 0), and
// GPS1_DELAY_MS in defaults.parm.
const uint32_t GPS_LAG_MS = 220;
// Barometer: EK3_HGT_DELAY's default.
const uint32_t BARO_LAG_MS = 60;

// Sensor readings of the current frame. Written by step() with the clock
// stopped and interrupts off, so readers in any thread see one frame.
struct World {
    uint32_t frame;
    Vector3f gyro_rads;       // body rates
    Vector3f accel_mss;       // specific force, body frame
    Vector3f mag_mgauss;      // earth field, body frame
    float pressure_pa;
    float temperature_c;
    // truth, for the test's log
    float euler_rad[3];
    float pos_ned_m[3];
    float vel_ned_ms[3];
};

extern World world;

// Uniform noise in +-amplitude; one generator for all sensors.
float noise(float amplitude);

// Computes frame `frame` (double precision; call with the clock stopped).
// Every GPS1_RATE_MS (200 ms unless a case sets it) it also queues one u-blox
// NAV-PVT message for the GPS port, with the position and velocity of
// GPS_LAG_MS before.
void step(uint32_t frame, ByteBuffer &gps_to_vehicle);

// The pieces of step() that the live cases (live/LiveWorld.cpp) use with a
// world of their own.
// The earth's magnetic field at the home position: north, east, down.
Vector3f earth_field_mgauss();
// The pressure on the ground at the home position.
double ground_pressure_pa();
// Queues one u-blox NAV-PVT message for the GPS port: a fix `time_ms` after
// the start with this position and velocity (metres north, east and down of
// home), plus the receiver's noise.
void queue_gps_fix(ByteBuffer &port, uint32_t time_ms, const double pos_ned[3],
                   const double vel_ned[3]);

}
