// The simulated ground station on serial0: a MAVLink peer that sends what a
// ground station and a joystick send (heartbeat, RC override, arm and mode
// commands) and reads the vehicle's telemetry at 115200 baud. The test's
// knowledge of the vehicle's state comes from that telemetry only.
#pragma once

#include <stdint.h>

namespace Sim {

// What the vehicle last reported.
struct Telemetry {
    bool heartbeat_seen;
    bool armed;
    uint32_t custom_mode;
    uint8_t system_status;
    float roll_rad, pitch_rad, yaw_rad;
    // time_boot_ms of the latest ATTITUDE and GLOBAL_POSITION_INT.
    uint32_t attitude_boot_ms;
    uint32_t position_boot_ms;
    int32_t lat_e7, lon_e7, relative_alt_mm;
    int16_t vel_n_cms, vel_e_cms, vel_d_cms;
    bool position_seen;
    uint16_t ekf_flags;
    uint16_t load_permille;
    uint32_t sensors_present, sensors_enabled, sensors_healthy;
    uint8_t gps_fix_type;
    uint8_t gps_satellites;
    uint16_t servo_us[4];
    uint16_t rc_us[4];
    uint16_t throttle_percent;
    // The last COMMAND_ACK: command and MAV_RESULT, 0xFFFF until one arrives.
    uint16_t ack_command;
    uint8_t ack_result;
    uint32_t ack_count;
    uint32_t bytes;
    uint32_t messages;
    uint32_t bad_frames;
};

extern Telemetry telemetry;

// Every 10 ms of vehicle time, with the clock stopped: takes what a 115200
// baud link carries in that time from the vehicle and sends what is due.
void gcs_service(uint32_t frame);

// One line per MAVLink message id seen, most frequent first.
void gcs_report();

}
