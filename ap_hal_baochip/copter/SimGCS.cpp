// See SimGCS.h.

#include "SimGCS.h"

#include <stdio.h>
#include <string.h>

#include <GCS_MAVLink/GCS_MAVLink.h>

#include "Bench.h"
#include "SimUART.h"
#include "SimWorld.h"
#include "scenario.h"

namespace {

const uint8_t GCS_SYSTEM = 255;
const uint8_t GCS_COMPONENT = MAV_COMP_ID_MISSIONPLANNER;
const uint8_t VEHICLE_SYSTEM = 1;
const uint8_t VEHICLE_COMPONENT = 1;
// 115200 baud, 10 bits per byte, per 10 ms.
const uint32_t LINK_BYTES_PER_SERVICE = 115;
const uint32_t SERVICE_FRAMES = Sim::FRAME_HZ / 100u;
const uint32_t FORCE_ARM_MAGIC = 21196;
const uint32_t MAX_MESSAGE_IDS = 48;
// Copter streams nothing until a ground station asks. This one asks for
// every stream at 4 Hz, MAVProxy's default.
const uint16_t STREAM_RATE_HZ = 4;

// The pilot. Times are seconds of the scenario (scenario.h).
// Parameter storage starts empty, so the accelerometer and compass
// calibration that defaults.parm holds is not tied to a sensor yet. The
// ground station accepts it as valid, which is ArduPilot's procedure after a
// full parameter erase (MAV_CMD_PREFLIGHT_CALIBRATION with 76).
const float ACCEPT_CALIBRATION_S = 8.0f;
const float ACCEPT_CALIBRATION_MAGIC = 76.0f;
const float RC_START_S = 50.0f;
const float ARM_S = float(SCENARIO_ARM_S);
const float FORCE_ARM_S = ARM_S + 0.5f;
const float TAKEOFF_S = float(SCENARIO_TAKEOFF_S);
const float LOITER_S = 88.0f;
#if BAOCHIP_SIM_AUTO
// The `-auto` cases: a waypoint mission is uploaded on the ground, between
// two measured phases, and at LOITER_S the ground station switches to Auto
// instead of Loiter.
const float MISSION_UPLOAD_S = 40.0f;
// Eight waypoints 10 m up on the circle that the prescribed flight flies
// (scenario.cpp: radius 15 m, centre 15 m east of home), then a jump back to
// the first one for ever. Item 0 is home, which the vehicle overwrites.
const uint16_t MISSION_WAYPOINTS = 8;
const uint16_t MISSION_ITEMS = MISSION_WAYPOINTS + 2;
const float CIRCLE_RADIUS_M = 15.0f;
const float CIRCLE_EAST_M = 15.0f;
const float MISSION_ALT_M = 10.0f;
// Home as in SimWorld.cpp, in 1e-7 degrees, and 1e-7 degrees of latitude per
// metre (6378137 m earth radius).
const int32_t HOME_LAT_E7 = 444268000;
const int32_t HOME_LNG_E7 = 261025000;
const float LAT_E7_PER_M = 89.83153f;
#endif
// Stick deflection that asks for these: Copter's defaults (ANGLE_MAX 30 deg,
// PILOT_Y_RATE 202.5 deg/s without expo) with RCn_MIN/TRIM/MAX 1100/1500/1900.
const float FULL_STICK_ANGLE_RAD = radians(30.0f);
const float FULL_STICK_YAW_RATE_RADS = radians(202.5f);
// Copter's dead zone on roll, pitch and yaw (Copter::default_dead_zones()).
const float STICK_DEAD_ZONE_US = 20.0f;
const float STICK_TRIM_US = 1500.0f;
const float STICK_TRAVEL_US = 400.0f;

mavlink_status_t tx_status;
mavlink_message_t rx_message;
mavlink_status_t rx_status;
bool calibration_sent;
bool arm_sent;
bool force_arm_sent;
bool loiter_sent;
#if BAOCHIP_SIM_AUTO
bool mission_sent;
#endif
// The second telemetry port's far end: bytes it may still take, in
// thousandths, at the port's baud rate (10 bits a byte).
uint32_t telem2_credit;
uint32_t telem2_bytes;
uint32_t stream_requests;
uint32_t first_heartbeat_frame;

struct {
    uint32_t id;
    uint32_t count;
    uint32_t bytes;
} seen[MAX_MESSAGE_IDS];
uint32_t seen_ids;

unsigned long now_ms()
{
    return (unsigned long)(uint64_t(Sim::world.frame) * 1000u / Sim::FRAME_HZ);
}

void send(const mavlink_message_t &message)
{
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    const uint16_t length = mavlink_msg_to_send_buffer(buffer, &message);
    if (Sim::gcs_port.to_vehicle.space() >= length) {
        Sim::gcs_port.to_vehicle.write(buffer, length);
    }
}

void send_heartbeat()
{
    mavlink_message_t message;
    mavlink_msg_heartbeat_pack_status(GCS_SYSTEM, GCS_COMPONENT, &tx_status, &message, MAV_TYPE_GCS,
                                      MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    send(message);
}

void send_stream_request()
{
    mavlink_message_t message;
    mavlink_msg_request_data_stream_pack_status(GCS_SYSTEM, GCS_COMPONENT, &tx_status, &message,
                                                VEHICLE_SYSTEM, VEHICLE_COMPONENT,
                                                MAV_DATA_STREAM_ALL, STREAM_RATE_HZ, 1);
    send(message);
    printf("COPTER gcs_stream_request t_ms=%lu rate_hz=%u\n", now_ms(), unsigned(STREAM_RATE_HZ));
}

void send_command(uint16_t command, float param1, float param2, float param5 = 0.0f)
{
    mavlink_message_t message;
    mavlink_msg_command_long_pack_status(GCS_SYSTEM, GCS_COMPONENT, &tx_status, &message,
                                         VEHICLE_SYSTEM, VEHICLE_COMPONENT, command, 0, param1,
                                         param2, 0.0f, 0.0f, param5, 0.0f, 0.0f);
    send(message);
    printf("COPTER gcs_command t_ms=%lu id=%u param1=%ld param2=%ld param5=%ld\n", now_ms(),
           unsigned(command), long(param1), long(param2), long(param5));
}

// The stick position that RC_Channel::norm_input_dz() reads as `fraction` of
// full deflection: the channel is dead for 20 us either side of trim and
// linear from there to its end.
uint16_t stick(float fraction)
{
    const float limited = constrain_float(fraction, -1.0f, 1.0f);
    if (is_zero(limited)) {
        return uint16_t(STICK_TRIM_US);
    }
    const float travel =
        STICK_DEAD_ZONE_US + (STICK_TRAVEL_US - STICK_DEAD_ZONE_US) * fabsf(limited);
    return uint16_t(lrintf(STICK_TRIM_US + (limited > 0.0f ? travel : -travel)));
}

// Sticks that ask for the roll, pitch and yaw rate the prescribed flight has
// at this moment: the inverse of Copter's stick mapping (the dead zone above
// and rc_input_to_roll_pitch_rad(), which takes the roll stick as the
// thrust vector's tilt and not as the Euler angle).
void send_rc_override(float time_s)
{
    const Sim::World &world = Sim::world;
    const float roll_stick_rad = atanf(tanf(world.euler_rad[0]) / cosf(world.euler_rad[1]));
    const uint16_t roll = stick(roll_stick_rad / FULL_STICK_ANGLE_RAD);
    const uint16_t pitch = stick(world.euler_rad[1] / FULL_STICK_ANGLE_RAD);
    const uint16_t throttle = time_s < TAKEOFF_S ? 1100 : 1500;
    const uint16_t yaw = stick(world.gyro_rads.z / FULL_STICK_YAW_RATE_RADS);
    mavlink_message_t message;
    // Channels 5 to 8 centred; 9 to 18 are left alone (0).
    mavlink_msg_rc_channels_override_pack_status(
        GCS_SYSTEM, GCS_COMPONENT, &tx_status, &message, VEHICLE_SYSTEM, VEHICLE_COMPONENT, roll,
        pitch, throttle, yaw, 1500, 1500, 1500, 1500, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    send(message);
}

#if BAOCHIP_SIM_AUTO
void send_mission_count()
{
    mavlink_message_t message;
    mavlink_msg_mission_count_pack_status(GCS_SYSTEM, GCS_COMPONENT, &tx_status, &message,
                                          VEHICLE_SYSTEM, VEHICLE_COMPONENT, MISSION_ITEMS,
                                          MAV_MISSION_TYPE_MISSION);
    send(message);
    printf("COPTER gcs_mission t_ms=%lu items=%u\n", now_ms(), unsigned(MISSION_ITEMS));
}

void send_mission_item(uint16_t seq)
{
    uint16_t command = MAV_CMD_NAV_WAYPOINT;
    uint8_t frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
    float param1 = 0.0f;
    float param2 = 0.0f;
    float north_m = 0.0f;
    float east_m = 0.0f;
    float alt_m = MISSION_ALT_M;
    if (seq == 0) {
        frame = MAV_FRAME_GLOBAL_INT;
        alt_m = 0.0f;
    } else if (seq <= MISSION_WAYPOINTS) {
        const float angle = 2.0f * M_PI * float(seq - 1) / float(MISSION_WAYPOINTS);
        north_m = CIRCLE_RADIUS_M * sinf(angle);
        east_m = CIRCLE_EAST_M - CIRCLE_RADIUS_M * cosf(angle);
    } else {
        command = MAV_CMD_DO_JUMP;
        frame = MAV_FRAME_MISSION;
        param1 = 1.0f;
        param2 = -1.0f;
    }
    const bool jump = command == MAV_CMD_DO_JUMP;
    const int32_t lat = jump ? 0 : HOME_LAT_E7 + int32_t(lrintf(north_m * LAT_E7_PER_M));
    const int32_t lng = jump ? 0
                             : HOME_LNG_E7 + int32_t(lrintf(east_m * LAT_E7_PER_M /
                                                            cosf(radians(HOME_LAT_E7 * 1e-7f))));
    mavlink_message_t message;
    mavlink_msg_mission_item_int_pack_status(
        GCS_SYSTEM, GCS_COMPONENT, &tx_status, &message, VEHICLE_SYSTEM, VEHICLE_COMPONENT, seq,
        frame, command, 0, 1, param1, param2, 0.0f, 0.0f, lat, lng, alt_m,
        MAV_MISSION_TYPE_MISSION);
    send(message);
}
#endif

void count_message(uint32_t id, uint32_t bytes)
{
    for (uint32_t i = 0; i < seen_ids; i++) {
        if (seen[i].id == id) {
            seen[i].count++;
            seen[i].bytes += bytes;
            return;
        }
    }
    if (seen_ids < MAX_MESSAGE_IDS) {
        seen[seen_ids].id = id;
        seen[seen_ids].count = 1;
        seen[seen_ids].bytes = bytes;
        seen_ids++;
    }
}

void handle(const mavlink_message_t &message, uint32_t frame)
{
    Sim::Telemetry &t = Sim::telemetry;
    switch (message.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
        mavlink_heartbeat_t heartbeat;
        mavlink_msg_heartbeat_decode(&message, &heartbeat);
        const bool armed = (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
        if (!t.heartbeat_seen || armed != t.armed || heartbeat.custom_mode != t.custom_mode) {
            printf("COPTER heartbeat t_ms=%lu armed=%d custom_mode=%lu system_status=%u\n",
                   (unsigned long)(uint64_t(frame) * 1000u / Sim::FRAME_HZ), int(armed),
                   (unsigned long)heartbeat.custom_mode, unsigned(heartbeat.system_status));
        }
        if (!t.heartbeat_seen) {
            first_heartbeat_frame = frame;
        }
        t.heartbeat_seen = true;
        t.armed = armed;
        t.custom_mode = heartbeat.custom_mode;
        t.system_status = heartbeat.system_status;
        break;
    }
    case MAVLINK_MSG_ID_STATUSTEXT: {
        mavlink_statustext_t text;
        mavlink_msg_statustext_decode(&message, &text);
        char line[sizeof(text.text) + 1];
        memcpy(line, text.text, sizeof(text.text));
        line[sizeof(text.text)] = '\0';
        printf("COPTER text t_ms=%lu severity=%u %s\n",
               (unsigned long)(uint64_t(frame) * 1000u / Sim::FRAME_HZ), unsigned(text.severity),
               line);
        break;
    }
    case MAVLINK_MSG_ID_COMMAND_ACK: {
        mavlink_command_ack_t ack;
        mavlink_msg_command_ack_decode(&message, &ack);
        t.ack_command = ack.command;
        t.ack_result = ack.result;
        t.ack_count++;
        printf("COPTER ack t_ms=%lu command=%u result=%u\n",
               (unsigned long)(uint64_t(frame) * 1000u / Sim::FRAME_HZ), unsigned(ack.command),
               unsigned(ack.result));
        break;
    }
    case MAVLINK_MSG_ID_ATTITUDE: {
        mavlink_attitude_t attitude;
        mavlink_msg_attitude_decode(&message, &attitude);
        t.roll_rad = attitude.roll;
        t.pitch_rad = attitude.pitch;
        t.yaw_rad = attitude.yaw;
        t.attitude_boot_ms = attitude.time_boot_ms;
        Bench::note_attitude(frame);
        break;
    }
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
        mavlink_global_position_int_t position;
        mavlink_msg_global_position_int_decode(&message, &position);
        t.lat_e7 = position.lat;
        t.lon_e7 = position.lon;
        t.relative_alt_mm = position.relative_alt;
        t.vel_n_cms = position.vx;
        t.vel_e_cms = position.vy;
        t.vel_d_cms = position.vz;
        t.position_boot_ms = position.time_boot_ms;
        t.position_seen = true;
        Bench::note_position(frame);
        break;
    }
    case MAVLINK_MSG_ID_EKF_STATUS_REPORT: {
        mavlink_ekf_status_report_t ekf;
        mavlink_msg_ekf_status_report_decode(&message, &ekf);
        t.ekf_flags = ekf.flags;
        break;
    }
    case MAVLINK_MSG_ID_SYS_STATUS: {
        mavlink_sys_status_t status;
        mavlink_msg_sys_status_decode(&message, &status);
        t.load_permille = status.load;
        t.sensors_present = status.onboard_control_sensors_present;
        t.sensors_enabled = status.onboard_control_sensors_enabled;
        t.sensors_healthy = status.onboard_control_sensors_health;
        break;
    }
    case MAVLINK_MSG_ID_GPS_RAW_INT: {
        mavlink_gps_raw_int_t gps;
        mavlink_msg_gps_raw_int_decode(&message, &gps);
        t.gps_fix_type = gps.fix_type;
        t.gps_satellites = gps.satellites_visible;
        break;
    }
    case MAVLINK_MSG_ID_SERVO_OUTPUT_RAW: {
        mavlink_servo_output_raw_t servo;
        mavlink_msg_servo_output_raw_decode(&message, &servo);
        t.servo_us[0] = servo.servo1_raw;
        t.servo_us[1] = servo.servo2_raw;
        t.servo_us[2] = servo.servo3_raw;
        t.servo_us[3] = servo.servo4_raw;
        break;
    }
    case MAVLINK_MSG_ID_RC_CHANNELS: {
        mavlink_rc_channels_t rc;
        mavlink_msg_rc_channels_decode(&message, &rc);
        t.rc_us[0] = rc.chan1_raw;
        t.rc_us[1] = rc.chan2_raw;
        t.rc_us[2] = rc.chan3_raw;
        t.rc_us[3] = rc.chan4_raw;
        break;
    }
#if BAOCHIP_SIM_AUTO
    case MAVLINK_MSG_ID_MISSION_REQUEST: {
        mavlink_mission_request_t request;
        mavlink_msg_mission_request_decode(&message, &request);
        send_mission_item(request.seq);
        break;
    }
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {
        mavlink_mission_request_int_t request;
        mavlink_msg_mission_request_int_decode(&message, &request);
        send_mission_item(request.seq);
        break;
    }
    case MAVLINK_MSG_ID_MISSION_ACK: {
        mavlink_mission_ack_t ack;
        mavlink_msg_mission_ack_decode(&message, &ack);
        printf("COPTER mission_ack t_ms=%lu result=%u\n",
               (unsigned long)(uint64_t(frame) * 1000u / Sim::FRAME_HZ), unsigned(ack.type));
        break;
    }
#endif
    case MAVLINK_MSG_ID_VFR_HUD: {
        mavlink_vfr_hud_t hud;
        mavlink_msg_vfr_hud_decode(&message, &hud);
        t.throttle_percent = hud.throttle;
        break;
    }
    default:
        break;
    }
}

// The second telemetry port: its far end takes what the port's baud rate
// carries in 10 ms and throws it away.
void drain_telem2()
{
    telem2_credit += Sim::telem2_port.get_baud_rate();
    uint8_t buffer[128];
    uint32_t want = telem2_credit / 1000u;
    telem2_credit %= 1000u;
    while (want > 0) {
        const uint32_t chunk = want < sizeof(buffer) ? want : uint32_t(sizeof(buffer));
        const uint32_t got = Sim::telem2_port.from_vehicle.read(buffer, chunk);
        if (got == 0) {
            break;
        }
        telem2_bytes += got;
        want -= got;
    }
}

void receive()
{
    uint8_t buffer[LINK_BYTES_PER_SERVICE];
    const uint32_t length = Sim::gcs_port.from_vehicle.read(buffer, sizeof(buffer));
    Sim::telemetry.bytes += length;
    for (uint32_t i = 0; i < length; i++) {
        mavlink_message_t message;
        mavlink_status_t status;
        const uint8_t framing =
            mavlink_frame_char_buffer(&rx_message, &rx_status, buffer[i], &message, &status);
        if (framing == MAVLINK_FRAMING_OK) {
            Sim::telemetry.messages++;
            count_message(message.msgid, uint32_t(message.len) + MAVLINK_NUM_NON_PAYLOAD_BYTES);
            handle(message, Sim::world.frame);
        } else if (framing != MAVLINK_FRAMING_INCOMPLETE) {
            Sim::telemetry.bad_frames++;
        }
    }
}

}

namespace Sim {

Telemetry telemetry;

void gcs_service(uint32_t frame)
{
    const uint32_t service = frame / SERVICE_FRAMES;
    const float time_s = float(frame) / float(FRAME_HZ);
    receive();
    drain_telem2();
    if (service % 100u == 0) {
        send_heartbeat();
    }
    // Once when the vehicle is first heard, and again two seconds later in
    // case it was not listening yet.
    if (telemetry.heartbeat_seen &&
        frame >= first_heartbeat_frame + stream_requests * 2u * FRAME_HZ && stream_requests < 2) {
        stream_requests++;
        send_stream_request();
    }
    if (time_s >= ACCEPT_CALIBRATION_S && !calibration_sent) {
        calibration_sent = true;
        send_command(MAV_CMD_PREFLIGHT_CALIBRATION, 0.0f, ACCEPT_CALIBRATION_MAGIC,
                     ACCEPT_CALIBRATION_MAGIC);
    }
    // 20 Hz, as a joystick on a ground station.
    if (time_s >= RC_START_S && service % 5u == 0) {
        send_rc_override(time_s);
    }
    if (time_s >= ARM_S && !arm_sent) {
        arm_sent = true;
        send_command(MAV_CMD_COMPONENT_ARM_DISARM, 1.0f, 0.0f);
    }
    // A vehicle that refuses to arm is armed past its checks, and the log says so.
    if (time_s >= FORCE_ARM_S && !force_arm_sent && !telemetry.armed) {
        force_arm_sent = true;
        printf("COPTER forced_arm t_ms=%lu reason=arming_checks_refused\n", now_ms());
        send_command(MAV_CMD_COMPONENT_ARM_DISARM, 1.0f, float(FORCE_ARM_MAGIC));
    }
#if BAOCHIP_SIM_AUTO
    if (time_s >= MISSION_UPLOAD_S && !mission_sent) {
        mission_sent = true;
        send_mission_count();
    }
    const float flight_mode = float(COPTER_MODE_AUTO);
#else
    const float flight_mode = float(COPTER_MODE_LOITER);
#endif
    if (time_s >= LOITER_S && !loiter_sent) {
        loiter_sent = true;
        send_command(MAV_CMD_DO_SET_MODE, float(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), flight_mode);
    }
}

void gcs_report()
{
    printf("COPTER mavlink_out bytes=%lu messages=%lu bad_frames=%lu\n",
           (unsigned long)telemetry.bytes, (unsigned long)telemetry.messages,
           (unsigned long)telemetry.bad_frames);
    if (Sim::telem2_port.is_initialized()) {
        printf("COPTER telem2_out bytes=%lu baud=%lu\n", (unsigned long)telem2_bytes,
               (unsigned long)Sim::telem2_port.get_baud_rate());
    }
    for (uint32_t i = 0; i < seen_ids; i++) {
        printf("COPTER mavlink_message id=%lu count=%lu bytes=%lu\n", (unsigned long)seen[i].id,
               (unsigned long)seen[i].count, (unsigned long)seen[i].bytes);
    }
}

}
