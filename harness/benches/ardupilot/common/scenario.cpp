// A quadcopter flight: 60 s at rest, arm, climb to 10 m, then 40 s of
// circling with altitude and heading changes. The thrust axis follows the
// commanded acceleration, as on a real multirotor, so gyro and accelerometer
// are consistent with the path. The generator runs in double precision and is
// not part of any measurement.

// ArduPilot poisons the double-precision libm names unless this is set.
#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

#include "scenario.h"

#include <math.h>
#include <string.h>

#include <AP_Common/Location.h>
#include <AP_Declination/AP_Declination.h>

namespace {

const double GRAVITY = 9.80665;
const double EARTH_RADIUS = 6378137.0;
const double PI = 3.14159265358979323846;
// Bucharest; only the magnetic field model depends on the place.
const double HOME_LAT_DEG = 44.4268;
const double HOME_LNG_DEG = 26.1025;
const double HOME_ALT_M = 80.0;
const uint64_t TIME_OFFSET_US = 1000000u;

// A fix describes where the receiver was this long before it arrives; EKF3 is
// told the same and dates the fix back.
const double GPS_LAG_S = 0.1;

const uint32_t GPS_PERIOD_FRAMES = SCENARIO_LOOP_HZ / 5u;
const uint32_t BARO_PERIOD_FRAMES = SCENARIO_LOOP_HZ / 50u;
const uint32_t MAG_PERIOD_FRAMES = SCENARIO_LOOP_HZ / 100u;

uint64_t now_us = TIME_OFFSET_US;
uint32_t noise_state = 0x12345678u;

double frame_time_s(uint32_t frame) { return double(frame) / SCENARIO_LOOP_HZ; }

// Zero-mean noise with standard deviation `sigma`: sum of four uniforms.
double noise(double sigma)
{
    double sum = 0.0;
    for (int i = 0; i < 4; i++) {
        noise_state = noise_state * 1664525u + 1013904223u;
        sum += double(noise_state >> 8) / 16777216.0 - 0.5;
    }
    return sum * sigma * 1.7320508;
}

// 0 for x <= 0, 1 for x >= 1, with zero first and second derivative at both ends.
double smooth_step(double x)
{
    if (x <= 0.0) {
        return 0.0;
    }
    if (x >= 1.0) {
        return 1.0;
    }
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x));
}

void position_at(double t, double pos[3])
{
    const double climb = smooth_step((t - SCENARIO_TAKEOFF_S) / 6.0);
    const double ramp = smooth_step((t - SCENARIO_MANOEUVRE_S) / 8.0);
    const double tm = t > SCENARIO_MANOEUVRE_S ? t - SCENARIO_MANOEUVRE_S : 0.0;
    const double radius = 15.0;
    const double rate = 0.4;
    pos[0] = radius * ramp * sin(rate * tm);
    pos[1] = radius * ramp * (1.0 - cos(rate * tm));
    pos[2] = -(10.0 * climb + 2.0 * ramp * sin(0.5 * rate * tm));
}

double yaw_at(double t)
{
    const double ramp = smooth_step((t - SCENARIO_MANOEUVRE_S) / 8.0);
    const double tm = t > SCENARIO_MANOEUVRE_S ? t - SCENARIO_MANOEUVRE_S : 0.0;
    return 1.5 * ramp * sin(0.25 * tm);
}

void velocity_at(double t, double vel[3])
{
    const double h = 1e-3;
    double ahead[3];
    double behind[3];
    position_at(t + h, ahead);
    position_at(t - h, behind);
    for (int i = 0; i < 3; i++) {
        vel[i] = (ahead[i] - behind[i]) / (2.0 * h);
    }
}

// Specific force (what an accelerometer measures) in the NED frame.
void specific_force_at(double t, double force[3])
{
    const double h = 1e-3;
    double ahead[3];
    double here[3];
    double behind[3];
    position_at(t + h, ahead);
    position_at(t, here);
    position_at(t - h, behind);
    for (int i = 0; i < 3; i++) {
        force[i] = (ahead[i] - 2.0 * here[i] + behind[i]) / (h * h);
    }
    force[2] -= GRAVITY;
}

double norm3(const double v[3]) { return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// Body-to-NED rotation, rot[row][column]: thrust (-z body) along the specific
// force, x body as close to the commanded heading as that allows.
void attitude_at(double t, double rot[3][3])
{
    double force[3];
    specific_force_at(t, force);
    const double magnitude = norm3(force);
    const double z[3] = {-force[0] / magnitude, -force[1] / magnitude, -force[2] / magnitude};
    const double yaw = yaw_at(t);
    const double heading[3] = {cos(yaw), sin(yaw), 0.0};
    const double along = heading[0] * z[0] + heading[1] * z[1] + heading[2] * z[2];
    double x[3] = {heading[0] - along * z[0], heading[1] - along * z[1], heading[2] - along * z[2]};
    const double x_norm = norm3(x);
    for (int i = 0; i < 3; i++) {
        x[i] /= x_norm;
    }
    const double y[3] = {z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2],
                         z[0] * x[1] - z[1] * x[0]};
    for (int i = 0; i < 3; i++) {
        rot[i][0] = x[i];
        rot[i][1] = y[i];
        rot[i][2] = z[i];
    }
}

// Rotation over the last frame, as a rotation vector in the body frame.
void delta_angle_at(double t, double delta_angle[3])
{
    const double dt = 1.0 / SCENARIO_LOOP_HZ;
    double before[3][3];
    double after[3][3];
    attitude_at(t - dt, before);
    attitude_at(t, after);
    double delta[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            delta[i][j] = before[0][i] * after[0][j] + before[1][i] * after[1][j] +
                          before[2][i] * after[2][j];
        }
    }
    delta_angle[0] = 0.5 * (delta[2][1] - delta[1][2]);
    delta_angle[1] = 0.5 * (delta[0][2] - delta[2][0]);
    delta_angle[2] = 0.5 * (delta[1][0] - delta[0][1]);
}

void feed_imu(AP_DAL &dal, uint32_t frame)
{
    const double dt = 1.0 / SCENARIO_LOOP_HZ;
    const double t = frame_time_s(frame);

    log_RISH header;
    memset(&header, 0, sizeof(header));
    header.loop_rate_hz = SCENARIO_LOOP_HZ;
    header.loop_delta_t = float(dt);
    header.accel_count = 1;
    header.gyro_count = 1;
    dal.handle_message(header);

    double delta_angle[3];
    delta_angle_at(t, delta_angle);
    double force[3];
    specific_force_at(t - 0.5 * dt, force);

    const double gyro_sigma = 0.003;
    const double accel_sigma = 0.1;
    log_RISI sample;
    memset(&sample, 0, sizeof(sample));
    // One statement per noise draw: the order of evaluation inside an
    // argument list is up to the compiler.
    float angle[3];
    float velocity[3];
    for (int i = 0; i < 3; i++) {
        angle[i] = float(delta_angle[i] + noise(gyro_sigma) * dt);
    }
    for (int i = 0; i < 3; i++) {
        velocity[i] = float(noise(accel_sigma) * dt);
    }
    velocity[2] -= float(norm3(force) * dt);
    sample.delta_angle = Vector3f(angle[0], angle[1], angle[2]);
    sample.delta_velocity = Vector3f(velocity[0], velocity[1], velocity[2]);
    sample.delta_velocity_dt = float(dt);
    sample.delta_angle_dt = float(dt);
    sample.use_accel = 1;
    sample.use_gyro = 1;
    sample.get_delta_velocity_ret = 1;
    sample.get_delta_angle_ret = 1;
    sample.instance = 0;
    dal.handle_message(sample);
}

void feed_baro(AP_DAL &dal, uint32_t frame)
{
    double pos[3];
    position_at(frame_time_s(frame), pos);

    log_RBRH header;
    memset(&header, 0, sizeof(header));
    header.primary = 0;
    header.num_instances = 1;
    dal.handle_message(header);

    log_RBRI sample;
    memset(&sample, 0, sizeof(sample));
    sample.last_update_ms = uint32_t(now_us / 1000u);
    sample.altitude = float(-pos[2] + noise(0.1));
    sample.healthy = true;
    sample.instance = 0;
    dal.handle_message(sample);
}

void feed_gps(AP_DAL &dal, uint32_t frame)
{
    const double t = frame_time_s(frame) - GPS_LAG_S;
    double pos[3];
    double vel[3];
    position_at(t, pos);
    velocity_at(t, vel);

    log_RGPH header;
    memset(&header, 0, sizeof(header));
    header.num_sensors = 1;
    header.primary_sensor = 0;
    dal.handle_message(header);

    log_RGPI info;
    memset(&info, 0, sizeof(info));
    info.lag_sec = float(GPS_LAG_S);
    info.have_vertical_velocity = 1;
    info.horizontal_accuracy_returncode = 1;
    info.vertical_accuracy_returncode = 1;
    info.get_lag_returncode = 1;
    info.speed_accuracy_returncode = 1;
    info.status = uint8_t(AP_DAL_GPS::GPS_OK_FIX_3D);
    info.num_sats = 14;
    info.instance = 0;
    dal.handle_message(info);

    const double north = pos[0] + noise(0.3);
    const double east = pos[1] + noise(0.3);
    const double deg_per_m = 180.0 / (PI * EARTH_RADIUS);
    log_RGPJ fix;
    memset(&fix, 0, sizeof(fix));
    fix.last_message_time_ms = uint32_t(now_us / 1000u);
    float noisy_vel[3];
    for (int i = 0; i < 3; i++) {
        noisy_vel[i] = float(vel[i] + noise(0.1));
    }
    fix.velocity = Vector3f(noisy_vel[0], noisy_vel[1], noisy_vel[2]);
    fix.sacc = 0.3f;
    fix.lat = int32_t((HOME_LAT_DEG + north * deg_per_m) * 1e7);
    fix.lng = int32_t((HOME_LNG_DEG + east * deg_per_m / cos(HOME_LAT_DEG * PI / 180.0)) * 1e7);
    fix.alt = int32_t((HOME_ALT_M - pos[2] + noise(0.5)) * 100.0);
    fix.hacc = 1.0f;
    fix.vacc = 1.5f;
    fix.hdop = 80;
    fix.instance = 0;
    dal.handle_message(fix);
}

void feed_compass(AP_DAL &dal, uint32_t frame)
{
    static Vector3f earth_field_mgauss;
    static float declination_rad;
    static bool have_field;
    if (!have_field) {
        const Location home(int32_t(HOME_LAT_DEG * 1e7), int32_t(HOME_LNG_DEG * 1e7),
                            int32_t(HOME_ALT_M * 100.0), Location::AltFrame::ABSOLUTE);
        earth_field_mgauss = AP_Declination::get_earth_field_ga(home) * 1000.0f;
        declination_rad =
            radians(AP_Declination::get_declination(float(HOME_LAT_DEG), float(HOME_LNG_DEG)));
        have_field = true;
    }

    log_RMGH header;
    memset(&header, 0, sizeof(header));
    header.declination = declination_rad;
    header.available = true;
    header.count = 1;
    header.auto_declination_enabled = true;
    header.num_enabled = 1;
    header.consistent = true;
    header.first_usable = 0;
    dal.handle_message(header);

    double rot[3][3];
    attitude_at(frame_time_s(frame), rot);
    const double earth[3] = {earth_field_mgauss.x, earth_field_mgauss.y, earth_field_mgauss.z};
    double body[3];
    for (int i = 0; i < 3; i++) {
        body[i] = rot[0][i] * earth[0] + rot[1][i] * earth[1] + rot[2][i] * earth[2] + noise(2.0);
    }
    log_RMGI sample;
    memset(&sample, 0, sizeof(sample));
    sample.last_update_usec = uint32_t(now_us);
    sample.field = Vector3f(float(body[0]), float(body[1]), float(body[2]));
    sample.use_for_yaw = true;
    sample.healthy = true;
    sample.instance = 0;
    dal.handle_message(sample);
}

void feed_frame_header(AP_DAL &dal, uint32_t frame)
{
    const double t = frame_time_s(frame);

    log_RFRH header;
    memset(&header, 0, sizeof(header));
    header.time_us = now_us;
    header.time_flying_ms = t > SCENARIO_TAKEOFF_S ? uint32_t((t - SCENARIO_TAKEOFF_S) * 1000.0) : 0;
    dal.handle_message(header);

    log_RFRN state;
    memset(&state, 0, sizeof(state));
    state.lat = int32_t(HOME_LAT_DEG * 1e7);
    state.lng = int32_t(HOME_LNG_DEG * 1e7);
    state.alt = int32_t(HOME_ALT_M * 100.0);
    state.EAS2TAS = 1.0f;
    state.available_memory = 1024 * 1024;
    state.vehicle_class = uint8_t(AP_DAL::VehicleClass::COPTER);
    state.ekf_type = 3;
    state.armed = t >= SCENARIO_ARM_S;
    dal.handle_message(state);
}

}

uint64_t scenario_time_us(void) { return now_us; }

void scenario_set_time(uint32_t frame)
{
    now_us = TIME_OFFSET_US + uint64_t(frame) * SCENARIO_FRAME_US;
}

bool scenario_feed(AP_DAL &dal, uint32_t frame)
{
    if (frame_time_s(frame) >= SCENARIO_END_S) {
        return false;
    }
    scenario_set_time(frame);
    feed_frame_header(dal, frame);
    feed_imu(dal, frame);
    if (frame % BARO_PERIOD_FRAMES == 0) {
        feed_baro(dal, frame);
    }
    if (frame % GPS_PERIOD_FRAMES == 0) {
        feed_gps(dal, frame);
    }
    if (frame % MAG_PERIOD_FRAMES == 0) {
        feed_compass(dal, frame);
    }
    return true;
}

void scenario_truth_at(uint32_t frame, scenario_truth &truth)
{
    const double t = frame_time_s(frame);
    position_at(t, truth.pos_ned);
    velocity_at(t, truth.vel_ned);
    double rot[3][3];
    attitude_at(t, rot);
    truth.euler[0] = atan2(rot[2][1], rot[2][2]);
    truth.euler[1] = -asin(rot[2][0]);
    truth.euler[2] = atan2(rot[1][0], rot[0][0]);
    double delta_angle[3];
    delta_angle_at(t, delta_angle);
    for (int i = 0; i < 3; i++) {
        truth.body_rates[i] = delta_angle[i] * SCENARIO_LOOP_HZ;
    }
    double force[3];
    specific_force_at(t, force);
    truth.thrust_accel = norm3(force);
}
