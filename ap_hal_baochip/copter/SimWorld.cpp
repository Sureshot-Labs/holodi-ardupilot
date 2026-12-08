// See SimWorld.h. Double precision on purpose: this is the world, not the
// vehicle, and it runs with the vehicle's clock stopped.

#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

#include "SimWorld.h"

#include <math.h>
#include <string.h>

#include <AP_Common/Location.h>
#include <AP_Declination/AP_Declination.h>
#include <AP_Param/AP_Param.h>

#include "scenario.h"

namespace {

// As in scenario.cpp.
const double EARTH_RADIUS = 6378137.0;
const double PI = 3.14159265358979323846;
const double HOME_LAT_DEG = 44.4268;
const double HOME_LNG_DEG = 26.1025;
const double HOME_ALT_M = 80.0;
// The receiver sends a fix every GPS1_RATE_MS (200 ms, 5 Hz, unless a case
// sets it): the rate a receiver would have been configured to. Read once, at
// the first frame; parameters are loaded by then.
const uint32_t GPS_DEFAULT_RATE_MS = 200;
const uint32_t GPS_MIN_RATE_MS = 50;
uint32_t gps_period_frames;
const uint32_t GPS_LAG_FRAMES = Sim::GPS_LAG_MS * Sim::FRAME_HZ / 1000u;
const uint32_t BARO_LAG_FRAMES = Sim::BARO_LAG_MS * Sim::FRAME_HZ / 1000u;
// The height of the latest frames, for the barometer's delay.
const uint32_t HEIGHT_HISTORY = 32;
double height_history_m[HEIGHT_HISTORY];
// AP_Baro::get_altitude_difference_simple(), the formula of this build
// (AP_BARO_1976_STANDARD_ATMOSPHERE_ENABLED is 0), with the ground
// temperature the barometer reports.
const double BARO_TEMPERATURE_C = 25.0;
const double BARO_METRES_PER_KELVIN = 153.8462;
const double BARO_EXPONENT = 0.190259;

Vector3f earth_field;
bool have_earth_field;

// u-blox NAV-PVT, the one message AP_GPS_UBLOX needs for a fix.
struct PACKED NavPvt {
    uint32_t itow;
    uint16_t year;
    uint8_t month, day, hour, min, sec;
    uint8_t valid;
    uint32_t t_acc;
    int32_t nano;
    uint8_t fix_type;
    uint8_t flags;
    uint8_t flags2;
    uint8_t num_sv;
    int32_t lon, lat;
    int32_t h_ellipsoid, h_msl;
    uint32_t h_acc, v_acc;
    int32_t vel_n, vel_e, vel_d, gspeed;
    int32_t head_mot;
    uint32_t s_acc;
    uint32_t head_acc;
    uint16_t p_dop;
    uint8_t flags3;
    uint8_t reserved1[5];
    int32_t head_veh;
    int16_t mag_dec;
    uint16_t mag_acc;
};

void queue_ubx(ByteBuffer &port, uint8_t msg_class, uint8_t msg_id, const uint8_t *payload,
               uint16_t length)
{
    const uint8_t header[6] = {0xB5, 0x62, msg_class, msg_id, uint8_t(length & 0xFF),
                               uint8_t(length >> 8)};
    uint8_t ck_a = 0;
    uint8_t ck_b = 0;
    for (uint32_t i = 2; i < sizeof(header); i++) {
        ck_a += header[i];
        ck_b += ck_a;
    }
    for (uint32_t i = 0; i < length; i++) {
        ck_a += payload[i];
        ck_b += ck_a;
    }
    const uint8_t checksum[2] = {ck_a, ck_b};
    port.write(header, sizeof(header));
    port.write(payload, length);
    port.write(checksum, sizeof(checksum));
}

uint32_t gps_rate_ms()
{
    enum ap_var_type type;
    const AP_Param *rate = AP_Param::find("GPS1_RATE_MS", &type);
    if (rate == nullptr || type != AP_PARAM_INT16) {
        return GPS_DEFAULT_RATE_MS;
    }
    const int16_t rate_ms = static_cast<const AP_Int16 *>(rate)->get();
    return rate_ms < int16_t(GPS_MIN_RATE_MS) ? GPS_DEFAULT_RATE_MS : uint32_t(rate_ms);
}

}

namespace Sim {

void queue_gps_fix(ByteBuffer &port, uint32_t time_ms, const double pos_ned[3],
                   const double vel_ned[3])
{
    const double deg_per_m = 180.0 / (PI * EARTH_RADIUS);
    const double north = pos_ned[0] + double(Sim::noise(0.5f));
    const double east = pos_ned[1] + double(Sim::noise(0.5f));
    const double up = -pos_ned[2] + double(Sim::noise(0.8f));
    double vel[3];
    for (int i = 0; i < 3; i++) {
        vel[i] = vel_ned[i] + double(Sim::noise(0.17f));
    }

    NavPvt pvt;
    memset(&pvt, 0, sizeof(pvt));
    pvt.itow = 100000000u + time_ms;
    pvt.year = 2026;
    pvt.month = 11;
    pvt.day = 12;
    pvt.hour = 12;
    pvt.min = uint8_t((time_ms / 60000u) % 60u);
    pvt.sec = uint8_t((time_ms / 1000u) % 60u);
    pvt.valid = 0x07;
    pvt.fix_type = 3;
    pvt.flags = 0x01;
    pvt.num_sv = 14;
    pvt.lat = int32_t((HOME_LAT_DEG + north * deg_per_m) * 1e7);
    pvt.lon = int32_t((HOME_LNG_DEG + east * deg_per_m / cos(HOME_LAT_DEG * PI / 180.0)) * 1e7);
    pvt.h_msl = int32_t((HOME_ALT_M + up) * 1000.0);
    pvt.h_ellipsoid = pvt.h_msl;
    pvt.h_acc = 1000;
    pvt.v_acc = 1500;
    pvt.vel_n = int32_t(vel[0] * 1000.0);
    pvt.vel_e = int32_t(vel[1] * 1000.0);
    pvt.vel_d = int32_t(vel[2] * 1000.0);
    pvt.gspeed = int32_t(sqrt(vel[0] * vel[0] + vel[1] * vel[1]) * 1000.0);
    pvt.head_mot = int32_t(atan2(vel[1], vel[0]) * 180.0 / PI * 1e5);
    pvt.s_acc = 300;
    pvt.head_acc = 500000;
    pvt.p_dop = 80;
    queue_ubx(port, 0x01, 0x07, reinterpret_cast<const uint8_t *>(&pvt), sizeof(pvt));
}

World world;

Vector3f earth_field_mgauss()
{
    const Location home(int32_t(HOME_LAT_DEG * 1e7), int32_t(HOME_LNG_DEG * 1e7),
                        int32_t(HOME_ALT_M * 100.0), Location::AltFrame::ABSOLUTE);
    return AP_Declination::get_earth_field_ga(home) * 1000.0f;
}

double ground_pressure_pa()
{
    return 101325.0 * pow(1.0 - 2.25577e-5 * HOME_ALT_M, 5.25588);
}

float noise(float amplitude)
{
    static uint32_t state = 0x2545F491u;
    state = state * 1664525u + 1013904223u;
    return (float(state >> 8) / 16777216.0f - 0.5f) * 2.0f * amplitude;
}

void step(uint32_t frame, ByteBuffer &gps_to_vehicle)
{
    if (!have_earth_field) {
        earth_field = earth_field_mgauss();
        have_earth_field = true;
    }
    scenario_truth truth;
    scenario_truth_at(frame, truth);

    World next;
    next.frame = frame;
    for (int i = 0; i < 3; i++) {
        next.euler_rad[i] = float(truth.euler[i]);
        next.pos_ned_m[i] = float(truth.pos_ned[i]);
        next.vel_ned_ms[i] = float(truth.vel_ned[i]);
    }
    next.gyro_rads = Vector3f(float(truth.body_rates[0]), float(truth.body_rates[1]),
                              float(truth.body_rates[2]));
    // The thrust axis follows the specific force: the accelerometer sees it
    // all along -z body.
    next.accel_mss = Vector3f(0.0f, 0.0f, -float(truth.thrust_accel));
    Matrix3f body_to_ned;
    body_to_ned.from_euler(next.euler_rad[0], next.euler_rad[1], next.euler_rad[2]);
    next.mag_mgauss = body_to_ned.mul_transpose(earth_field);
    // The pressure on the ground is that of the standard atmosphere at the
    // home altitude. Above it the pressure is the one that ArduPilot's own
    // formula turns back into the height of BARO_LAG_MS before.
    const double ground_pa = ground_pressure_pa();
    height_history_m[frame % HEIGHT_HISTORY] = -truth.pos_ned[2];
    const double height_m = frame > BARO_LAG_FRAMES
                                ? height_history_m[(frame - BARO_LAG_FRAMES) % HEIGHT_HISTORY]
                                : 0.0;
    const double scale = BARO_METRES_PER_KELVIN * (BARO_TEMPERATURE_C + 273.15);
    next.pressure_pa = float(ground_pa * pow(1.0 - height_m / scale, 1.0 / BARO_EXPONENT));
    next.temperature_c = float(BARO_TEMPERATURE_C);
    world = next;

    if (gps_period_frames == 0) {
        gps_period_frames = gps_rate_ms() * Sim::FRAME_HZ / 1000u;
    }
    if (frame % gps_period_frames == 0) {
        scenario_truth measured;
        scenario_truth_at(frame > GPS_LAG_FRAMES ? frame - GPS_LAG_FRAMES : 0, measured);
        queue_gps_fix(gps_to_vehicle, uint32_t(uint64_t(frame) * 1000u / Sim::FRAME_HZ),
                      measured.pos_ned, measured.vel_ned);
    }
}

}
