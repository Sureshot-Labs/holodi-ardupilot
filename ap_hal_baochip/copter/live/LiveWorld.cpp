// See LiveWorld.h.

#include "LiveWorld.h"

#include <AP_HAL/AP_HAL.h>

#include "FreeRTOS.h"
#include "task.h"

#include "QuadModel.h"
#include "SimWorld.h"
#include "baochip_port.h"

extern const AP_HAL::HAL &hal;

namespace {

// The compass is sampled at 100 Hz and the barometer at 50 Hz
// (SimSensors.cpp); their readings are renewed at those rates.
const uint32_t COMPASS_STEPS = 10;
const uint32_t SLOW_STEPS = 20;
const uint32_t SLOW_MS = 20;
const float NOMINAL_STEP_S = 0.001f;
// The barometer reports the height of BARO_LAG_MS before.
const uint32_t BARO_LAG_SLOTS = Sim::BARO_LAG_MS / SLOW_MS;
// Position and velocity of the last 640 ms, one entry per 20 ms.
const uint32_t HISTORY = 32;
// ArduPilot's altitude formula (AP_Baro::get_altitude_difference_simple) is
// height = SCALE * (1 - (p / p0)^EXPONENT) at the 25 degrees C the simulated
// barometer reports. Its inverse as a series in height / SCALE, to the
// second order: a millimetre off at 100 m.
const float BARO_SCALE_M = 153.8462f * (25.0f + 273.15f);
const float BARO_POWER = 1.0f / 0.190259f;
const float BARO_SECOND_ORDER = BARO_POWER * (BARO_POWER - 1.0f) / 2.0f;

Quad::State state;
float earth_field[3];
float ground_pa;
uint32_t last_step_us;
uint64_t step_ticks;

struct Past {
    float position[3];
    float velocity[3];
};
Past history[HISTORY];
// Entries written so far; entry n is at history[n % HISTORY].
uint32_t history_count;

void slow_sensors()
{
    Past &entry = history[history_count % HISTORY];
    for (int i = 0; i < 3; i++) {
        entry.position[i] = state.position[i];
        entry.velocity[i] = state.velocity[i];
    }
    history_count++;
    float height_m = 0.0f;
    if (history_count > BARO_LAG_SLOTS) {
        height_m = -history[(history_count - 1u - BARO_LAG_SLOTS) % HISTORY].position[2];
    }
    const float x = height_m * (1.0f / BARO_SCALE_M);
    Sim::world.pressure_pa = ground_pa * (1.0f - BARO_POWER * x + BARO_SECOND_ORDER * x * x);
}

// The timer thread calls member functions only.
class Stepper {
public:
    void step();
};
Stepper stepper;

// 1 kHz, in the timer thread, before the simulated IMU takes its sample.
void Stepper::step()
{
    const uint64_t start_ticks = port_ticks64();
    const uint32_t now_us = AP_HAL::micros();
    const float dt_s =
        last_step_us != 0 ? float(now_us - last_step_us) * 1e-6f : NOMINAL_STEP_S;
    last_step_us = now_us;
    uint16_t pwm_us[4];
    hal.rcout->read(pwm_us, 4);
    Quad::Imu imu;
    Quad::step(state, pwm_us, hal.util->get_soft_armed(), dt_s, imu);
    Sim::World &world = Sim::world;
    world.frame = state.steps;
    world.gyro_rads = Vector3f(imu.gyro[0], imu.gyro[1], imu.gyro[2]);
    world.accel_mss = Vector3f(imu.accel[0], imu.accel[1], imu.accel[2]);
    if (state.steps % COMPASS_STEPS == 0) {
        float field[3];
        Quad::to_body(state, earth_field, field);
        world.mag_mgauss = Vector3f(field[0], field[1], field[2]);
    }
    if (state.steps % SLOW_STEPS == 0) {
        slow_sensors();
    }
    step_ticks += port_ticks64() - start_ticks;
}

}

namespace Live {

void world_start()
{
    Quad::reset(state, 0.0f);
    const Vector3f field = Sim::earth_field_mgauss();
    earth_field[0] = field.x;
    earth_field[1] = field.y;
    earth_field[2] = field.z;
    ground_pa = float(Sim::ground_pressure_pa());
    Sim::World &world = Sim::world;
    world.accel_mss = Vector3f(0.0f, 0.0f, -Quad::GRAVITY_ACCEL);
    world.mag_mgauss = field;
    world.pressure_pa = ground_pa;
    world.temperature_c = 25.0f;
    hal.scheduler->register_timer_process(FUNCTOR_BIND(&stepper, &Stepper::step, void));
}

void truth(Truth &out)
{
    taskENTER_CRITICAL();
    const Quad::State now = state;
    taskEXIT_CRITICAL();
    for (int i = 0; i < 3; i++) {
        out.position_m[i] = now.position[i];
        out.velocity_ms[i] = now.velocity[i];
    }
    Quad::euler(now, out.euler_rad);
    out.on_ground = now.on_ground;
}

bool state_before(uint32_t age_ms, double position_m[3], double velocity_ms[3])
{
    const uint32_t slots = age_ms / SLOW_MS;
    taskENTER_CRITICAL();
    const bool known = history_count > slots && slots < HISTORY;
    Past past = {};
    if (known) {
        past = history[(history_count - 1u - slots) % HISTORY];
    }
    taskEXIT_CRITICAL();
    for (int i = 0; i < 3; i++) {
        position_m[i] = double(past.position[i]);
        velocity_ms[i] = double(past.velocity[i]);
    }
    return known;
}

void cost(Cost &out)
{
    taskENTER_CRITICAL();
    out.steps = state.steps;
    out.ticks = step_ticks;
    taskEXIT_CRITICAL();
}

}
