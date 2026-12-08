// ArduPilot's inertial sensor front end and backend base class (unmodified)
// with a sensor driver that hands over simulated samples. Measures the work
// ArduPilot does per raw gyro and accelerometer sample (rotation, calibration
// corrections, low-pass filters, delta angle and delta velocity integration)
// and per main-loop frame (AP_InertialSensor::update).

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

// The benchmark adds its driver to the front end's backend list and switches
// the start-up gyro calibration off; both members are private.
#define private public
#define protected public
#include <AP_InertialSensor/AP_InertialSensor.h>
#undef private
#undef protected

#include <AP_InertialSensor/AP_InertialSensor_Backend.h>

#include "scenario.h"

extern "C" {
#include "bench.h"
#include "bench_platform.h"

#ifdef __riscv
typedef void (*init_fn)(void);
extern init_fn __init_array_start[];
extern init_fn __init_array_end[];
#endif
}

namespace {

// Rate at which the driver hands samples to ArduPilot. 1 kHz is ArduPilot's
// rate for the common SPI IMUs without fast sampling.
const uint32_t RAW_HZ = 1000;
const uint32_t RAW_PER_FRAME_NUM = RAW_HZ;
const uint32_t RAW_PER_FRAME_DEN = SCENARIO_LOOP_HZ;

class BenchBackend : public AP_InertialSensor_Backend {
public:
    explicit BenchBackend(AP_InertialSensor &imu) : AP_InertialSensor_Backend(imu) {}

    void start() override
    {
        const uint32_t gyro_id = AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SPI, 0, 1, 1);
        const uint32_t accel_id = AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SPI, 0, 2, 1);
        if (!_imu.register_gyro(gyro_instance, RAW_HZ, gyro_id) ||
            !_imu.register_accel(accel_instance, RAW_HZ, accel_id)) {
            AP_HAL::panic("could not register the benchmark IMU");
        }
    }

    bool update() override
    {
        update_gyro(gyro_instance);
        update_accel(accel_instance);
        return true;
    }

    void gyro_sample(Vector3f gyro)
    {
        _rotate_and_correct_gyro(gyro_instance, gyro);
        _notify_new_gyro_raw_sample(gyro_instance, gyro, AP_HAL::micros64());
    }

    void accel_sample(Vector3f accel)
    {
        _rotate_and_correct_accel(accel_instance, accel);
        _notify_new_accel_raw_sample(accel_instance, accel, AP_HAL::micros64());
    }
};

AP_InertialSensor ins;
BenchBackend *backend;
Vector3f raw_gyro;
Vector3f raw_accel;

void gyro_sample(uint32_t) { backend->gyro_sample(raw_gyro); }
void accel_sample(uint32_t) { backend->accel_sample(raw_accel); }
void frontend_update(uint32_t) { ins.update(); }

struct stage {
    const char *name;
    uint64_t sum;
    uint32_t max;
    uint32_t calls;
};

void record(stage &s, uint32_t count)
{
    s.sum += count;
    s.calls++;
    if (count > s.max) {
        s.max = count;
    }
}

float noise(float amplitude)
{
    static uint32_t state = 0x2545F491u;
    state = state * 1664525u + 1013904223u;
    return (float(state >> 8) / 16777216.0f - 0.5f) * 2.0f * amplitude;
}

}

extern "C" void bench_main(void)
{
#ifdef __riscv
    // The harness startup code is C and does not run C++ constructors.
    for (init_fn *fn = __init_array_start; fn != __init_array_end; fn++) {
        (*fn)();
    }
#endif
    printf("INFO bench=ap_imu loop_hz=%u raw_hz=%lu counts=%d\n", SCENARIO_LOOP_HZ,
           (unsigned long)RAW_HZ, bench_platform_counts);

    backend = new BenchBackend(ins);
    ins._backends[ins._backend_count++] = backend;
    backend->start();
    // No gyro calibration at start-up (INS_GYR_CAL = 0): it needs a vehicle at rest.
    ins._gyro_cal_timing.set(0);
    scenario_set_time(0);
    ins.init(SCENARIO_LOOP_HZ);

    stage gyro = {"gyro_raw_sample", 0, 0, 0};
    stage accel = {"accel_raw_sample", 0, 0, 0};
    stage update = {"ins_update", 0, 0, 0};

    const uint32_t first = uint32_t(SCENARIO_MANOEUVRE_S * SCENARIO_LOOP_HZ);
    const uint32_t last = uint32_t(SCENARIO_END_S * SCENARIO_LOOP_HZ);
    uint32_t owed = 0;
    uint32_t output_hash = 2166136261u;
    for (uint32_t frame = first; frame < last; frame++) {
        scenario_set_time(frame);
        scenario_truth truth;
        scenario_truth_at(frame, truth);

        // Raw samples due in this frame (2.5 at 1 kHz and 400 Hz).
        owed += RAW_PER_FRAME_NUM;
        while (owed >= RAW_PER_FRAME_DEN) {
            owed -= RAW_PER_FRAME_DEN;
            // One statement per noise draw keeps the sequence compiler-independent.
            for (int i = 0; i < 3; i++) {
                raw_gyro[i] = float(truth.body_rates[i]) + noise(0.02f);
            }
            for (int i = 0; i < 3; i++) {
                raw_accel[i] = noise(0.5f);
            }
            raw_accel.z -= float(truth.thrust_accel);
            record(gyro, bench_count_once(gyro_sample, frame));
            record(accel, bench_count_once(accel_sample, frame));
        }
        record(update, bench_count_once(frontend_update, frame));

        // FNV-1a over the bits of every filtered gyro and accelerometer value.
        const Vector3f outputs[2] = {ins.get_gyro(), ins.get_accel()};
        uint32_t words[6];
        memcpy(words, outputs, sizeof(words));
        for (uint32_t word : words) {
            output_hash = (output_hash ^ word) * 16777619u;
        }
    }

    uint64_t total = 0;
    for (const stage *s : {&gyro, &accel, &update}) {
        printf("STAT name=%s calls=%lu insn_mean=%lu insn_max=%lu\n", s->name, (unsigned long)s->calls,
               (unsigned long)(s->sum / s->calls), (unsigned long)s->max);
        total += s->sum;
    }
    const uint32_t seconds = (last - first) / SCENARIO_LOOP_HZ;
    printf("STAT name=imu_total insn_per_s=%lu\n", (unsigned long)(total / seconds));

    const Vector3f filtered_gyro = ins.get_gyro();
    const Vector3f filtered_accel = ins.get_accel();
    scenario_truth truth;
    scenario_truth_at(last - 1, truth);
    // Integers only: the board's printf has no floating-point support.
    printf("OUT gyro_mrads=%ld,%ld,%ld true=%ld,%ld,%ld accel_z_mmss=%ld true=%ld healthy=%d "
           "hash=0x%08lx\n",
           long(filtered_gyro.x * 1000.0f), long(filtered_gyro.y * 1000.0f),
           long(filtered_gyro.z * 1000.0f), long(truth.body_rates[0] * 1000.0),
           long(truth.body_rates[1] * 1000.0), long(truth.body_rates[2] * 1000.0),
           long(filtered_accel.z * 1000.0f), long(-truth.thrust_accel * 1000.0),
           int(ins.healthy()), (unsigned long)output_hash);
}
