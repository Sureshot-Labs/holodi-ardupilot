// Simulated IMU, barometer and compass. Each stands where a bus driver
// stands: a backend that samples in the timer thread and hands its samples
// to ArduPilot's front end, which filters, calibrates and publishes them as
// it does for a real sensor. They are probed through the board's probe lists
// (hwdef.h), after the real drivers have found nothing on the empty buses.

#include <AP_Baro/AP_Baro_Backend.h>
#include <AP_Compass/AP_Compass_Backend.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_InertialSensor/AP_InertialSensor_Backend.h>
#include <AP_Param/AP_Param.h>

#include "Bench.h"
#include "SimHang.h"
#include "RateProbe.h"
#include "SimWorld.h"

extern const AP_HAL::HAL &hal;

namespace {

const uint32_t IMU_HZ = 1000;
const uint32_t BARO_PERIOD_MS = 20;
const uint32_t COMPASS_PERIOD_MS = 10;

// `index` 0 is the IMU of every case; 1 is the second IMU that a case gets
// when EK3_IMU_MASK asks for an EKF3 core on it (see the probe below).
class SimIMU : public AP_InertialSensor_Backend {
public:
    SimIMU(AP_InertialSensor &imu, uint8_t index) : AP_InertialSensor_Backend(imu), _index(index)
    {
    }

    void start() override
    {
        const uint32_t gyro_id = AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SITL, 0,
                                                             1 + 2 * _index, DEVTYPE_SITL);
        const uint32_t accel_id = AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SITL, 0,
                                                              2 + 2 * _index, DEVTYPE_SITL);
        if (!_imu.register_gyro(_gyro_instance, IMU_HZ, gyro_id) ||
            !_imu.register_accel(_accel_instance, IMU_HZ, accel_id)) {
            AP_HAL::panic("could not register the simulated IMU");
        }
        hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&SimIMU::sample, void));
    }

    // Called once per main loop, first thing: the test's loop clock.
    bool update() override
    {
        if (_index == 0) {
            Bench::note_main_loop();
            Sim::hang_main_loop();
            RateProbe::note_main_loop_sample();
        }
        update_gyro(_gyro_instance);
        update_accel(_accel_instance);
        return true;
    }

private:
    // 1 kHz, in the timer thread.
    void sample()
    {
        const Sim::World now = Sim::world;
        Vector3f gyro = now.gyro_rads;
        Vector3f accel = now.accel_mss;
        // One statement per noise draw keeps the sequence compiler-independent.
        for (int i = 0; i < 3; i++) {
            gyro[i] += Sim::noise(0.005f);
        }
        for (int i = 0; i < 3; i++) {
            accel[i] += Sim::noise(0.17f);
        }
        const uint64_t sample_us = AP_HAL::micros64();
        _rotate_and_correct_gyro(_gyro_instance, gyro);
        if (_index == 0) {
            RateProbe::note_gyro_sample(_imu);
        }
        _notify_new_gyro_raw_sample(_gyro_instance, gyro, sample_us);
        _rotate_and_correct_accel(_accel_instance, accel);
        _notify_new_accel_raw_sample(_accel_instance, accel, sample_us);
    }

    const uint8_t _index;
    uint8_t _gyro_instance;
    uint8_t _accel_instance;
};

class SimBaro : public AP_Baro_Backend {
public:
    explicit SimBaro(AP_Baro &baro) : AP_Baro_Backend(baro)
    {
        _instance = _frontend.register_sensor();
        hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&SimBaro::sample, void));
    }

    void update() override
    {
        WITH_SEMAPHORE(_sem);
        if (_count == 0) {
            return;
        }
        _copy_to_frontend(_instance, _pressure_sum / float(_count), _temperature);
        _pressure_sum = 0.0f;
        _count = 0;
    }

private:
    // 50 Hz, in the timer thread.
    void sample()
    {
        const uint32_t now_ms = AP_HAL::millis();
        if (now_ms - _last_ms < BARO_PERIOD_MS) {
            return;
        }
        _last_ms = now_ms;
        const Sim::World now = Sim::world;
        WITH_SEMAPHORE(_sem);
        // +-1.2 Pa is about +-0.1 m.
        _pressure_sum += now.pressure_pa + Sim::noise(1.2f);
        _temperature = now.temperature_c;
        _count++;
    }

    uint8_t _instance;
    uint32_t _last_ms;
    float _pressure_sum;
    float _temperature;
    uint32_t _count;
};

class SimCompass : public AP_Compass_Backend {
public:
    bool init()
    {
        const uint32_t dev_id =
            AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SITL, 0, 1, DEVTYPE_SITL);
        if (!register_compass(int32_t(dev_id))) {
            return false;
        }
        set_dev_id(dev_id);
        set_external(false);
        set_rotation(ROTATION_NONE);
        hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&SimCompass::sample, void));
        return true;
    }

    void read() override { drain_accumulated_samples(); }

private:
    // 100 Hz, in the timer thread.
    void sample()
    {
        const uint32_t now_ms = AP_HAL::millis();
        if (now_ms - _last_ms < COMPASS_PERIOD_MS) {
            return;
        }
        _last_ms = now_ms;
        Vector3f field = Sim::world.mag_mgauss;
        for (int i = 0; i < 3; i++) {
            field[i] += Sim::noise(3.0f);
        }
        accumulate_sample(field, 10);
    }

    uint32_t _last_ms;
};

}

AP_InertialSensor_Backend *baochip_sim_ins_probe(AP_InertialSensor &imu)
{
    Bench::start();
    return NEW_NOTHROW SimIMU(imu, 0);
}

// Most flight controllers carry two or three IMUs and ArduPilot runs an EKF3
// core on each that EK3_IMU_MASK names (default 3: two cores). The simulated
// board has the second IMU only when the mask asks for it; defaults.parm sets
// the mask to 1, so the cases keep a single IMU unless they set it to 3.
AP_InertialSensor_Backend *baochip_sim_ins2_probe(AP_InertialSensor &imu)
{
    enum ap_var_type type;
    const AP_Param *mask = AP_Param::find("EK3_IMU_MASK", &type);
    if (mask == nullptr || type != AP_PARAM_INT8 ||
        (static_cast<const AP_Int8 *>(mask)->get() & 2) == 0) {
        return nullptr;
    }
    return NEW_NOTHROW SimIMU(imu, 1);
}

AP_Baro_Backend *baochip_sim_baro_probe(AP_Baro &baro)
{
    Bench::start();
    return NEW_NOTHROW SimBaro(baro);
}

AP_Compass_Backend *baochip_sim_compass_probe()
{
    Bench::start();
    SimCompass *compass = NEW_NOTHROW SimCompass();
    if (compass == nullptr || !compass->init()) {
        delete compass;
        return nullptr;
    }
    return compass;
}
