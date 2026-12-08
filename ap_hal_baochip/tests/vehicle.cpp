// Stages 2 and 3: ArduCopter's 400 Hz loop on AP_HAL_Baochip threads, flown
// through the simulated flight of harness/benches/ardupilot in real time.
//
//   timer thread (1 kHz)  a simulated IMU driver hands raw gyro and
//                         accelerometer samples to ArduPilot's inertial sensor
//                         front end, as an SPI IMU driver does
//   main thread (400 Hz)  AP_InertialSensor::wait_for_sample(), update(),
//                         rate controller, motor output, EKF3 (one core),
//                         attitude targets of the stabilize flight mode
//   rate thread           only with RATE_THREAD=1: takes every gyro sample
//                         from the front end's rate buffer and runs the rate
//                         controller and the motor output, as Copter's
//                         FSTRATE_ENABLE does (ArduCopter/rate_thread.cpp)
//
// With REAL_RCOUT=1 the motor outputs go to the HAL's DShot driver and the
// pins instead of a capture stub, and the test reports the time from a gyro
// sample to the first DShot edge.
//
// The attitude estimator is a stand-in filled from the true trajectory, as in
// the control benchmark: EKF3 runs for its cost and its own result, it does
// not steer the controller.
//
// Output: STATE lines of EKF3 (as the ekf3 benchmark prints them) and LOOP
// lines, times in nanoseconds.

#include <math.h>
#include <stdio.h>
#include <string.h>

#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

// The test writes the attitude into the estimator's result fields, adds its
// driver to the front end's backend list, switches the start-up gyro
// calibration off and sets the motors' output type (the MOT_PWM_TYPE
// parameter); all of these are private.
#define private public
#define protected public
#include <AP_AHRS/AP_AHRS.h>
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Motors/AP_MotorsMatrix.h>
#undef private
#undef protected

#include <AC_AttitudeControl/AC_AttitudeControl_Multi.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL_Baochip/RCOutput.h>
#include <AP_InertialSensor/AP_InertialSensor_Backend.h>
#include <SRV_Channel/SRV_Channel.h>

#include "FreeRTOS.h"
#include "task.h"

#include "baochip_port.h"
#include "ekf.h"
#include "scenario.h"
#include "stats.h"

#ifndef RATE_THREAD
#define RATE_THREAD 0
#endif
#ifndef REAL_RCOUT
#define REAL_RCOUT 0
#endif

const AP_HAL::HAL &hal = AP_HAL::get_HAL();
AP_AHRS &bench_ahrs();

extern "C" {
void *_sbrk(ptrdiff_t increment);
extern char __heap_start[];
}

namespace {

const uint32_t RAW_HZ = 1000;
const uint32_t FRAME_NS = 1000000000u / SCENARIO_LOOP_HZ;
const uint32_t RAW_NS = 1000000000u / RAW_HZ;
// A loop that starts this much after its 2.5 ms is counted as late.
const uint32_t LATE_NS = 100000;
const uint32_t FLIGHT_FIRST_FRAME = uint32_t(SCENARIO_TAKEOFF_S * SCENARIO_LOOP_HZ);
const uint32_t HASH_FIRST_FRAME = uint32_t(SCENARIO_MANOEUVRE_S * SCENARIO_LOOP_HZ);
const uint32_t STATE_EVERY_FRAMES = 5u * SCENARIO_LOOP_HZ;
// The pilot asks for where the vehicle will be a quarter second ahead.
const uint32_t AHEAD_FRAMES = SCENARIO_LOOP_HZ / 4u;
const uint32_t TRUTH_RING = 128;
const uint32_t PWM_CHANNELS = 8;
const uint32_t MAX_THREADS = 12;

int64_t ticks_to_ns(uint64_t ticks)
{
    return int64_t(ticks * 1000u / (port_ticks_per_second() / 1000000u));
}

int64_t now_ns()
{
    return ticks_to_ns(port_ticks64());
}

// Motor outputs end here; a real port would program its DShot generator.
class CaptureRCOutput : public AP_HAL::RCOutput {
public:
    void init() override {}
    void set_freq(uint32_t, uint16_t) override {}
    uint16_t get_freq(uint8_t) override { return 490; }
    void enable_ch(uint8_t) override {}
    void disable_ch(uint8_t) override {}
    void write(uint8_t chan, uint16_t period_us) override
    {
        if (chan < PWM_CHANNELS) {
            pwm_us[chan] = period_us;
        }
    }
    void cork() override {}
    void push() override {}
    uint16_t read(uint8_t chan) override { return chan < PWM_CHANNELS ? pwm_us[chan] : 0; }
    void read(uint16_t *period_us, uint8_t len) override
    {
        for (uint8_t i = 0; i < len; i++) {
            period_us[i] = read(i);
        }
    }

    uint16_t pwm_us[PWM_CHANNELS];
};

// What the simulated sensors and the pilot need from the true trajectory.
struct Truth {
    float euler[3];
    float body_rates[3];
    float thrust_accel;
};

float noise(float amplitude)
{
    static uint32_t state = 0x2545F491u;
    state = state * 1664525u + 1013904223u;
    return (float(state >> 8) / 16777216.0f - 0.5f) * 2.0f * amplitude;
}

// Stands where an SPI IMU driver stands: a timer process that hands one gyro
// and one accelerometer sample per millisecond to the front end.
class SimBackend : public AP_InertialSensor_Backend {
public:
    explicit SimBackend(AP_InertialSensor &imu) : AP_InertialSensor_Backend(imu) {}

    void start() override
    {
        const uint32_t gyro_id = AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SPI, 0, 1, 1);
        const uint32_t accel_id = AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SPI, 0, 2, 1);
        if (!_imu.register_gyro(gyro_instance, RAW_HZ, gyro_id) ||
            !_imu.register_accel(accel_instance, RAW_HZ, accel_id)) {
            AP_HAL::panic("could not register the simulated IMU");
        }
        hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&SimBackend::sample, void));
    }

    bool update() override
    {
        update_gyro(gyro_instance);
        update_accel(accel_instance);
        return true;
    }

    void set_truth(const Truth &truth)
    {
        WITH_SEMAPHORE(_truth_mutex);
        _truth = truth;
    }

    Stats interval_error{-200000, 500};
    volatile bool recording;
    // When the latest raw gyro sample was ready, for the rate thread's latency.
    volatile int64_t gyro_ready_ns;

private:
    void sample()
    {
        // The first interval counted lies wholly after the start of the
        // recording: the test's own start-up delays one call.
        const int64_t now = now_ns();
        if (recording && _last_ns != 0) {
            interval_error.add(int32_t(now - _last_ns - RAW_NS));
        }
        _last_ns = recording ? now : 0;
        Truth truth;
        {
            WITH_SEMAPHORE(_truth_mutex);
            truth = _truth;
        }
        // One statement per noise draw keeps the sequence compiler-independent.
        Vector3f gyro;
        for (int i = 0; i < 3; i++) {
            gyro[i] = truth.body_rates[i] + noise(0.02f);
        }
        Vector3f accel;
        for (int i = 0; i < 3; i++) {
            accel[i] = noise(0.5f);
        }
        accel.z -= truth.thrust_accel;
        _rotate_and_correct_gyro(gyro_instance, gyro);
        gyro_ready_ns = now_ns();
        _notify_new_gyro_raw_sample(gyro_instance, gyro, AP_HAL::micros64());
        _rotate_and_correct_accel(accel_instance, accel);
        _notify_new_accel_raw_sample(accel_instance, accel, AP_HAL::micros64());
    }

    HAL_Semaphore _truth_mutex;
    Truth _truth;
    int64_t _last_ns;
};

// Statistics of one part of the flight.
struct LoopStats {
    Stats period{0, 10000};
    Stats work{0, 10000};
    Stats ekf{0, 10000};
    uint32_t work_over_frame;
    int64_t work_over_frame_ns;
    uint32_t late_periods;
};

struct ThreadTime {
    TaskHandle_t handle;
    uint64_t run_ticks;
};

class Vehicle : public AP_HAL::HAL::Callbacks {
public:
    void setup() override;
    void loop() override;

private:
    void start_estimator_and_controller();
    void start_inertial_sensor();
    void apply_truth();
    void flight_mode();
    void rate_controller_and_motors(const Vector3f *gyro, float dt);
    void rate_thread();
    void record(int64_t start, int64_t ekf_start, int64_t ekf_end, int64_t work_end);
    void simulate_next_frame();
    void hash_motor_outputs();
    void note_dshot_frame(int64_t gyro_ready_ns);
    void report_dshot();
    void snapshot_threads();
    void report_threads(uint64_t elapsed_ticks);
    void report_loop(const char *part, const LoopStats &stats);
    __attribute__((noreturn)) void finish();

    AP_InertialSensor _ins;
    SRV_Channels _servo_channels;
    AP_MotorsMatrix _motors{SCENARIO_LOOP_HZ};
    CaptureRCOutput _rcout;
    SimBackend *_backend;
    AP_AHRS_View *_view;
    AC_AttitudeControl_Multi *_attitude_control;

    Truth _truth[TRUTH_RING];
    volatile uint32_t _frame;
    int64_t _last_start_ns;
    volatile bool _in_ekf;
    LoopStats _all;
    LoopStats _flight;
    uint32_t _pwm_hash = 2166136261u;
    uint32_t _pwm_min = 0xFFFFu;
    uint32_t _pwm_max;

    Stats _rate_period_error{-200000, 500};
    Stats _rate_period_error_in_ekf{-200000, 500};
    Stats _rate_latency{0, 100};
    Stats _rate_work{0, 500};
    uint32_t _rate_most_waiting;
    int64_t _rate_last_ns;

    // REAL_RCOUT: what the DShot generator reported, frame by frame.
    Baochip::RCOutput *_dshot;
    Stats _dshot_latency{0, 500};
    Stats _dshot_latency_in_ekf{0, 500};
    Stats _dshot_prepare{0, 20};
    Stats _dshot_frame{0, 20};
    uint32_t _dshot_ended_seen;
    uint32_t _dshot_unpaired;
    int64_t _dshot_previous_gyro_ready_ns;
    bool _dshot_previous_in_ekf;

    ThreadTime _thread_start[MAX_THREADS];
    uint32_t _thread_count;
    struct port_interrupt_times _interrupts_start;
    uint64_t _start_ticks;
};

void Vehicle::start_estimator_and_controller()
{
    if (REAL_RCOUT) {
        // DShot600 from the HAL's driver; the vehicle is armed from the start.
        _dshot = static_cast<Baochip::RCOutput *>(hal.rcout);
        _motors._pwm_type.set(AP_Motors::PWMType::DSHOT600);
        hal.util->set_soft_armed(true);
    } else {
        AP_HAL::get_HAL_mutable().rcout = &_rcout;
    }
    AP_AHRS &ahrs = bench_ahrs();
    _view = new AP_AHRS_View(ahrs, ROTATION_NONE);
    _attitude_control = new AC_AttitudeControl_Multi(*_view, _motors);
    _motors.init(AP_Motors::MOTOR_FRAME_QUAD, AP_Motors::MOTOR_FRAME_TYPE_X);
    _motors.set_update_rate(490);
    SRV_Channels::enable_by_mask(_motors.get_motor_mask());
    _motors.armed(true);
    _motors.set_interlock(true);
    _attitude_control->parameter_sanity_check();
    _attitude_control->set_dt_s(1.0f / SCENARIO_LOOP_HZ);
    _motors.set_dt_s(RATE_THREAD ? 1.0f / RAW_HZ : 1.0f / SCENARIO_LOOP_HZ);
}

void Vehicle::start_inertial_sensor()
{
    _backend = new SimBackend(_ins);
    _ins._backends[_ins._backend_count++] = _backend;
    _backend->set_truth(_truth[0]);
    _backend->start();
    // No gyro calibration at start-up (INS_GYR_CAL = 0): it needs a vehicle at rest.
    _ins._gyro_cal_timing.set(0);
    _ins.init(SCENARIO_LOOP_HZ);
}

void Vehicle::setup()
{
    for (uint32_t frame = 0; frame <= AHEAD_FRAMES; frame++) {
        scenario_truth truth;
        scenario_truth_at(frame, truth);
        Truth &slot = _truth[frame % TRUTH_RING];
        for (int i = 0; i < 3; i++) {
            slot.euler[i] = float(truth.euler[i]);
            slot.body_rates[i] = float(truth.body_rates[i]);
        }
        slot.thrust_accel = float(truth.thrust_accel);
    }
    start_estimator_and_controller();
    start_inertial_sensor();
    if (RATE_THREAD) {
        _ins.enable_fast_rate_buffer();
        _ins.set_rate_decimation(1);
        // Stack size and priority as Copter asks for them.
        if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&Vehicle::rate_thread, void), "rate",
                                          1536, AP_HAL::Scheduler::PRIORITY_RCOUT, 1)) {
            AP_HAL::panic("could not create the rate thread");
        }
    }
    if (!ekf_feed(0)) {
        AP_HAL::panic("the scenario has no frames");
    }
    printf("LOOP start rate_thread=%d real_rcout=%d loop_hz=%u raw_hz=%lu frames=%lu tick_hz=%u\n",
           int(RATE_THREAD), int(REAL_RCOUT), SCENARIO_LOOP_HZ, (unsigned long)RAW_HZ,
           (unsigned long)(SCENARIO_END_S * SCENARIO_LOOP_HZ), unsigned(PORT_TICK_HZ));
    port_console_flush();
    snapshot_threads();
    _backend->recording = true;
}

// Estimator results as the attitude estimator would leave them, and the
// pilot's sticks.
void Vehicle::apply_truth()
{
    const Truth &truth = _truth[_frame % TRUTH_RING];
    AP_AHRS &ahrs = bench_ahrs();
    Matrix3f rotation;
    rotation.from_euler(truth.euler[0], truth.euler[1], truth.euler[2]);
    ahrs.state.dcm_matrix = rotation;
    ahrs.state.gyro_estimate =
        Vector3f(truth.body_rates[0], truth.body_rates[1], truth.body_rates[2]);
    _backend->set_truth(truth);
    // ArduCopter's pre-takeoff check releases the motors once they idle.
    _motors.set_spoolup_block(false);
}

void Vehicle::flight_mode()
{
    const Truth &truth = _truth[_frame % TRUTH_RING];
    const Truth &ahead = _truth[(_frame + AHEAD_FRAMES) % TRUTH_RING];
    const float throttle = 0.4f + 0.1f * sinf(float(_frame) * 0.01f);
    _motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    _attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(
        ahead.euler[0], ahead.euler[1], truth.body_rates[2]);
    _attitude_control->set_throttle_out(throttle, true, 0.0f);
}

// `gyro` is the rate thread's sample; the main loop passes none and the
// controller takes the front end's latest.
void Vehicle::rate_controller_and_motors(const Vector3f *gyro, float dt)
{
    if (gyro != nullptr) {
        _attitude_control->rate_controller_run_dt(*gyro + bench_ahrs().get_gyro_drift(), dt);
    } else {
        _attitude_control->rate_controller_run();
        _attitude_control->rate_controller_target_reset();
    }
    SRV_Channels::calc_pwm();
    _servo_channels.cork();
    SRV_Channels::output_ch_all();
    _motors.output();
    _servo_channels.push();
    hash_motor_outputs();
}

// FNV-1a over every motor command from the start of the manoeuvres.
void Vehicle::hash_motor_outputs()
{
    if (_frame < HASH_FIRST_FRAME) {
        return;
    }
    for (uint8_t i = 0; i < 4; i++) {
        const uint32_t pwm = hal.rcout->read(i);
        _pwm_hash = (_pwm_hash ^ pwm) * 16777619u;
        _pwm_min = pwm < _pwm_min ? pwm : _pwm_min;
        _pwm_max = pwm > _pwm_max ? pwm : _pwm_max;
    }
}

// The loop of Copter::rate_controller_thread() without its logging, its
// run-time rate changes and its notch filter updates.
void Vehicle::rate_thread()
{
    const float sensor_dt = 1.0f / RAW_HZ;
    for (;;) {
        Vector3f gyro;
        if (!_ins.get_next_gyro_sample(gyro)) {
            continue;
        }
        const int64_t start = now_ns();
        const int64_t gyro_ready_ns = _backend->gyro_ready_ns;
        const uint32_t waiting = _ins.get_num_gyro_samples();
        rate_controller_and_motors(&gyro, sensor_dt);
        const int64_t end = now_ns();
        if (REAL_RCOUT) {
            note_dshot_frame(gyro_ready_ns);
        }
        // The statistics begin where those of the IMU samples begin, after
        // the start-up of the threads.
        if (!_backend->recording) {
            _rate_last_ns = 0;
            continue;
        }
        if (_rate_last_ns != 0 && waiting == 0) {
            const int32_t error = int32_t(start - _rate_last_ns - RAW_NS);
            _rate_period_error.add(error);
            if (_in_ekf) {
                _rate_period_error_in_ekf.add(error);
            }
        }
        _rate_last_ns = start;
        _rate_latency.add(int32_t(start - gyro_ready_ns));
        _rate_work.add(int32_t(end - start));
        _rate_most_waiting = waiting > _rate_most_waiting ? waiting : _rate_most_waiting;
    }
}

// Called after every push of the rate thread. By then the generator has
// reported the frame of the push before: when its first edge left the pins,
// counted from the gyro sample that this frame answered.
void Vehicle::note_dshot_frame(int64_t gyro_ready_ns)
{
    const uint32_t ended = _dshot->frames_ended();
    Baochip::DshotFrameTimes times;
    if (ended == _dshot_ended_seen + 1 && _dshot_previous_gyro_ready_ns != 0 &&
        _dshot->last_ended_frame(times)) {
        const uint32_t clock_hz = _dshot->generator_clock_hz();
        const int64_t prepare_ns = int64_t(times.prepare_clocks) * 1000000000 / clock_hz;
        const int32_t latency =
            int32_t(ticks_to_ns(times.sent_ticks) - _dshot_previous_gyro_ready_ns + prepare_ns);
        _dshot_latency.add(latency);
        if (_dshot_previous_in_ekf) {
            _dshot_latency_in_ekf.add(latency);
        }
        _dshot_prepare.add(int32_t(prepare_ns));
        _dshot_frame.add(int32_t(int64_t(times.frame_clocks) * 1000000000 / clock_hz));
    } else if (_dshot_previous_gyro_ready_ns != 0) {
        _dshot_unpaired++;
    }
    _dshot_ended_seen = ended;
    _dshot_previous_gyro_ready_ns = gyro_ready_ns;
    _dshot_previous_in_ekf = _in_ekf;
}

void Vehicle::report_dshot()
{
    _dshot_latency.print("LOOP dshot_latency_ns", "from=raw_gyro_sample to=first_edge when=always");
    _dshot_latency_in_ekf.print("LOOP dshot_latency_ns",
                                "from=raw_gyro_sample to=first_edge when=ekf_running");
    _dshot_prepare.print("LOOP dshot_generator_ns", "what=packets_taken_to_first_edge");
    _dshot_frame.print("LOOP dshot_generator_ns", "what=frame_length");
    // the last frame's report is still in the generator
    printf("LOOP dshot_frames sent=%lu ended=%lu waited=%lu skipped=%lu not_paired=%lu lost=%lu\n",
           (unsigned long)_dshot->frames_sent(), (unsigned long)_dshot->frames_ended(),
           (unsigned long)_dshot->frames_waited(), (unsigned long)_dshot->frames_skipped(),
           (unsigned long)_dshot_unpaired,
           (unsigned long)(_dshot->frames_sent() - _dshot->frames_ended() - 1));
}

void Vehicle::record(int64_t start, int64_t ekf_start, int64_t ekf_end, int64_t work_end)
{
    LoopStats *parts[] = {&_all, _frame >= FLIGHT_FIRST_FRAME ? &_flight : nullptr};
    for (LoopStats *stats : parts) {
        if (stats == nullptr) {
            continue;
        }
        if (_last_start_ns != 0) {
            stats->period.add(int32_t(start - _last_start_ns));
            stats->late_periods += start - _last_start_ns > FRAME_NS + LATE_NS;
        }
        const int64_t work = work_end - start;
        stats->work.add(int32_t(work));
        stats->ekf.add(int32_t(ekf_end - ekf_start));
        if (work > FRAME_NS) {
            stats->work_over_frame++;
            stats->work_over_frame_ns += work - FRAME_NS;
        }
    }
    _last_start_ns = start;
}

// The next frame of the simulated world: sensor data for EKF3 and the
// trajectory a quarter second ahead. Time stands still meanwhile, so this
// costs the vehicle nothing, as real sensors would.
void Vehicle::simulate_next_frame()
{
    port_world_pause();
    if (ekf_initialised() && _frame % STATE_EVERY_FRAMES == 0) {
        ekf_report_state(_frame);
        // Every five seconds of flight the log shows how far the test got.
        port_console_flush();
    }
    const uint32_t next = _frame + 1;
    if (!ekf_feed(next)) {
        ekf_report_state(_frame);
        port_world_resume();
        finish();
    }
    scenario_truth truth;
    scenario_truth_at(next + AHEAD_FRAMES, truth);
    Truth &slot = _truth[(next + AHEAD_FRAMES) % TRUTH_RING];
    for (int i = 0; i < 3; i++) {
        slot.euler[i] = float(truth.euler[i]);
        slot.body_rates[i] = float(truth.body_rates[i]);
    }
    slot.thrust_accel = float(truth.thrust_accel);
    _frame = next;
    port_progress();
    port_world_resume();
}

// One 400 Hz frame, in the order of ArduCopter's fast loop.
void Vehicle::loop()
{
    _ins.wait_for_sample();
    const int64_t start = now_ns();
    _ins.update();
    apply_truth();
    if (!RATE_THREAD) {
        rate_controller_and_motors(nullptr, 0.0f);
    }
    // AP_AHRS::update() ends the boost that wait_for_sample() began, before
    // it runs the EKF.
    hal.scheduler->boost_end();
    const int64_t ekf_start = now_ns();
    _in_ekf = true;
    ekf_step(_frame);
    _in_ekf = false;
    const int64_t ekf_end = now_ns();
    _view->update();
    flight_mode();
    record(start, ekf_start, ekf_end, now_ns());
    simulate_next_frame();
}

void Vehicle::snapshot_threads()
{
    TaskStatus_t status[MAX_THREADS];
    _thread_count = uint32_t(uxTaskGetSystemState(status, MAX_THREADS, nullptr));
    for (uint32_t i = 0; i < _thread_count; i++) {
        _thread_start[i].handle = status[i].xHandle;
        _thread_start[i].run_ticks = status[i].ulRunTimeCounter;
    }
    port_interrupt_times(&_interrupts_start);
    _start_ticks = port_ticks64();
}

// Processor time of every thread since snapshot_threads(), in 1/1000 percent,
// and of the interrupt handlers, whose time is inside the threads' times.
void Vehicle::report_threads(uint64_t elapsed_ticks)
{
    TaskStatus_t status[MAX_THREADS];
    const uint32_t count = uint32_t(uxTaskGetSystemState(status, MAX_THREADS, nullptr));
    struct port_interrupt_times interrupts;
    port_interrupt_times(&interrupts);
    const uint64_t handler_ticks = interrupts.ticks - _interrupts_start.ticks;
    const uint64_t handler_count = interrupts.count - _interrupts_start.count;
    printf("LOOP interrupts count=%lu cpu_millipercent=%lu of_that_in_idle_millipercent=%lu "
           "mean_ns=%lu\n",
           (unsigned long)handler_count, (unsigned long)(handler_ticks * 100000u / elapsed_ticks),
           (unsigned long)((interrupts.ticks_in_idle - _interrupts_start.ticks_in_idle) * 100000u /
                           elapsed_ticks),
           (unsigned long)(handler_count != 0 ? ticks_to_ns(handler_ticks) / handler_count : 0));
    for (uint32_t i = 0; i < count; i++) {
        uint64_t before = 0;
        for (uint32_t j = 0; j < _thread_count; j++) {
            if (_thread_start[j].handle == status[i].xHandle) {
                before = _thread_start[j].run_ticks;
            }
        }
        const uint64_t ran = status[i].ulRunTimeCounter - before;
        printf("LOOP thread name=%s level=%lu cpu_millipercent=%lu stack_never_used_bytes=%lu\n",
               status[i].pcTaskName, (unsigned long)status[i].uxBasePriority,
               (unsigned long)(ran * 100000u / elapsed_ticks),
               (unsigned long)(status[i].usStackHighWaterMark * sizeof(StackType_t)));
    }
}

void Vehicle::report_loop(const char *part, const LoopStats &stats)
{
    char fields[64];
    snprintf(fields, sizeof(fields), "part=%s", part);
    stats.period.print("LOOP period_ns", fields);
    stats.work.print("LOOP work_ns", fields);
    stats.ekf.print("LOOP ekf_ns", fields);
    printf("LOOP overruns part=%s frames=%lu work_over_frame=%lu total_over_ns=%lu "
           "late_periods=%lu\n",
           part, (unsigned long)stats.work.n, (unsigned long)stats.work_over_frame,
           (unsigned long)stats.work_over_frame_ns, (unsigned long)stats.late_periods);
}

void Vehicle::finish()
{
    const uint64_t elapsed_ticks = port_ticks64() - _start_ticks;
    _backend->recording = false;
    printf("LOOP flight frames=%lu elapsed_us=%lu simulated_us=%lu\n", (unsigned long)(_frame + 1),
           (unsigned long)(elapsed_ticks / (port_ticks_per_second() / 1000000u)),
           (unsigned long)(uint64_t(_frame + 1) * SCENARIO_FRAME_US));
    report_loop("all", _all);
    report_loop("flight", _flight);
    _backend->interval_error.print("LOOP imu_interval_error_ns", "rate_hz=1000");
    if (RATE_THREAD) {
        _rate_period_error.print("LOOP rate_period_error_ns", "when=always");
        _rate_period_error_in_ekf.print("LOOP rate_period_error_ns", "when=ekf_running");
        _rate_latency.print("LOOP rate_latency_ns", "from=raw_gyro_sample");
        _rate_work.print("LOOP rate_work_ns", "what=controller_and_motors");
        printf("LOOP rate_backlog most_samples_waiting=%lu\n", (unsigned long)_rate_most_waiting);
    }
    if (REAL_RCOUT) {
        report_dshot();
    }
    report_threads(elapsed_ticks);
    printf("LOOP memory heap_used_bytes=%lu heap_free_bytes=%lu\n",
           (unsigned long)(static_cast<char *>(_sbrk(0)) - __heap_start),
           (unsigned long)hal.util->available_memory());
    const Vector3f gyro = _ins.get_gyro();
    printf("OUT gyro_mrads=%ld,%ld,%ld ins_healthy=%d spool_state=%d\n", long(gyro.x * 1000.0f),
           long(gyro.y * 1000.0f), long(gyro.z * 1000.0f), int(_ins.healthy()),
           int(_motors.get_spool_state()));
    printf("OUT motor_pwm_us min=%lu max=%lu last=%u,%u,%u,%u hash=0x%08lx\n",
           (unsigned long)_pwm_min, (unsigned long)_pwm_max, hal.rcout->read(0), hal.rcout->read(1),
           hal.rcout->read(2), hal.rcout->read(3), (unsigned long)_pwm_hash);
    printf("HALTEST end\n");
    port_exit(0);
}

Vehicle vehicle;

}

extern "C" int main(void)
{
    hal.run(0, nullptr, &vehicle);
    return 0;
}
