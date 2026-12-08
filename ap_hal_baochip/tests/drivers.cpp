// Stage 4: AP_HAL_Baochip's first two device drivers, with nothing connected
// to the pins.
//
// SPI (SPIM2, an ICM-42688 in the device table, MISO floating):
//   SPI transfer ...   one transfer through AP_HAL::SPIDevice: the whole
//                      call, start to end-of-transfer interrupt, interrupt to
//                      the calling thread running again
//   SPI data ...       every form of transfer: how many bytes were clocked and
//                      where the bytes that came in ended up. The QEMU twin
//                      wires MISO to MOSI, so what was sent comes back; on a
//                      Dabao nothing is connected and every byte reads 0xff
//   SPI periodic ...   a periodic callback on the bus thread that reads 1+14
//                      bytes, as an IMU driver does, at 1 and 8 kHz, with the
//                      main thread asleep or running EKF3
//   SPI probe ...      ArduPilot's own ICM-4xxxx driver probing the bus; every
//                      byte it clocks
// DShot (BIO, PB1..PB4), through AP_HAL::RCOutput:
//   DSHOT frame ...    the frame on one pin, decoded from the edges that a
//                      second BIO core recorded, against the expected packet
//   DSHOT timing ...   bit period and high times over all recorded frames
//   DSHOT no_loss ...  writes without cork and two pushes within a frame's
//                      length: every frame on the pin, the last with the
//                      newest values
//   DSHOT push ...     processor time of cork/write/push, generator reports
//
// Times are in nanoseconds unless the name says otherwise.

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL_Baochip/RCOutput.h>
#include <AP_HAL_Baochip/SPIDevice.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_InertialSensor/AP_InertialSensor_Invensensev3.h>

#include <stdio.h>
#include <string.h>

#include "baochip_port.h"
#include "ekf.h"
#include "stats.h"

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

namespace {

const uint32_t FULL_RUN_SAMPLES = 100000;
const uint32_t IMU_READ_BYTES = 15;
const uint32_t FIFO_READ_BYTES = 257;
const uint32_t DSHOT_BITS = 16;
const uint32_t EDGES_PER_FRAME = 2 * DSHOT_BITS;
const uint32_t MAX_RECORDED_FRAMES = 4;
const uint32_t SPI_DATA_BYTES = 6;
// ICM-42688: first data register, with the read flag.
const uint8_t IMU_DATA_REGISTER = 0x1d | 0x80;
// Frames of the simulated flight: ground and climb as warm-up for EKF3, then
// the manoeuvres in two halves, one per callback rate.
const uint32_t EKF_WARM_UP_FRAMES = 28000;
const uint32_t EKF_MEASURED_FRAMES = 8000;

uint32_t scaled(uint32_t full, uint32_t at_least)
{
    const uint64_t count = uint64_t(full) * port_test_samples() / FULL_RUN_SAMPLES;
    return count < at_least ? at_least : uint32_t(count);
}

int64_t ticks_to_ns(uint64_t ticks)
{
    return int64_t(ticks * 1000u / (port_ticks_per_second() / 1000000u));
}

int64_t now_ns()
{
    return ticks_to_ns(port_ticks64());
}

void print_hex(const char *name, const uint8_t *bytes, uint32_t length)
{
    printf(" %s=", name);
    for (uint32_t i = 0; i < length; i++) {
        printf("%02x", bytes[i]);
    }
    if (length == 0) {
        printf("-");
    }
}

// Stands between ArduPilot's driver and the bus and prints every transfer.
class TraceDevice : public AP_HAL::Device {
public:
    explicit TraceDevice(Baochip::SPIDevice *device)
        : AP_HAL::Device(BUS_TYPE_SPI), _device(device)
    {
        set_device_bus(device->bus_num());
        set_device_address(device->get_bus_address());
    }
    ~TraceDevice() override { delete _device; }

    bool set_speed(Speed speed) override
    {
        printf("SPI probe set_speed=%s\n", speed == SPEED_HIGH ? "high" : "low");
        return _device->set_speed(speed);
    }

    bool transfer(const uint8_t *send, uint32_t send_len, uint8_t *recv, uint32_t recv_len) override
    {
        const bool ok = _device->transfer(send, send_len, recv, recv_len);
        printf("SPI probe transfer=%lu clock_hz=%lu ok=%d", (unsigned long)transfers++,
               (unsigned long)_device->bus().clock_hz(), int(ok));
        print_hex("sent", send, send_len);
        print_hex("received", recv, ok ? recv_len : 0);
        printf("\n");
        return ok;
    }

    AP_HAL::Semaphore *get_semaphore() override { return _device->get_semaphore(); }
    PeriodicHandle register_periodic_callback(uint32_t period_usec, PeriodicCb cb) override
    {
        return _device->register_periodic_callback(period_usec, cb);
    }
    bool adjust_periodic_callback(PeriodicHandle handle, uint32_t period_usec) override
    {
        return _device->adjust_periodic_callback(handle, period_usec);
    }

    static uint32_t transfers;

private:
    Baochip::SPIDevice *_device;
};

uint32_t TraceDevice::transfers;

// Bit period and high times of recorded DShot frames, in generator clocks.
struct WaveStats {
    void reset()
    {
        period_min = high_zero_min = high_one_min = UINT32_MAX;
        period_max = high_zero_max = high_one_max = 0;
        frames = wrong = 0;
    }
    static void note(uint32_t value, uint32_t &min, uint32_t &max)
    {
        min = value < min ? value : min;
        max = value > max ? value : max;
    }
    uint32_t period_min, period_max;
    uint32_t high_zero_min, high_zero_max;
    uint32_t high_one_min, high_one_max;
    uint32_t frames;
    uint32_t wrong;
};

class Tests {
public:
    void run();

private:
    void spi_open();
    void spi_transfers(uint32_t length);
    void spi_data_path();
    void spi_data_case(const char *name, bool ok, uint32_t expected_bytes, const uint8_t *received,
                       uint32_t length);
    void spi_periodic_idle(uint32_t rate_hz);
    void spi_periodic_under_ekf();
    void spi_periodic_report(const char *load, uint32_t rate_hz);
    void spi_probe();
    void imu_read();
    void set_callback_rate(uint32_t rate_hz, bool record);

    void dshot_rate(AP_HAL::RCOutput::output_mode mode, uint32_t rate_kbit);
    void dshot_frames(uint32_t rate_kbit, const uint16_t pwm[4], bool armed,
                      uint8_t disabled_mask);
    void recorder_start(uint8_t motor, uint32_t frames);
    uint32_t recorder_decode(uint32_t rate_kbit, uint32_t frames, uint16_t decoded[]);
    void restart_generator(uint32_t rate_kbit);
    void dshot_no_loss(uint32_t rate_kbit);
    void dshot_no_loss_report(uint32_t rate_kbit, const char *name, uint8_t motor,
                              const uint16_t expected[], uint32_t frames);
    void dshot_push_cost(uint32_t rate_kbit);
    void write_motors(const uint16_t pwm[4]);
    static uint16_t expected_packet(uint16_t pwm_us, bool armed);

    Baochip::SPIDevice *_device;
    AP_HAL::Device::PeriodicHandle _callback;
    volatile uint32_t _callback_period_us;
    volatile bool _callback_period_changed;
    volatile bool _callback_recording;
    volatile uint32_t _callback_calls;
    uint32_t _callback_failures;
    int64_t _callback_last_ns;
    Stats _callback_interval_error{-100000, 200};
    Stats _callback_work{0, 100};

    // What a byte sent on the bus reads back as: itself in the twin (MISO
    // wired to MOSI), 0xff on a Dabao (nothing connected).
    bool _spi_loopback;
    bool _spi_wire_known;

    Baochip::RCOutput *_rcout;
    WaveStats _wave;
    uint32_t _sent_before;
    uint32_t _waited_before;
    uint32_t _skipped_before;
};

// ------------------------------------------------------------------------ SPI

void Tests::spi_open()
{
    _device = static_cast<Baochip::SPIDevice *>(hal.spi->get_device_ptr("icm42688"));
    if (_device == nullptr) {
        AP_HAL::panic("no SPI device icm42688");
    }
    printf("SPI open devices=%u name=%s bus=%u address=%u\n", unsigned(hal.spi->get_count()),
           hal.spi->get_device_name(0), unsigned(_device->bus_num()),
           unsigned(_device->get_bus_address()));
}

// The time of one transfer at the device's high speed, seen from the caller,
// and its parts as the bus recorded them.
void Tests::spi_transfers(uint32_t length)
{
    const uint32_t wanted = scaled(2000, 50);
    const uint32_t bin = length > 64 ? 400 : 50;
    Stats call(0, bin);
    Stats to_interrupt(0, bin);
    Stats wake(0, 20);
    uint8_t buffer[FIFO_READ_BYTES];
    uint32_t failures = 0;
    WITH_SEMAPHORE(_device->get_semaphore());
    _device->set_speed(AP_HAL::Device::SPEED_HIGH);
    for (uint32_t i = 0; i < wanted + 1; i++) {
        memset(buffer, 0, sizeof(buffer));
        buffer[0] = IMU_DATA_REGISTER;
        const int64_t start = now_ns();
        const bool ok = length == IMU_READ_BYTES
                            ? _device->transfer(buffer, 1, buffer + 1, length - 1)
                            : _device->transfer_fullduplex(buffer, length);
        const int64_t end = now_ns();
        failures += !ok;
        if (i == 0 || !ok) {
            // the first transfer also sets the bus clock
            continue;
        }
        const Baochip::SPITransferTimes &times = _device->bus().last_transfer_times();
        call.add(int32_t(end - start));
        to_interrupt.add(int32_t(ticks_to_ns(times.interrupt - times.started)));
        wake.add(int32_t(ticks_to_ns(times.woken - times.interrupt)));
    }
    char fields[96];
    snprintf(fields, sizeof(fields), "bytes=%lu clock_hz=%lu failures=%lu what=call",
             (unsigned long)length, (unsigned long)_device->bus().clock_hz(),
             (unsigned long)failures);
    call.print("SPI transfer", fields);
    snprintf(fields, sizeof(fields), "bytes=%lu what=start_to_interrupt", (unsigned long)length);
    to_interrupt.print("SPI transfer", fields);
    snprintf(fields, sizeof(fields), "bytes=%lu what=interrupt_to_thread", (unsigned long)length);
    wake.print("SPI transfer", fields);
    printf("SPI last_byte bytes=%lu value=0x%02x\n", (unsigned long)length, buffer[length - 1]);
}

void Tests::spi_data_case(const char *name, bool ok, uint32_t expected_bytes,
                          const uint8_t *received, uint32_t length)
{
    const uint32_t clocked = _device->bus().last_transfer_times().bytes;
    printf("SPI data case=%s wire=%s clocked_bytes=%lu expected_bytes=%lu ok=%d", name,
           !_spi_wire_known ? "unknown" : _spi_loopback ? "loopback" : "open",
           (unsigned long)clocked, (unsigned long)expected_bytes,
           int(ok && _spi_wire_known && clocked == expected_bytes));
    print_hex("received", received, length);
    printf("\n");
}

// Every form of transfer the AP_HAL interface has, with distinct bytes: the
// number of bytes clocked, and what ends up in the caller's buffer. `echo` is
// what the wire answers to the bytes sent in the same positions.
void Tests::spi_data_path()
{
    const uint8_t pattern[SPI_DATA_BYTES] = {0x9d, 0x11, 0x22, 0x33, 0x44, 0x55};
    const uint8_t GUARD = 0xee;
    uint8_t answer[SPI_DATA_BYTES];
    uint8_t buffer[SPI_DATA_BYTES + 2];
    WITH_SEMAPHORE(_device->get_semaphore());
    _device->set_speed(AP_HAL::Device::SPEED_HIGH);

    // which wire: what four bytes read back as
    bool ok = _device->transfer_fullduplex(pattern, buffer, 4);
    _spi_loopback = ok && memcmp(buffer, pattern, 4) == 0;
    const uint8_t all_ones[4] = {0xff, 0xff, 0xff, 0xff};
    _spi_wire_known = ok && (_spi_loopback || memcmp(buffer, all_ones, 4) == 0);
    spi_data_case("which_wire", ok, 4, buffer, 4);
    for (uint32_t i = 0; i < SPI_DATA_BYTES; i++) {
        answer[i] = _spi_loopback ? pattern[i] : 0xff;
    }
    // what comes in while zeros go out
    const uint8_t idle = _spi_loopback ? 0x00 : 0xff;

    // 2 bytes out, then 4 in: 6 bytes clocked, the 4 that came in last land
    // at the start of the receive buffer and nothing is written behind them
    memset(buffer, GUARD, sizeof(buffer));
    ok = _device->transfer(pattern, 2, buffer, 4);
    for (uint32_t i = 0; i < 4; i++) {
        ok = ok && buffer[i] == idle;
    }
    ok = ok && buffer[4] == GUARD && buffer[5] == GUARD;
    spi_data_case("send_2_receive_4", ok, 6, buffer, 6);

    // send only
    ok = _device->transfer(pattern, SPI_DATA_BYTES, nullptr, 0);
    spi_data_case("send_only", ok, SPI_DATA_BYTES, nullptr, 0);

    // receive only
    memset(buffer, GUARD, sizeof(buffer));
    ok = _device->transfer(nullptr, 0, buffer, SPI_DATA_BYTES);
    for (uint32_t i = 0; i < SPI_DATA_BYTES; i++) {
        ok = ok && buffer[i] == idle;
    }
    ok = ok && buffer[SPI_DATA_BYTES] == GUARD;
    spi_data_case("receive_only", ok, SPI_DATA_BYTES, buffer, SPI_DATA_BYTES + 1);

    // full duplex into another buffer
    memset(buffer, GUARD, sizeof(buffer));
    ok = _device->transfer_fullduplex(pattern, buffer, SPI_DATA_BYTES);
    ok = ok && memcmp(buffer, answer, SPI_DATA_BYTES) == 0 && buffer[SPI_DATA_BYTES] == GUARD;
    spi_data_case("fullduplex", ok, SPI_DATA_BYTES, buffer, SPI_DATA_BYTES + 1);

    // full duplex in place
    memset(buffer, GUARD, sizeof(buffer));
    memcpy(buffer, pattern, SPI_DATA_BYTES);
    ok = _device->transfer_fullduplex(buffer, SPI_DATA_BYTES);
    ok = ok && memcmp(buffer, answer, SPI_DATA_BYTES) == 0 && buffer[SPI_DATA_BYTES] == GUARD;
    spi_data_case("fullduplex_in_place", ok, SPI_DATA_BYTES, buffer, SPI_DATA_BYTES + 1);

    // transfer() with one buffer for both parts: on ChibiOS a full-duplex
    // transfer of that length in place, not twice the length
    memset(buffer, GUARD, sizeof(buffer));
    memcpy(buffer, pattern, SPI_DATA_BYTES);
    ok = _device->transfer(buffer, SPI_DATA_BYTES, buffer, SPI_DATA_BYTES);
    ok = ok && memcmp(buffer, answer, SPI_DATA_BYTES) == 0 && buffer[SPI_DATA_BYTES] == GUARD;
    spi_data_case("transfer_same_buffer", ok, SPI_DATA_BYTES, buffer, SPI_DATA_BYTES + 1);
}

// The periodic callback: one sensor read, as an IMU driver's.
void Tests::imu_read()
{
    const int64_t start = now_ns();
    if (_callback_period_changed) {
        _callback_period_changed = false;
        _device->adjust_periodic_callback(_callback, _callback_period_us);
        _callback_last_ns = 0;
        return;
    }
    const uint8_t reg = IMU_DATA_REGISTER;
    uint8_t data[IMU_READ_BYTES - 1];
    const bool ok = _device->transfer(&reg, 1, data, sizeof(data));
    if (!_callback_recording) {
        _callback_last_ns = 0;
        return;
    }
    _callback_failures += !ok;
    if (_callback_last_ns != 0) {
        _callback_interval_error.add(
            int32_t(start - _callback_last_ns - int64_t(_callback_period_us) * 1000));
    }
    _callback_last_ns = start;
    _callback_work.add(int32_t(now_ns() - start));
    _callback_calls = _callback_calls + 1;
}

// The period can only be changed from the bus thread, so the callback does it.
void Tests::set_callback_rate(uint32_t rate_hz, bool record)
{
    _callback_recording = false;
    _callback_period_us = 1000000u / rate_hz;
    if (_callback == nullptr) {
        _callback = _device->register_periodic_callback(
            _callback_period_us, FUNCTOR_BIND_MEMBER(&Tests::imu_read, void));
        if (_callback == nullptr) {
            AP_HAL::panic("could not register the periodic callback");
        }
        // A new bus thread looks for its first callback after up to 50 ms.
        hal.scheduler->delay(60);
    } else {
        _callback_period_changed = true;
        while (_callback_period_changed) {
            hal.scheduler->delay(1);
        }
    }
    hal.scheduler->delay(5);
    _callback_interval_error.reset();
    _callback_work.reset();
    _callback_calls = 0;
    _callback_failures = 0;
    _callback_recording = record;
}

void Tests::spi_periodic_report(const char *load, uint32_t rate_hz)
{
    _callback_recording = false;
    hal.scheduler->delay(2);
    char fields[96];
    snprintf(fields, sizeof(fields), "rate_hz=%lu load=%s failures=%lu what=interval_error",
             (unsigned long)rate_hz, load, (unsigned long)_callback_failures);
    _callback_interval_error.print("SPI periodic", fields);
    snprintf(fields, sizeof(fields), "rate_hz=%lu load=%s what=callback_time",
             (unsigned long)rate_hz, load);
    _callback_work.print("SPI periodic", fields);
    port_console_flush();
}

void Tests::spi_periodic_idle(uint32_t rate_hz)
{
    const uint32_t wanted = scaled(5 * rate_hz, 100);
    set_callback_rate(rate_hz, true);
    while (_callback_calls < wanted) {
        hal.scheduler->delay(10);
        port_progress();
    }
    spi_periodic_report("idle", rate_hz);
}

// EKF3 flies the simulated flight in the main thread, below the bus thread:
// ground and climb as warm-up, the manoeuvres with the callback at 1 kHz and
// then at 8 kHz.
void Tests::spi_periodic_under_ekf()
{
    const uint32_t warm_up = scaled(EKF_WARM_UP_FRAMES, 50);
    const uint32_t measured = scaled(EKF_MEASURED_FRAMES, 50);
    const uint32_t rates[] = {1000, 8000};
    uint32_t frame = 0;
    set_callback_rate(1000, false);
    for (; frame < warm_up && ekf_feed(frame); frame++) {
        ekf_step(frame);
        port_progress();
    }
    for (const uint32_t rate_hz : rates) {
        const uint32_t end = frame + measured;
        set_callback_rate(rate_hz, true);
        const int64_t start = now_ns();
        for (; frame < end && ekf_feed(frame); frame++) {
            ekf_step(frame);
            port_progress();
        }
        printf("SPI ekf_load rate_hz=%lu frames_up_to=%lu elapsed_us=%ld ekf_initialised=%d\n",
               (unsigned long)rate_hz, (unsigned long)frame, long((now_ns() - start) / 1000),
               int(ekf_initialised()));
        spi_periodic_report("ekf3", rate_hz);
    }
    // park the callback
    set_callback_rate(20, false);
}

// ArduPilot's driver for the ICM-4xxxx family looks for its sensor. Nothing
// is connected, so it must give up cleanly.
void Tests::spi_probe()
{
    static AP_InertialSensor ins;
    Baochip::SPIDevice *device =
        static_cast<Baochip::SPIDevice *>(hal.spi->get_device_ptr("icm42688"));
    if (device == nullptr) {
        AP_HAL::panic("no SPI device icm42688");
    }
    const uint32_t failed_before = device->bus().failed_transfers();
    const int64_t start = now_ns();
    AP_InertialSensor_Backend *backend = AP_InertialSensor_Invensensev3::probe(
        ins, AP_HAL::OwnPtr<AP_HAL::Device>(new TraceDevice(device)), ROTATION_NONE);
    printf("SPI probe result=%s transfers=%lu failed_transfers=%lu elapsed_us=%ld\n",
           backend != nullptr ? "sensor_found" : "no_sensor", (unsigned long)TraceDevice::transfers,
           (unsigned long)(_device->bus().failed_transfers() - failed_before),
           long((now_ns() - start) / 1000));
}

// ---------------------------------------------------------------------- DShot

// Worked out here from the DShot definition, not taken from the driver:
// 11 bits of throttle, the telemetry bit, 4 bits of checksum.
uint16_t Tests::expected_packet(uint16_t pwm_us, bool armed)
{
    uint32_t throttle = 0;
    if (armed && pwm_us > 1000) {
        const uint32_t steps = 2u * (uint32_t(pwm_us > 2000 ? 2000 : pwm_us) - 1000u);
        throttle = (steps > 1999u ? 1999u : steps) + 48u;
    }
    const uint32_t value = throttle << 1;
    const uint32_t checksum = (value ^ (value >> 4) ^ (value >> 8)) & 0xfu;
    return uint16_t((value << 4) | checksum);
}

void Tests::write_motors(const uint16_t pwm[4])
{
    _rcout->cork();
    for (uint8_t chan = 0; chan < Baochip::RCOutput::NUM_CHANNELS; chan++) {
        _rcout->write(chan, pwm[chan]);
    }
    _rcout->push();
}

// Tells the recorder to watch one motor's pin for the edges of `frames` frames.
void Tests::recorder_start(uint8_t motor, uint32_t frames)
{
    port_io()->recorder_arm(2u << motor, frames * EDGES_PER_FRAME);
    // the recorder needs 100 us to note the pin's present state
    hal.scheduler->delay_microseconds(300);
}

// Reads the 16 bits of each recorded frame back from its 32 edges. Returns
// the number of frames whose edges came and made sense.
uint32_t Tests::recorder_decode(uint32_t rate_kbit, uint32_t frames, uint16_t decoded[])
{
    const uint32_t mask = (1u << IO_DSHOT_CLOCK_BITS) - 1u;
    const uint32_t bit_clocks = _rcout->generator_clock_hz() / (rate_kbit * 1000u);
    uint32_t clocks[MAX_RECORDED_FRAMES * EDGES_PER_FRAME];
    uint32_t states[MAX_RECORDED_FRAMES * EDGES_PER_FRAME];
    const uint32_t wanted = frames * EDGES_PER_FRAME;
    const uint32_t arrived = port_io()->recorder_read(clocks, states, wanted);
    if (arrived != wanted) {
        // the recorder still waits for edges: only a restart gets it back
        restart_generator(rate_kbit);
    }
    uint32_t good = 0;
    for (uint32_t frame = 0; frame < arrived / EDGES_PER_FRAME; frame++) {
        const uint32_t *clock = clocks + frame * EDGES_PER_FRAME;
        const uint32_t *state = states + frame * EDGES_PER_FRAME;
        uint16_t bits = 0;
        bool levels_ok = true;
        for (uint32_t bit = 0; bit < DSHOT_BITS; bit++) {
            const uint32_t high = (clock[2 * bit + 1] - clock[2 * bit]) & mask;
            // a zero is high for 3/8 of the bit, a one for 6/8
            const bool one = high > bit_clocks * 9u / 16u;
            bits = uint16_t((bits << 1) | one);
            if (one) {
                WaveStats::note(high, _wave.high_one_min, _wave.high_one_max);
            } else {
                WaveStats::note(high, _wave.high_zero_min, _wave.high_zero_max);
            }
            if (bit + 1 < DSHOT_BITS) {
                const uint32_t period = (clock[2 * bit + 2] - clock[2 * bit]) & mask;
                WaveStats::note(period, _wave.period_min, _wave.period_max);
            }
            levels_ok = levels_ok && state[2 * bit] != 0 && state[2 * bit + 1] == 0;
        }
        if (!levels_ok) {
            break;
        }
        decoded[good++] = bits;
    }
    return good;
}

void Tests::restart_generator(uint32_t rate_kbit)
{
    const AP_HAL::RCOutput::output_mode mode = rate_kbit == 600
                                                   ? AP_HAL::RCOutput::MODE_PWM_DSHOT600
                                                   : AP_HAL::RCOutput::MODE_PWM_DSHOT300;
    _rcout->set_output_mode(0xf, AP_HAL::RCOutput::MODE_PWM_NONE);
    _rcout->set_output_mode(0xf, mode);
}

// One set of four values: the frame on each motor's pin against what the
// DShot definition says it must be. A disabled channel must send motor stop
// whatever its value.
void Tests::dshot_frames(uint32_t rate_kbit, const uint16_t pwm[4], bool armed,
                         uint8_t disabled_mask)
{
    hal.util->set_soft_armed(armed);
    for (uint8_t motor = 0; motor < Baochip::RCOutput::NUM_CHANNELS; motor++) {
        const bool enabled = !(disabled_mask & (1u << motor));
        const uint16_t expected = expected_packet(pwm[motor], armed && enabled);
        uint16_t decoded = 0;
        recorder_start(motor, 1);
        write_motors(pwm);
        hal.scheduler->delay(1);
        const bool captured = recorder_decode(rate_kbit, 1, &decoded) == 1;
        const bool ok = captured && decoded == expected;
        _wave.frames++;
        _wave.wrong += !ok;
        printf("DSHOT frame rate_kbit=%lu motor=%u pwm_us=%u armed=%d enabled=%d expected=0x%04x "
               "decoded=0x%04x edges_recorded=%d ok=%d\n",
               (unsigned long)rate_kbit, unsigned(motor), unsigned(pwm[motor]), int(armed),
               int(enabled), unsigned(expected), unsigned(decoded), int(captured), int(ok));
    }
    port_progress();
}

// After a case of dshot_no_loss(): the frames on one motor's pin against the
// packets they must carry, and the driver's counters.
void Tests::dshot_no_loss_report(uint32_t rate_kbit, const char *name, uint8_t motor,
                                 const uint16_t expected[], uint32_t frames)
{
    hal.scheduler->delay(1);
    uint16_t decoded[MAX_RECORDED_FRAMES] = {};
    const uint32_t recorded = recorder_decode(rate_kbit, frames, decoded);
    bool ok = recorded == frames;
    for (uint32_t i = 0; i < frames; i++) {
        ok = ok && decoded[i] == expected_packet(expected[i], true);
    }
    const uint32_t sent = _rcout->frames_sent() - _sent_before;
    const uint32_t skipped = _rcout->frames_skipped() - _skipped_before;
    ok = ok && sent == frames && skipped == 0;
    printf("DSHOT no_loss rate_kbit=%lu case=%s motor=%u frames_wanted=%lu sent=%lu waited=%lu "
           "skipped=%lu frames_recorded=%lu last_expected=0x%04x last_decoded=0x%04x ok=%d\n",
           (unsigned long)rate_kbit, name, unsigned(motor), (unsigned long)frames,
           (unsigned long)sent, (unsigned long)(_rcout->frames_waited() - _waited_before),
           (unsigned long)skipped, (unsigned long)recorded,
           unsigned(expected_packet(expected[frames - 1], true)), unsigned(decoded[frames - 1]),
           int(ok));
    port_progress();
}

// Commands that come while the frame before is still on the pins: four
// writes without cork (four frames, the last with all four new values) and
// two pushes one right after the other. No frame may be dropped.
void Tests::dshot_no_loss(uint32_t rate_kbit)
{
    const uint16_t before[4] = {1500, 1500, 1500, 1500};
    const uint16_t after[4] = {1111, 1222, 1333, 1444};
    const uint8_t last_motor = Baochip::RCOutput::NUM_CHANNELS - 1;
    hal.util->set_soft_armed(true);

    write_motors(before);
    hal.scheduler->delay(1);
    recorder_start(last_motor, 4);
    _sent_before = _rcout->frames_sent();
    _waited_before = _rcout->frames_waited();
    _skipped_before = _rcout->frames_skipped();
    for (uint8_t chan = 0; chan < Baochip::RCOutput::NUM_CHANNELS; chan++) {
        _rcout->write(chan, after[chan]);
    }
    // the last motor keeps its old value until the fourth write
    const uint16_t uncorked[4] = {before[last_motor], before[last_motor], before[last_motor],
                                  after[last_motor]};
    dshot_no_loss_report(rate_kbit, "uncorked_writes", last_motor, uncorked, 4);

    const uint8_t motor = 1;
    recorder_start(motor, 2);
    _sent_before = _rcout->frames_sent();
    _waited_before = _rcout->frames_waited();
    _skipped_before = _rcout->frames_skipped();
    write_motors(before);
    write_motors(after);
    const uint16_t pushes[2] = {before[motor], after[motor]};
    dshot_no_loss_report(rate_kbit, "two_pushes", motor, pushes, 2);
}

// Processor time of one cork/write/push at 1 kHz, and what the generator
// reported about every frame.
void Tests::dshot_push_cost(uint32_t rate_kbit)
{
    const uint32_t wanted = scaled(2000, 50);
    const uint32_t sent_before = _rcout->frames_sent();
    const uint32_t ended_before = _rcout->frames_ended();
    const uint32_t skipped_before = _rcout->frames_skipped();
    const uint32_t waited_before = _rcout->frames_waited();
    Stats cost(0, 20);
    Stats prepare(0, 8);
    Stats frame(0, 100);
    hal.util->set_soft_armed(true);
    for (uint32_t i = 0; i < wanted; i++) {
        const uint16_t pwm[4] = {uint16_t(1000 + i % 1000), uint16_t(2000 - i % 1000),
                                 uint16_t(1100 + i % 500), 1500};
        hal.scheduler->delay(1);
        const int64_t start = now_ns();
        write_motors(pwm);
        cost.add(int32_t(now_ns() - start));
        Baochip::DshotFrameTimes times;
        if (i > 0 && _rcout->last_ended_frame(times)) {
            prepare.add(int32_t(times.prepare_clocks));
            frame.add(int32_t(times.frame_clocks));
        }
    }
    char fields[96];
    snprintf(fields, sizeof(fields), "rate_kbit=%lu what=cork_write_push", (unsigned long)rate_kbit);
    cost.print("DSHOT push", fields);
    snprintf(fields, sizeof(fields), "rate_kbit=%lu what=prepare unit=generator_clocks",
             (unsigned long)rate_kbit);
    prepare.print("DSHOT generator", fields);
    snprintf(fields, sizeof(fields), "rate_kbit=%lu what=frame unit=generator_clocks",
             (unsigned long)rate_kbit);
    frame.print("DSHOT generator", fields);
    printf("DSHOT frames rate_kbit=%lu pushes=%lu sent=%lu ended=%lu waited=%lu skipped=%lu\n",
           (unsigned long)rate_kbit, (unsigned long)wanted,
           (unsigned long)(_rcout->frames_sent() - sent_before),
           (unsigned long)(_rcout->frames_ended() - ended_before),
           (unsigned long)(_rcout->frames_waited() - waited_before),
           (unsigned long)(_rcout->frames_skipped() - skipped_before));
}

void Tests::dshot_rate(AP_HAL::RCOutput::output_mode mode, uint32_t rate_kbit)
{
    const uint16_t values[][4] = {
        {1000, 1001, 1500, 2000},
        {1100, 1337, 1999, 1750},
        {2100, 900, 1024, 1976},
    };
    _rcout->set_output_mode(0xf, mode);
    uint32_t mask = 0;
    const bool mode_set = _rcout->get_output_mode(mask) == mode;
    printf("DSHOT open rate_kbit=%lu mode_set=%d channel_mask=0x%lx generator_clock_hz=%lu\n",
           (unsigned long)rate_kbit, int(mode_set), (unsigned long)mask,
           (unsigned long)_rcout->generator_clock_hz());
    if (!mode_set) {
        return;
    }
    _wave.reset();
    for (const auto &pwm : values) {
        dshot_frames(rate_kbit, pwm, true, 0);
    }
    dshot_frames(rate_kbit, values[1], false, 0);
    // a disabled channel sends motor stop although it has a throttle value
    _rcout->disable_ch(2);
    const uint16_t with_disabled[4] = {1200, 1300, 1400, 1500};
    dshot_frames(rate_kbit, with_disabled, true, 1u << 2);
    _rcout->enable_ch(2);
    printf("DSHOT timing rate_kbit=%lu unit=generator_clocks frames=%lu wrong=%lu "
           "bit_period_min=%lu bit_period_max=%lu high_zero_min=%lu high_zero_max=%lu "
           "high_one_min=%lu high_one_max=%lu\n",
           (unsigned long)rate_kbit, (unsigned long)_wave.frames, (unsigned long)_wave.wrong,
           (unsigned long)_wave.period_min, (unsigned long)_wave.period_max,
           (unsigned long)_wave.high_zero_min, (unsigned long)_wave.high_zero_max,
           (unsigned long)_wave.high_one_min, (unsigned long)_wave.high_one_max);
    dshot_no_loss(rate_kbit);
    dshot_push_cost(rate_kbit);
    port_console_flush();
}

void Tests::run()
{
    printf("HALTEST start tick_hz=%u ticks_per_second=%lu\n", unsigned(PORT_TICK_HZ),
           (unsigned long)port_ticks_per_second());
    spi_open();
    spi_transfers(IMU_READ_BYTES);
    spi_transfers(FIFO_READ_BYTES);
    spi_data_path();
    port_console_flush();
    spi_probe();
    port_console_flush();
    spi_periodic_idle(1000);
    spi_periodic_idle(8000);
    spi_periodic_under_ekf();

    _rcout = static_cast<Baochip::RCOutput *>(hal.rcout);
    for (uint8_t chan = 0; chan < Baochip::RCOutput::NUM_CHANNELS; chan++) {
        _rcout->enable_ch(chan);
    }
    dshot_rate(AP_HAL::RCOutput::MODE_PWM_DSHOT600, 600);
    dshot_rate(AP_HAL::RCOutput::MODE_PWM_DSHOT300, 300);
    _rcout->set_output_mode(0xf, AP_HAL::RCOutput::MODE_PWM_NONE);
    printf("HALTEST end\n");
    port_exit(0);
}

Tests tests;

class TestCallbacks : public AP_HAL::HAL::Callbacks {
public:
    void setup() override { tests.run(); }
    void loop() override {}
};

TestCallbacks callbacks;

}

extern "C" int main(void)
{
    hal.run(0, nullptr, &callbacks);
    return 0;
}
