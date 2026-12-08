#include "RCOutput.h"

#include <AP_Math/AP_Math.h>

#include "baochip_port.h"

using namespace Baochip;

extern const AP_HAL::HAL &hal;

namespace {

const uint32_t CLOCK_MASK = (1u << IO_DSHOT_CLOCK_BITS) - 1u;
// DShot throttle values start here; below are commands, 0 is motor stop.
// (AP_HAL::RCOutput::DSHOT_ZERO_THROTTLE is not a static member.)
const uint16_t ZERO_THROTTLE = 48;
// A frame takes 53 us at DShot300 and 27 us at DShot600, plus 2.4 us before
// its first edge. A generator that has not reported the end of a frame after
// this long is not going to.
const uint32_t FRAME_END_TIMEOUT_US = 200;

}

void RCOutput::set_freq(uint32_t chmask, uint16_t freq_hz)
{
    if (chmask & ((1u << NUM_CHANNELS) - 1u)) {
        _freq_hz = freq_hz;
    }
}

uint16_t RCOutput::get_freq(uint8_t chan)
{
    return chan < NUM_CHANNELS ? _freq_hz : 0;
}

void RCOutput::enable_ch(uint8_t chan)
{
    WITH_SEMAPHORE(_lock);
    if (chan < NUM_CHANNELS) {
        _enabled_mask |= uint8_t(1u << chan);
    }
}

void RCOutput::disable_ch(uint8_t chan)
{
    WITH_SEMAPHORE(_lock);
    if (chan < NUM_CHANNELS) {
        _enabled_mask &= uint8_t(~(1u << chan));
    }
}

// DShot300 and DShot600 start the generator; any other mode stops it, since
// the pins make nothing else yet.
void RCOutput::set_output_mode(uint32_t mask, enum output_mode mode)
{
    WITH_SEMAPHORE(_lock);
    if (!(mask & ((1u << NUM_CHANNELS) - 1u)) || mode == _mode) {
        return;
    }
    const struct fc_io_host *io = port_io();
    uint32_t rate_kbit = 0;
    if (mode == MODE_PWM_DSHOT300) {
        rate_kbit = 300;
    } else if (mode == MODE_PWM_DSHOT600) {
        rate_kbit = 600;
    }
    _frame_on_pins = false;
    _generator_clock_hz = rate_kbit != 0 ? io->dshot_open(rate_kbit) : 0;
    if (_generator_clock_hz == 0) {
        io->dshot_close();
        _mode = MODE_PWM_NONE;
        return;
    }
    _mode = mode;
}

AP_HAL::RCOutput::output_mode RCOutput::get_output_mode(uint32_t &mask)
{
    mask = _generator_clock_hz != 0 ? (1u << NUM_CHANNELS) - 1u : 0;
    return _mode;
}

// The main thread and Copter's rate thread both send motor outputs. The lock
// is held wherever the generator and the state of its frame are touched:
// push(), a write() that sends, a change of mode. Between cork() and push()
// a write() only stores one value, which needs no lock, and a cork()/push()
// pair of one thread that another thread's pair cuts into is no better off
// with one: each lock would be given back between the calls.
void RCOutput::write(uint8_t chan, uint16_t period_us)
{
    if (chan >= NUM_CHANNELS) {
        return;
    }
    if (_corked) {
        _period_us[chan] = period_us;
        return;
    }
    WITH_SEMAPHORE(_lock);
    _period_us[chan] = period_us;
    send();
}

void RCOutput::cork()
{
    _corked = true;
}

void RCOutput::push()
{
    WITH_SEMAPHORE(_lock);
    _corked = false;
    send();
}

uint16_t RCOutput::read(uint8_t chan)
{
    return chan < NUM_CHANNELS ? _period_us[chan] : 0;
}

void RCOutput::read(uint16_t *period_us, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        period_us[i] = read(i);
    }
}

// Throttle 1000..2000 us becomes DShot 48..2047, a disarmed vehicle sends 0
// (motor stop), and the low four bits are the checksum: the mapping of
// AP_HAL_ChibiOS/RCOutput.cpp:1708-1731 and its create_dshot_packet()
// (1598-1615), without the telemetry bit and without reversible outputs.
uint16_t RCOutput::dshot_packet(uint16_t pwm_us, bool armed)
{
    uint16_t value = 0;
    if (armed && pwm_us != 0) {
        const uint16_t pwm = uint16_t(constrain_int16(int16_t(pwm_us), 1000, 2000));
        value = MIN(uint16_t(2 * (pwm - 1000)), uint16_t(1999));
        if (value != 0) {
            value += ZERO_THROTTLE;
        }
    }
    const uint16_t packet = uint16_t(value << 1);
    uint16_t checksum = 0;
    uint16_t data = packet;
    for (uint8_t i = 0; i < 3; i++) {
        checksum ^= data;
        data >>= 4;
    }
    return uint16_t((packet << 4) | (checksum & 0xf));
}

// The generator holds the times of the frame before until they are read.
bool RCOutput::collect_ended_frame()
{
    uint32_t tokens[3];
    if (!port_io()->dshot_take_tokens(tokens)) {
        return false;
    }
    _ended.sent_ticks = _sent_ticks;
    _ended.prepare_clocks = (tokens[1] - tokens[0]) & CLOCK_MASK;
    _ended.frame_clocks = (tokens[2] - tokens[1]) & CLOCK_MASK;
    _frames_ended++;
    _frame_on_pins = false;
    return true;
}

// The generator starts no frame while the one before is on the pins. A
// command that comes that early (two pushes within a frame's length, writes
// without cork) waits for the pins, at most 56 us, so that the newest values
// are the ones that go out. The wait spins: a sleep would last 100 us or more.
bool RCOutput::wait_for_frame_end()
{
    if (!_frame_on_pins || collect_ended_frame()) {
        return true;
    }
    _frames_waited++;
    const uint64_t give_up = port_micros64() + FRAME_END_TIMEOUT_US;
    while (!collect_ended_frame()) {
        if (port_micros64() >= give_up) {
            return false;
        }
    }
    return true;
}

// One frame for all four motors. A channel that is disabled or has no value
// yet sends motor stop: the generator always drives all four pins. Called
// with the lock held.
void RCOutput::send()
{
    if (_generator_clock_hz == 0) {
        return;
    }
    if (!wait_for_frame_end()) {
        _frames_skipped++;
        return;
    }
    const bool armed = hal.util->get_soft_armed();
    uint16_t packets[NUM_CHANNELS];
    for (uint8_t chan = 0; chan < NUM_CHANNELS; chan++) {
        const bool enabled = _enabled_mask & (1u << chan);
        packets[chan] = dshot_packet(_period_us[chan], armed && enabled);
    }
    _sent_ticks = port_ticks64();
    port_io()->dshot_send(packets);
    _frames_sent++;
    _frame_on_pins = true;
}

bool RCOutput::last_ended_frame(DshotFrameTimes &times)
{
    WITH_SEMAPHORE(_lock);
    if (_frames_ended == 0) {
        return false;
    }
    times = _ended;
    return true;
}
