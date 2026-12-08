// Motor outputs: DShot300 or DShot600 for four motors on PB1..PB4, made by
// one BIO core. All four frames start together when push() is called, so the
// output follows whatever thread calls it (Copter's rate thread at its rate).
// A push that comes while the frame before is still on the pins waits for
// its end (at most 56 us).
//
// No telemetry, no bidirectional DShot, no DShot commands, no PWM modes.
#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/RCOutput.h>

#include "AP_HAL_Baochip_Namespace.h"

namespace Baochip {

// What the generator reported about a frame that has ended.
struct DshotFrameTimes {
    // port_ticks64() just before the packets were handed to the generator.
    uint64_t sent_ticks;
    // Generator clocks from taking the packets to the first edge on the pins.
    uint32_t prepare_clocks;
    // Generator clocks from the first edge to the end of the frame.
    uint32_t frame_clocks;
};

class RCOutput : public AP_HAL::RCOutput {
public:
    static const uint8_t NUM_CHANNELS = 4;

    void init() override {}
    void set_freq(uint32_t chmask, uint16_t freq_hz) override;
    uint16_t get_freq(uint8_t chan) override;
    void enable_ch(uint8_t chan) override;
    void disable_ch(uint8_t chan) override;
    void write(uint8_t chan, uint16_t period_us) override;
    void cork() override;
    void push() override;
    uint16_t read(uint8_t chan) override;
    void read(uint16_t *period_us, uint8_t len) override;
    void set_output_mode(uint32_t mask, enum output_mode mode) override;
    enum output_mode get_output_mode(uint32_t &mask) override;

    // The DShot packet for a PWM value, as AP_HAL_ChibiOS makes it.
    static uint16_t dshot_packet(uint16_t pwm_us, bool armed);

    // Clock of the generator's counters, 0 while no DShot mode is set.
    uint32_t generator_clock_hz() const { return _generator_clock_hz; }
    uint32_t frames_sent() const { return _frames_sent; }
    uint32_t frames_ended() const { return _frames_ended; }
    // Frames that waited for the frame before to leave the pins.
    uint32_t frames_waited() const { return _frames_waited; }
    // Frames not sent: the generator never reported the end of the frame before.
    uint32_t frames_skipped() const { return _frames_skipped; }
    // The latest frame that the generator reported as ended; false before the first.
    bool last_ended_frame(DshotFrameTimes &times);

private:
    void send();
    bool wait_for_frame_end();
    bool collect_ended_frame();

    HAL_Semaphore _lock;

    uint16_t _period_us[NUM_CHANNELS];
    uint16_t _freq_hz;
    uint8_t _enabled_mask;
    enum output_mode _mode;
    bool _corked;
    bool _frame_on_pins;
    uint32_t _generator_clock_hz;
    uint32_t _frames_sent;
    uint32_t _frames_ended;
    uint32_t _frames_waited;
    uint32_t _frames_skipped;
    uint64_t _sent_ticks;
    DshotFrameTimes _ended;
};

}
