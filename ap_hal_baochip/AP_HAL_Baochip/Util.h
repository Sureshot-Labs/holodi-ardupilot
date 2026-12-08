#pragma once

#include <AP_HAL/AP_HAL.h>

#include "AP_HAL_Baochip_Namespace.h"

class Baochip::Util : public AP_HAL::Util {
public:
    // Bytes the C library's heap can still grow by.
    uint32_t available_memory() override;
    // The chip's RTC is not wired up yet: no wall-clock time.
    void set_hw_rtc(uint64_t) override {}
    uint64_t get_hw_rtc() const override { return 0; }
    // No safety switch on the board.
    enum safety_state safety_switch_state() override { return SAFETY_NONE; }
};
