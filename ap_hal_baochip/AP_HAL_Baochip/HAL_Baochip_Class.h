#pragma once

#include <AP_HAL/AP_HAL.h>

class HAL_Baochip : public AP_HAL::HAL {
public:
    HAL_Baochip();
    // Starts FreeRTOS; setup() and loop() run in the main thread. Does not return.
    void run(int argc, char *const argv[], Callbacks *callbacks) const override;
};

namespace Baochip {
// Optional, see HAL_Baochip_Class.cpp: the driver of serial port `index`, or
// nullptr for none.
AP_HAL::UARTDriver *board_serial(uint8_t index) __attribute__((weak));
}
