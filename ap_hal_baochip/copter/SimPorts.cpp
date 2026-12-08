// The serial ports of the whole-vehicle test (Baochip::board_serial, see
// AP_HAL_Baochip/HAL_Baochip_Class.cpp):
//   serial0  MAVLink to the simulated ground station (SimGCS.cpp)
//   serial1  a second telemetry port whose far end only takes bytes at the
//            port's baud rate (SimGCS.cpp); SERIAL1_PROTOCOL is -1 in
//            defaults.parm, so it carries nothing unless a case sets it
//   serial3  the simulated u-blox GPS receiver (SimWorld.cpp)
// hal.console stays the board's text console.

#include <AP_HAL_Baochip/HAL_Baochip_Class.h>

#include "SimUART.h"

namespace Sim {

UART gcs_port(512, 1024);
UART telem2_port(64, 1024);
UART gps_port(512, 256);

}

AP_HAL::UARTDriver *Baochip::board_serial(uint8_t index)
{
    switch (index) {
    case 0:
        return &Sim::gcs_port;
    case 1:
        return &Sim::telem2_port;
    case 3:
        return &Sim::gps_port;
    default:
        return nullptr;
    }
}
