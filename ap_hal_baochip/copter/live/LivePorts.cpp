// The serial ports of the live cases (Baochip::board_serial, see
// AP_HAL_Baochip/HAL_Baochip_Class.cpp), in place of copter/SimPorts.cpp:
//   serial0  MAVLink on UART2 (RX PB13, TX PB14, SERIAL0_BAUD's 115200): a
//            real ground station on the other end of the wire
//   serial3  the simulated u-blox GPS receiver (live/LiveBench.cpp)
// hal.console stays the board's text console.

#include <AP_HAL_Baochip/HAL_Baochip_Class.h>
#include <AP_HAL_Baochip/HostUART.h>

#include "SimUART.h"

namespace Sim {

UART gps_port(512, 256);

}

AP_HAL::UARTDriver *Baochip::board_serial(uint8_t index)
{
    switch (index) {
    case 0:
        // Null on a host image without the UART functions: serial0 is then
        // the console, and LiveBench.cpp ends the run with a message.
        return Baochip::HostUART::get();
    case 3:
        return &Sim::gps_port;
    default:
        return nullptr;
    }
}
