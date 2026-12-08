// The HAL object: scheduler, semaphores, clock, console, Util, the SPI bus and
// the motor outputs are real; parameter storage is RAM; there is no I2C bus;
// every other device class is still AP_HAL_Empty's.

#include "HAL_Baochip_Class.h"

#include <AP_HAL_Empty/AP_HAL_Empty_Private.h>

#include "RCOutput.h"
#include "SPIDevice.h"
#include "Scheduler.h"
#include "Storage.h"
#include "UARTDriver.h"
#include "Util.h"
#include "baochip_port.h"

namespace {

const uint32_t MAIN_THREAD_STACK_BYTES = 32768;

Baochip::UARTDriver console_driver;
Baochip::Scheduler scheduler_instance;
Baochip::Util util_instance;

// No I2C driver yet: every probe finds no device. (AP_HAL_Empty's manager
// hands out devices whose transfers "succeed" without touching the buffer.)
class NoI2CDeviceManager : public AP_HAL::I2CDeviceManager {
public:
    AP_HAL::I2CDevice *get_device_ptr(uint8_t, uint8_t, uint32_t, bool, uint32_t) override
    {
        return nullptr;
    }
    uint32_t get_bus_mask() const override { return 0; }
    uint32_t get_bus_mask_external() const override { return 0; }
    uint32_t get_bus_mask_internal() const override { return 0; }
};

NoI2CDeviceManager i2c_manager;
Baochip::SPIDeviceManager spi_manager;
Empty::AnalogIn analog_in;
Baochip::Storage storage_driver;
Empty::GPIO gpio_driver;
Empty::RCInput rc_input;
Baochip::RCOutput rc_output;
Empty::OpticalFlow optical_flow;
Empty::Flash flash_driver;

// serial0 is the console unless a build links Baochip::board_serial() and
// chooses the drivers of the serial ports itself (the whole-vehicle test:
// simulated ground station and GPS; the real-GPS tests: UART2, see
// HostUART.h). Where it chooses none, serial0 stays the console.
AP_HAL::UARTDriver *serial_port(uint8_t index, AP_HAL::UARTDriver *fallback)
{
    AP_HAL::UARTDriver *chosen = nullptr;
    if (Baochip::board_serial != nullptr) {
        chosen = Baochip::board_serial(index);
    }
    return chosen != nullptr ? chosen : fallback;
}

HAL_Baochip hal_baochip;
AP_HAL::HAL::Callbacks *main_callbacks;

void main_thread(void *)
{
    scheduler_instance.set_main_thread();
    hal_baochip.scheduler->init();
    hal_baochip.console->begin(115200);
    main_callbacks->setup();
    hal_baochip.scheduler->set_system_initialized();
    for (;;) {
        main_callbacks->loop();
        scheduler_instance.main_loop_done();
        // A loop that never waits for an IMU sample must still let the
        // lower-priority threads run, as on ChibiOS.
        if (!scheduler_instance.check_called_boost()) {
            hal_baochip.scheduler->delay_microseconds(50);
        }
    }
}

}

HAL_Baochip::HAL_Baochip()
    : AP_HAL::HAL(serial_port(0, &console_driver), // serial0: console
                  serial_port(1, nullptr),
                  serial_port(2, nullptr),
                  serial_port(3, nullptr),
                  serial_port(4, nullptr),
                  serial_port(5, nullptr),
                  serial_port(6, nullptr),
                  serial_port(7, nullptr),
                  serial_port(8, nullptr),
                  serial_port(9, nullptr),
                  &i2c_manager,
                  &spi_manager,
                  nullptr, // wspi
                  &analog_in,
                  &storage_driver,
                  &console_driver,
                  &gpio_driver,
                  &rc_input,
                  &rc_output,
                  &scheduler_instance,
                  &util_instance,
                  &optical_flow,
                  &flash_driver,
#if HAL_WITH_DSP
                  nullptr,
#endif
                  nullptr) // can
{
}

void HAL_Baochip::run(int, char *const[], Callbacks *callbacks) const
{
    main_callbacks = callbacks;
    port_start(main_thread, MAIN_THREAD_STACK_BYTES, Baochip::PRIORITY_LEVEL_MAIN);
}

const AP_HAL::HAL &AP_HAL::get_HAL()
{
    return hal_baochip;
}

AP_HAL::HAL &AP_HAL::get_HAL_mutable()
{
    return hal_baochip;
}
