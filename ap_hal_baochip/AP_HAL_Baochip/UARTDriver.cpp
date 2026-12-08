#include "UARTDriver.h"

#include <AP_Common/ExpandingString.h>

#include "baochip_port.h"

using namespace Baochip;

void UARTDriver::_begin(uint32_t, uint16_t, uint16_t)
{
    _initialized = true;
}

uint32_t UARTDriver::txspace()
{
    return 4096;
}

size_t UARTDriver::_write(const uint8_t *buffer, size_t size)
{
    if (!_initialized) {
        return 0;
    }
    WITH_SEMAPHORE(_write_mutex);
    port_console_write(reinterpret_cast<const char *>(buffer), size);
    return size;
}

ssize_t UARTDriver::_read(uint8_t *, uint16_t)
{
    return 0;
}

#if HAL_UART_STATS_ENABLED
void UARTDriver::uart_info(ExpandingString &str, StatsTracker &, const uint32_t)
{
    str.printf("BAOCHIP console\n");
}
#endif
