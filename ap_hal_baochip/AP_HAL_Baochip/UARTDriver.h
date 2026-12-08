// The console: output only, through the port's console buffer.
#pragma once

#include <AP_HAL/AP_HAL.h>

#include "AP_HAL_Baochip_Namespace.h"

class Baochip::UARTDriver : public AP_HAL::UARTDriver {
public:
    bool is_initialized() override { return _initialized; }
    bool tx_pending() override { return false; }
    uint32_t txspace() override;

#if HAL_UART_STATS_ENABLED
    void uart_info(ExpandingString &str, StatsTracker &stats, const uint32_t dt_ms) override;
#endif

protected:
    void _begin(uint32_t baud, uint16_t rx_space, uint16_t tx_space) override;
    size_t _write(const uint8_t *buffer, size_t size) override;
    ssize_t _read(uint8_t *buffer, uint16_t count) override WARN_IF_UNUSED;
    void _end() override { _initialized = false; }
    void _flush() override {}
    uint32_t _available() override { return 0; }
    bool _discard_input() override { return false; }

private:
    bool _initialized;
    // One write() from one thread stays in one piece.
    HAL_Semaphore _write_mutex;
};
