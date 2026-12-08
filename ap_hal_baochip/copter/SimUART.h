// A serial port whose other end is inside the test: the simulated ground
// station (serial0), a second telemetry link (serial1) or the simulated GPS
// receiver (serial3). The vehicle side
// is an ordinary AP_HAL::UARTDriver; the two byte queues stand for the wire.
#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/RingBuffer.h>

namespace Sim {

class UART : public AP_HAL::UARTDriver {
public:
    UART(uint32_t to_vehicle_bytes, uint32_t from_vehicle_bytes)
        : to_vehicle(to_vehicle_bytes), from_vehicle(from_vehicle_bytes)
    {
    }

    bool is_initialized() override { return _initialized; }
    bool tx_pending() override { return from_vehicle.available() != 0; }
    uint32_t txspace() override { return from_vehicle.space(); }
    uint32_t get_baud_rate() const override { return _baud; }
    uint32_t get_total_tx_bytes() const override { return _tx_bytes; }
    uint32_t get_total_rx_bytes() const override { return _rx_bytes; }

    // The test's end of the wire. One reader and one writer per queue.
    ByteBuffer to_vehicle;
    ByteBuffer from_vehicle;

protected:
    void _begin(uint32_t baud, uint16_t, uint16_t) override
    {
        if (baud != 0) {
            _baud = baud;
        }
        _initialized = true;
    }
    size_t _write(const uint8_t *buffer, size_t size) override
    {
        const uint32_t written = from_vehicle.write(buffer, size);
        _tx_bytes += written;
        return written;
    }
    ssize_t _read(uint8_t *buffer, uint16_t count) override
    {
        const uint32_t got = to_vehicle.read(buffer, count);
        _rx_bytes += got;
        return ssize_t(got);
    }
    void _end() override { _initialized = false; }
    void _flush() override {}
    uint32_t _available() override { return to_vehicle.available(); }
    bool _discard_input() override
    {
        to_vehicle.clear();
        return true;
    }

private:
    bool _initialized;
    uint32_t _baud;
    uint32_t _tx_bytes;
    uint32_t _rx_bytes;
};

// serial0: the telemetry link to the simulated ground station.
extern UART gcs_port;
// serial1: a second telemetry port, drained at its baud rate.
extern UART telem2_port;
// serial3: the simulated u-blox receiver.
extern UART gps_port;

}
