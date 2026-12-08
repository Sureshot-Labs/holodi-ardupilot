// SPI devices on the chip's SPIM2 controller (PC0 clock, PC1 MOSI, PC2 MISO,
// PC3 chip select: the only SPI on a Dabao's header). Transfers run by DMA;
// the calling thread sleeps until the controller's end-of-transfer interrupt.
#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/SPIDevice.h>

#include "AP_HAL_Baochip_Namespace.h"
#include "Semaphores.h"

namespace Baochip {

// Longest transfer: the size of the controller's DMA buffers.
const uint32_t SPI_MAX_TRANSFER_BYTES = 1024;

struct SPIDeviceDesc {
    const char *name;
    uint8_t bus;
    uint8_t device;
    // The controller divides its clock by an even number: a device gets the
    // fastest step that is not above these.
    uint32_t lowspeed_hz;
    uint32_t highspeed_hz;
};

// The latest transfer: how many bytes were clocked, and when its parts
// happened in port_ticks64() units.
struct SPITransferTimes {
    uint32_t bytes;
    uint64_t started;
    uint64_t interrupt;
    uint64_t woken;
};

// One controller: its lock, its thread for periodic callbacks and the
// transfer itself. As AP_HAL_ChibiOS's DeviceBus.
class SPIBus {
public:
    bool open();
    // Both need the lock held by the caller.
    bool set_clock(uint32_t hz);
    const uint8_t *transfer(const uint8_t *tx, uint32_t length);

    AP_HAL::Device::PeriodicHandle register_periodic_callback(uint32_t period_usec,
                                                              AP_HAL::Device::PeriodicCb cb);
    bool adjust_periodic_callback(AP_HAL::Device::PeriodicHandle handle, uint32_t period_usec);

    uint32_t clock_hz() const { return _clock_hz; }
    const SPITransferTimes &last_transfer_times() const { return _times; }
    uint32_t failed_transfers() const { return _failed_transfers; }

    HAL_Semaphore semaphore;
    // For whoever holds the lock: room to put a transfer together.
    uint8_t scratch[SPI_MAX_TRANSFER_BYTES];

private:
    struct Callback {
        Callback *next;
        AP_HAL::Device::PeriodicCb cb;
        uint32_t period_usec;
        uint64_t next_usec;
    };

    static void interrupt();
    void bus_thread();

    HAL_BinarySemaphore _done;
    Callback *_callbacks;
    bool _open;
    bool _thread_started;
    uint32_t _perclk_hz;
    uint32_t _clock_hz;
    uint32_t _failed_transfers;
    SPITransferTimes _times;
    volatile uint64_t _interrupt_ticks;
};

class SPIDevice : public AP_HAL::SPIDevice {
public:
    SPIDevice(SPIBus &bus, const SPIDeviceDesc &desc);

    bool set_speed(AP_HAL::Device::Speed speed) override;
    bool transfer(const uint8_t *send, uint32_t send_len, uint8_t *recv, uint32_t recv_len) override;
    bool transfer_fullduplex(const uint8_t *send, uint8_t *recv, uint32_t len) override;
    bool transfer_fullduplex(uint8_t *send_recv, uint32_t len) override;
    AP_HAL::Semaphore *get_semaphore() override { return &_bus.semaphore; }
    AP_HAL::Device::PeriodicHandle register_periodic_callback(uint32_t period_usec,
                                                              AP_HAL::Device::PeriodicCb cb) override;
    bool adjust_periodic_callback(AP_HAL::Device::PeriodicHandle handle,
                                  uint32_t period_usec) override;

    SPIBus &bus() { return _bus; }

private:
    SPIBus &_bus;
    const SPIDeviceDesc &_desc;
    uint32_t _speed_hz;
};

class SPIDeviceManager : public AP_HAL::SPIDeviceManager {
public:
    AP_HAL::SPIDevice *get_device_ptr(const char *name) override;
    uint8_t get_count() override;
    const char *get_device_name(uint8_t idx) override;
};

}
