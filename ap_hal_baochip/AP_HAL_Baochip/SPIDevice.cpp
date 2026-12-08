#include "SPIDevice.h"

#include <string.h>

#include "Scheduler.h"

#include "baochip_port.h"

using namespace Baochip;

extern const AP_HAL::HAL &hal;

namespace {

// In place of a hwdef: the devices on the SPI bus of this board. The
// controller's steps near 16 MHz are 12.5, 16.6 and 24.9 MHz.
const SPIDeviceDesc DEVICE_TABLE[] = {
    {"icm42688", 2, 1, 1000000, 16700000},
};

const uint32_t BUS_THREAD_STACK_BYTES = 4096;
// Far longer than the longest transfer at the slowest clock in the table.
const uint32_t TRANSFER_TIMEOUT_US = 20000;
// The bus thread looks for new callbacks at least this often.
const uint32_t MAX_SLEEP_US = 50000;
const uint32_t MAX_DIVIDER = 255;

SPIBus spim2;
// The bus whose transfer the controller's interrupt ends.
SPIBus *interrupt_bus;

// The bus thread wakes on scheduler ticks. A callback whose times lie on
// ticks is called within microseconds of them; one whose times lie between
// two ticks can be a whole tick late whenever the rounding falls the other way.
uint64_t first_call_time(uint32_t period_usec)
{
    const uint64_t earliest = AP_HAL::micros64() + period_usec;
    return (earliest + PORT_TICK_US - 1) / PORT_TICK_US * PORT_TICK_US;
}

}

bool SPIBus::open()
{
    if (_open) {
        return true;
    }
    _perclk_hz = port_io()->spi_open(MAX_DIVIDER);
    if (_perclk_hz == 0) {
        return false;
    }
    _clock_hz = _perclk_hz / (2 * MAX_DIVIDER);
    interrupt_bus = this;
    port_set_interrupt_handler(IO_SOURCE_SPI, interrupt);
    _open = true;
    return true;
}

// The fastest clock the controller can make that is not above `hz`.
bool SPIBus::set_clock(uint32_t hz)
{
    if (!_open || hz == 0) {
        return false;
    }
    uint32_t divider = (_perclk_hz + 2 * hz - 1) / (2 * hz);
    if (divider < 1) {
        divider = 1;
    }
    if (divider > MAX_DIVIDER) {
        divider = MAX_DIVIDER;
    }
    const uint32_t clock_hz = _perclk_hz / (2 * divider);
    if (clock_hz == _clock_hz) {
        return true;
    }
    if (port_io()->spi_set_divider(divider) != 0) {
        return false;
    }
    _clock_hz = clock_hz;
    return true;
}

// Runs in the interrupt handler when the controller has finished a transfer.
void SPIBus::interrupt()
{
    interrupt_bus->_interrupt_ticks = port_ticks64();
    interrupt_bus->_done.signal_ISR();
}

// `length` bytes out of `tx` while as many come in; the calling thread
// sleeps meanwhile. Returns the received bytes, valid until the next
// transfer, or nullptr.
const uint8_t *SPIBus::transfer(const uint8_t *tx, uint32_t length)
{
    const struct fc_io_host *io = port_io();
    if (!_open || length == 0 || length > SPI_MAX_TRANSFER_BYTES) {
        return nullptr;
    }
    // A transfer that timed out may have left its completion behind.
    (void)_done.wait(0);
    _times.bytes = length;
    _times.started = port_ticks64();
    if (io->spi_start(tx, length) != 0 || !_done.wait(TRANSFER_TIMEOUT_US)) {
        _failed_transfers++;
        return nullptr;
    }
    _times.woken = port_ticks64();
    _times.interrupt = _interrupt_ticks;
    const uint8_t *received = io->spi_finish();
    if (received == nullptr) {
        _failed_transfers++;
    }
    return received;
}

AP_HAL::Device::PeriodicHandle SPIBus::register_periodic_callback(uint32_t period_usec,
                                                                  AP_HAL::Device::PeriodicCb cb)
{
    if (!_thread_started) {
        _thread_started = true;
        if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&SPIBus::bus_thread, void), "SPI2",
                                          BUS_THREAD_STACK_BYTES, AP_HAL::Scheduler::PRIORITY_SPI,
                                          0)) {
            AP_HAL::panic("no memory for the SPI bus thread");
        }
    }
    Callback *callback = NEW_NOTHROW Callback;
    if (callback == nullptr) {
        return nullptr;
    }
    callback->cb = cb;
    callback->period_usec = period_usec;
    callback->next_usec = first_call_time(period_usec);
    // The bus thread walks the list without a lock: link the entry in last.
    callback->next = _callbacks;
    _callbacks = callback;
    return callback;
}

bool SPIBus::adjust_periodic_callback(AP_HAL::Device::PeriodicHandle handle, uint32_t period_usec)
{
    for (Callback *callback = _callbacks; callback != nullptr; callback = callback->next) {
        if (callback == handle) {
            callback->period_usec = period_usec;
            callback->next_usec = first_call_time(period_usec);
            return true;
        }
    }
    return false;
}

// Calls every callback whose time has come, with the bus locked, then sleeps
// until the next one is due.
void SPIBus::bus_thread()
{
    for (;;) {
        uint64_t now = AP_HAL::micros64();
        for (Callback *callback = _callbacks; callback != nullptr; callback = callback->next) {
            if (now < callback->next_usec) {
                continue;
            }
            while (now >= callback->next_usec) {
                callback->next_usec += callback->period_usec;
            }
            WITH_SEMAPHORE(semaphore);
            callback->cb();
        }
        // ChibiOS's bus thread sleeps at least 100 us so that it cannot take
        // the whole processor. Here a sleep ends on a scheduler tick: until
        // the next tick at least does the same.
        now = AP_HAL::micros64();
        uint64_t wake_usec = now + MAX_SLEEP_US;
        for (Callback *callback = _callbacks; callback != nullptr; callback = callback->next) {
            if (callback->next_usec < wake_usec) {
                wake_usec = callback->next_usec;
            }
        }
        if (wake_usec <= now) {
            wake_usec = now + 1;
        }
        static_cast<Scheduler *>(hal.scheduler)->sleep_until_us(wake_usec);
    }
}

SPIDevice::SPIDevice(SPIBus &bus, const SPIDeviceDesc &desc)
    : _bus(bus), _desc(desc), _speed_hz(desc.lowspeed_hz)
{
    set_device_bus(desc.bus);
    set_device_address(desc.device);
}

bool SPIDevice::set_speed(AP_HAL::Device::Speed speed)
{
    _speed_hz = speed == AP_HAL::Device::SPEED_HIGH ? _desc.highspeed_hz : _desc.lowspeed_hz;
    return true;
}

// Chip select low, `send_len` bytes out, `recv_len` bytes in, chip select
// high: one DMA transfer of both parts. Zeros go out during the second part.
// As on ChibiOS, the same buffer and length for both parts means one
// full-duplex transfer of that length in place.
bool SPIDevice::transfer(const uint8_t *send, uint32_t send_len, uint8_t *recv, uint32_t recv_len)
{
    if (send != nullptr && send == recv && send_len == recv_len) {
        return transfer_fullduplex(recv, recv_len);
    }
    const uint32_t length = send_len + recv_len;
    if (length == 0 || length > SPI_MAX_TRANSFER_BYTES || !_bus.set_clock(_speed_hz)) {
        return false;
    }
    const uint8_t *tx = send;
    if (recv_len != 0) {
        if (send_len != 0) {
            memcpy(_bus.scratch, send, send_len);
        }
        memset(_bus.scratch + send_len, 0, recv_len);
        tx = _bus.scratch;
    }
    const uint8_t *received = _bus.transfer(tx, length);
    if (received == nullptr) {
        return false;
    }
    if (recv_len != 0) {
        memcpy(recv, received + send_len, recv_len);
    }
    return true;
}

bool SPIDevice::transfer_fullduplex(const uint8_t *send, uint8_t *recv, uint32_t len)
{
    if (!_bus.set_clock(_speed_hz)) {
        return false;
    }
    const uint8_t *received = _bus.transfer(send, len);
    if (received == nullptr) {
        return false;
    }
    memcpy(recv, received, len);
    return true;
}

// In place: what comes in replaces what went out.
bool SPIDevice::transfer_fullduplex(uint8_t *send_recv, uint32_t len)
{
    return transfer_fullduplex(send_recv, send_recv, len);
}

AP_HAL::Device::PeriodicHandle SPIDevice::register_periodic_callback(uint32_t period_usec,
                                                                     AP_HAL::Device::PeriodicCb cb)
{
    return _bus.register_periodic_callback(period_usec, cb);
}

bool SPIDevice::adjust_periodic_callback(AP_HAL::Device::PeriodicHandle handle,
                                         uint32_t period_usec)
{
    return _bus.adjust_periodic_callback(handle, period_usec);
}

AP_HAL::SPIDevice *SPIDeviceManager::get_device_ptr(const char *name)
{
    for (const SPIDeviceDesc &desc : DEVICE_TABLE) {
        if (strcmp(desc.name, name) != 0) {
            continue;
        }
        if (!spim2.open()) {
            return nullptr;
        }
        return NEW_NOTHROW SPIDevice(spim2, desc);
    }
    return nullptr;
}

uint8_t SPIDeviceManager::get_count()
{
    return uint8_t(ARRAY_SIZE(DEVICE_TABLE));
}

const char *SPIDeviceManager::get_device_name(uint8_t idx)
{
    return idx < ARRAY_SIZE(DEVICE_TABLE) ? DEVICE_TABLE[idx].name : nullptr;
}
