#include "HostUART.h"

#include <new>

#include "FreeRTOS.h"
#include "task.h"

#include "baochip_port.h"

using namespace Baochip;

namespace {

// Bytes taken from the host per call while draining the receiver.
const uint32_t DRAIN_CHUNK_BYTES = 64;

HostUART *uart2_instance;
HostUART *bio_instance;

bool host_has_uart()
{
    const struct fc_io_host *io = port_io();
    return io != nullptr && io->uart_magic == IO_HOST_UART_MAGIC;
}

// The BIO UART's functions follow the UART2 functions in the host's table.
bool host_has_bio_uart()
{
    const struct fc_io_host *io = port_io();
    return host_has_uart() && io->bio_uart_magic == IO_HOST_BIO_UART_MAGIC;
}

}

HostUART *HostUART::get()
{
    if (uart2_instance == nullptr && host_has_uart()) {
        // Made once, never freed; static storage keeps it off the heap.
        alignas(HostUART) static uint8_t storage[sizeof(HostUART)];
        uart2_instance = new (storage) HostUART(Line::UART2);
    }
    return uart2_instance;
}

HostUART *HostUART::get_bio()
{
    if (bio_instance == nullptr && host_has_bio_uart()) {
        alignas(HostUART) static uint8_t storage[sizeof(HostUART)];
        bio_instance = new (storage) HostUART(Line::BIO);
    }
    return bio_instance;
}

uint32_t HostUART::host_open(uint32_t baud)
{
    const struct fc_io_host *io = port_io();
    if (_line == Line::BIO) {
        return io->bio_uart_open(baud, _loopback ? IO_BIO_UART_LOOPBACK : 0);
    }
    return io->uart_open(baud);
}

uint32_t HostUART::host_read(uint8_t *buffer, uint32_t max)
{
    const struct fc_io_host *io = port_io();
    if (_line == Line::BIO) {
        return io->bio_uart_read(buffer, max, &_line_errors);
    }
    return io->uart_read(buffer, max, &_line_errors);
}

uint32_t HostUART::host_write(const uint8_t *buffer, uint32_t length)
{
    const struct fc_io_host *io = port_io();
    return _line == Line::BIO ? io->bio_uart_write(buffer, length)
                              : io->uart_write(buffer, length);
}

void HostUART::host_close()
{
    const struct fc_io_host *io = port_io();
    if (_line == Line::BIO) {
        io->bio_uart_close();
    } else {
        io->uart_close();
    }
}

uint32_t HostUART::source() const
{
    return _line == Line::BIO ? IO_SOURCE_BIO_UART : IO_SOURCE_UART;
}

void HostUART::uart2_interrupt()
{
    if (uart2_instance != nullptr) {
        uart2_instance->on_interrupt();
    }
}

void HostUART::bio_interrupt()
{
    if (bio_instance != nullptr) {
        bio_instance->on_interrupt();
    }
}

void HostUART::on_interrupt()
{
    if (_receiving) {
        _interrupts++;
        drain(_interrupt_bytes);
    }
}

void HostUART::drain(uint32_t &path_bytes)
{
    uint8_t chunk[DRAIN_CHUNK_BYTES];
    for (;;) {
        const uint32_t got = host_read(chunk, sizeof(chunk));
        const uint32_t kept = _rx.write(chunk, got);
        _ring_overruns += got - kept;
        path_bytes += kept;
        _rx_bytes += kept;
        if (got < sizeof(chunk)) {
            return;
        }
    }
}

void HostUART::timer_tick()
{
    taskENTER_CRITICAL();
    if (_receiving) {
        drain(_poll_bytes);
    }
    taskEXIT_CRITICAL();
    if (_tx_lock.take_nonblocking()) {
        push_tx();
        _tx_lock.give();
    }
}

void HostUART::push_tx()
{
    if (!_initialized) {
        return;
    }
    uint32_t waiting = 0;
    const uint8_t *next = _tx.readptr(waiting);
    if (next == nullptr || waiting == 0) {
        return;
    }
    const uint32_t taken = host_write(next, waiting);
    _tx.advance(taken);
}

void HostUART::stop_receiving()
{
    port_set_interrupt_handler(source(), nullptr);
    taskENTER_CRITICAL();
    _receiving = false;
    taskEXIT_CRITICAL();
}

void HostUART::_begin(uint32_t baud, uint16_t rx_space, uint16_t tx_space)
{
    if (baud == 0) {
        // AP_HAL convention: begin(0) keeps the rate the port has.
        baud = _baud;
    }
    if (baud == 0) {
        return;
    }
    const uint32_t rx_bytes = rx_space != 0 ? rx_space : DEFAULT_RX_BYTES;
    const uint32_t tx_bytes = tx_space != 0 ? tx_space : DEFAULT_TX_BYTES;
    stop_receiving();
    if (_rx.get_size() != rx_bytes) {
        _rx.set_size(rx_bytes);
    } else if (baud != _baud) {
        // Bytes received at the old rate are of no use at the new one.
        _rx.clear();
    }
    {
        WITH_SEMAPHORE(_tx_lock);
        if (_tx.get_size() != tx_bytes) {
            _tx.set_size(tx_bytes);
        }
    }
    _actual_baud = host_open(baud);
    _baud = baud;
    _initialized = _actual_baud != 0 && _rx.get_size() != 0 && _tx.get_size() != 0;
    if (!_initialized) {
        return;
    }
    if (!_timer_registered) {
        _timer_registered = true;
        AP_HAL::get_HAL().scheduler->register_timer_process(
            FUNCTOR_BIND_MEMBER(&HostUART::timer_tick, void));
    }
    _receiving = true;
    port_set_interrupt_handler(source(), _line == Line::BIO ? bio_interrupt : uart2_interrupt);
}

size_t HostUART::_write(const uint8_t *buffer, size_t size)
{
    if (!_initialized) {
        return 0;
    }
    WITH_SEMAPHORE(_tx_lock);
    const uint32_t queued = _tx.write(buffer, size);
    _tx_bytes += queued;
    push_tx();
    return queued;
}

ssize_t HostUART::_read(uint8_t *buffer, uint16_t count)
{
    if (!_initialized) {
        return -1;
    }
    return ssize_t(_rx.read(buffer, count));
}

void HostUART::_end()
{
    stop_receiving();
    _initialized = false;
    host_close();
}

void HostUART::_flush()
{
    WITH_SEMAPHORE(_tx_lock);
    push_tx();
}

bool HostUART::_discard_input()
{
    taskENTER_CRITICAL();
    _rx.clear();
    taskEXIT_CRITICAL();
    return true;
}

void HostUART::counters(Counters &out) const
{
    taskENTER_CRITICAL();
    out.interrupts = _interrupts;
    out.interrupt_bytes = _interrupt_bytes;
    out.poll_bytes = _poll_bytes;
    out.line_errors = _line_errors;
    out.ring_overruns = _ring_overruns;
    out.tx_bytes = _tx_bytes;
    out.actual_baud = _actual_baud;
    taskEXIT_CRITICAL();
}
