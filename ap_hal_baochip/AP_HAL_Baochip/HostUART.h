// The Dabao's two UARTs on the header as AP_HAL::UARTDrivers, through the
// host's functions (port/io_host.h):
//
//   get()      UART2 (RX PB13, TX PB14): every received byte raises
//              IO_SOURCE_UART. UART2 is also boot1's console (1,000,000 baud),
//              so the device on it must never send faster than 115200 baud.
//   get_bio()  the BIO UART (RX PC7, TX PC8), BIO cores 2 and 3: its 8-byte
//              receive FIFO raises IO_SOURCE_BIO_UART when it holds more than
//              three bytes; a send takes at most 8 bytes at a time.
//
// Receiving is interrupt-driven: the handler moves what the receiver holds
// into the receive ring. The timer thread does the same once a millisecond,
// which catches what no interrupt announced, and starts sending what waits in
// the transmit ring. Nothing waits for the wire: write() queues, read() takes
// what has arrived. On the BIO UART the timer thread's sends limit output to
// 8 bytes per millisecond (8 kB/s) beyond what write() itself hands over.
#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/RingBuffer.h>

#include "AP_HAL_Baochip_Namespace.h"

class Baochip::HostUART : public AP_HAL::UARTDriver {
public:
    // The one driver of UART2, made at the first call; nullptr when the host
    // that started the blob has no UART functions (one built before them).
    static HostUART *get();
    // The one driver of the BIO UART, made at the first call; nullptr when
    // the host has no BIO UART functions (one built before 2026-11-16 noon).
    static HostUART *get_bio();

    // BIO UART only, for tests: the receiver listens to the TX pin (PC8)
    // instead of PC7, a loopback without a wire. Applies from the next
    // begin(); UART2 ignores it.
    void set_loopback(bool on) { _loopback = on; }

    bool is_initialized() override { return _initialized; }
    bool tx_pending() override { return _tx.available() != 0; }
    uint32_t txspace() override { return _tx.space(); }
    uint32_t get_baud_rate() const override { return _baud; }
    uint32_t get_total_tx_bytes() const override { return _tx_bytes; }
    uint32_t get_total_rx_bytes() const override { return _rx_bytes; }
    uint32_t get_total_dropped_rx_bytes() const override { return _ring_overruns; }

    // What the receive path has seen since the first begin(): bytes moved by
    // the interrupt handler and by the timer thread's poll, interrupts taken,
    // bytes the receiver flagged with an error and dropped (on the BIO UART
    // also bytes lost to its full FIFO), bytes dropped because the receive
    // ring was full.
    struct Counters {
        uint32_t interrupts;
        uint32_t interrupt_bytes;
        uint32_t poll_bytes;
        uint32_t line_errors;
        uint32_t ring_overruns;
        uint32_t tx_bytes;
        // The rate the host's divider gives for the baud rate asked for.
        uint32_t actual_baud;
    };
    void counters(Counters &out) const;

    static const uint16_t DEFAULT_RX_BYTES = 1024;
    static const uint16_t DEFAULT_TX_BYTES = 512;

protected:
    void _begin(uint32_t baud, uint16_t rx_space, uint16_t tx_space) override;
    size_t _write(const uint8_t *buffer, size_t size) override;
    ssize_t _read(uint8_t *buffer, uint16_t count) override WARN_IF_UNUSED;
    void _end() override;
    void _flush() override;
    uint32_t _available() override { return _rx.available(); }
    bool _discard_input() override;

private:
    enum class Line : uint8_t { UART2, BIO };

    explicit HostUART(Line line) : _rx(0), _tx(0), _line(line) {}

    static void uart2_interrupt();
    static void bio_interrupt();
    void on_interrupt();
    // The host's functions of this line.
    uint32_t host_open(uint32_t baud);
    uint32_t host_read(uint8_t *buffer, uint32_t max);
    uint32_t host_write(const uint8_t *buffer, uint32_t length);
    void host_close();
    uint32_t source() const;
    void timer_tick();
    // Moves what the receiver holds into the ring; interrupts must be off.
    void drain(uint32_t &path_bytes);
    // Hands the next contiguous piece of the transmit ring to the host when
    // the transmitter is idle. Needs _tx_lock.
    void push_tx();
    void stop_receiving();

    ByteBuffer _rx;
    ByteBuffer _tx;
    const Line _line;
    bool _loopback{false};
    HAL_Semaphore _tx_lock;
    volatile bool _receiving{false};
    bool _initialized{false};
    bool _timer_registered{false};
    uint32_t _baud{0};
    uint32_t _actual_baud{0};
    uint32_t _rx_bytes{0};
    uint32_t _tx_bytes{0};
    uint32_t _interrupts{0};
    uint32_t _interrupt_bytes{0};
    uint32_t _poll_bytes{0};
    uint32_t _line_errors{0};
    uint32_t _ring_overruns{0};
};
