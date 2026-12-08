#ifndef IO_HOST_H
#define IO_HOST_H

#include <stdint.h>

#include "rt_host.h"

/*
 * What AP_HAL_Baochip's device drivers get from whatever runs the blob, on
 * top of fc_rt_host: the pending interrupt sources, a watchdog, a system
 * reset, one SPI controller with DMA, a four-motor DShot generator and two
 * UARTs. The
 * drivers never touch hardware themselves, so the same machine code runs on a
 * Dabao and in the QEMU twin.
 *
 * Dabao: SPIM2 on PC0..PC3 through the bao1x HAL's UDMA driver, BIO cores 0
 * and 1 on PB1..PB4, the CMSDK watchdog, UART2 on PB13/PB14, BIO cores 2 and
 * 3 as a UART on PC7/PC8 (ap_hal_baochip/host/halio.rs).
 * QEMU twin: models of the same at the level of these functions
 * (twin_io_host.c); no pin and no clock is emulated.
 *
 * None of the functions blocks for long, prints or needs the timer, so all
 * are callable from threads; irq_sources(), watchdog_feed() and
 * system_reset() also from the interrupt handler.
 */

#define IO_HOST_MAGIC 0x4f494842u /* "BHIO" */

/* Bits of irq_sources(). */
#define IO_SOURCE_TIMER 1u
#define IO_SOURCE_SPI 2u
#define IO_SOURCE_UART 4u
#define IO_SOURCE_BIO_UART 8u
/* The watchdog was not fed for half its time. The only answer is
 * system_reset(): half a time later the watchdog resets the core alone,
 * which the chip does not always come back from. */
#define IO_SOURCE_WATCHDOG 16u

/* uart_magic holds this when the host has the UART functions. A host built
 * before them ends its table at recorder_read. */
#define IO_HOST_UART_MAGIC 0x54524155u /* "UART" */
/* bio_uart_magic holds this when the host has the BIO UART functions. A host
 * built before them ends its table at uart_close. */
#define IO_HOST_BIO_UART_MAGIC 0x554f4942u /* "BIOU" */
/* bio_uart_open()'s flags: the receiver listens to the TX pin instead of the
 * RX pin, which stays untouched: a loopback without a wire. */
#define IO_BIO_UART_LOOPBACK 1u
/* reset_magic holds this when the host has system_reset(). The blob does
 * not start on a host without it. */
#define IO_HOST_RESET_MAGIC 0x54535253u /* "SRST" */

struct fc_io_host {
    struct fc_rt_host rt;
    uint32_t magic;

    /* In the interrupt handler: which sources asked for it. Acknowledges the
     * SPI controller; the timer is acknowledged by rt.timer_take(). */
    uint32_t (*irq_sources)(void);
    /* Nonzero while the timer has expired and rt.timer_take() has not been
     * called for it yet, that is while its interrupt is waiting. */
    uint32_t (*timer_expired)(void);
    /* The first call starts a watchdog. When this is then not called for
     * about a quarter of a minute, IO_SOURCE_WATCHDOG is raised; after as
     * long again without an answer to it, the watchdog resets the core. */
    void (*watchdog_feed)(void);

    /* SPI mode 3, clock = peripheral clock / (2 * divider). Returns the
     * peripheral clock in Hz, 0 on failure. From then on the end of every
     * transfer raises IO_SOURCE_SPI. */
    uint32_t (*spi_open)(uint32_t divider);
    int32_t (*spi_set_divider)(uint32_t divider);
    /* One transfer under chip select: `length` bytes (at most 1024) go out
     * from `tx` while as many come in. Returns 0 when it was started. */
    int32_t (*spi_start)(const uint8_t *tx, uint32_t length);
    /* After IO_SOURCE_SPI: the bytes that came in. NULL when the transfer has
     * not ended. Valid until the next spi_start(). */
    const uint8_t *(*spi_finish)(void);
    void (*spi_close)(void);

    /* DShot at `rate_kbit` (300 or 600) on four pins, with an edge recorder
     * on the same pins. Calling it again restarts both. Returns the clock of
     * the generator's counters in Hz, 0 on failure. */
    uint32_t (*dshot_open)(uint32_t rate_kbit);
    /* Counter values of the frame sent before: when the generator took the
     * packets, at the first edge and at the end. Returns 1 when that frame
     * is over; until they are taken the generator starts no further frame. */
    int32_t (*dshot_take_tokens)(uint32_t tokens[3]);
    /* Four 16-bit DShot packets, motor 0 first; all four frames start together. */
    void (*dshot_send)(const uint16_t packets[4]);
    void (*dshot_close)(void);

    /* Records the next `changes` (at most 256) level changes of the motor
     * pins in `mask` (bit 1 = motor 0 .. bit 4 = motor 3). Needs 100 us
     * before the first change may come. */
    void (*recorder_arm)(uint32_t mask, uint32_t changes);
    /* Counter value and pin state of each recorded change. Returns how many
     * arrived; fewer than wanted means the recorder is still waiting and only
     * dshot_open() gets it back. */
    uint32_t (*recorder_read)(uint32_t *clocks, uint32_t *states, uint32_t wanted);

    /* Only valid when uart_magic is IO_HOST_UART_MAGIC (see above). */
    uint32_t uart_magic;
    /* UART2, the one hardware UART on the Dabao's header: RX on PB13, TX on
     * PB14, 8N1. It is also boot1's console, at 1,000,000 baud. Opens it at
     * `baud` (calling it again changes the rate) and returns the rate the
     * divider gives, 0 on failure. From then on every received byte raises
     * IO_SOURCE_UART. */
    uint32_t (*uart_open)(uint32_t baud);
    /* Moves up to `max` received bytes into `buffer` and returns how many.
     * Never waits. Bytes that came with a framing, parity or overrun error are
     * dropped and added to *errors. Callable from the interrupt handler. */
    uint32_t (*uart_read)(uint8_t *buffer, uint32_t max, uint32_t *errors);
    /* Starts sending up to `length` bytes (at most 2048) when the transmitter
     * is idle and returns how many it took; 0 while it is still sending. */
    uint32_t (*uart_write)(const uint8_t *buffer, uint32_t length);
    /* Gives the port back to the host's console at its own rate. */
    void (*uart_close)(void);

    /* Only valid when bio_uart_magic is IO_HOST_BIO_UART_MAGIC (see above). */
    uint32_t bio_uart_magic;
    /* A UART from BIO cores 2 (RX) and 3 (TX) with FIFOs 2 and 3: RX on PC7,
     * TX on PC8, 8N1, 2400 to 1,000,000 baud. The edge recorder, which uses
     * FIFOs 2 and 3 too, stops while it is open; DShot (core 0) runs on.
     * Opens it at `baud` (calling it again restarts it at the new rate) and
     * returns the rate the divider gives, 0 on failure. From then on the
     * receive FIFO raises IO_SOURCE_BIO_UART whenever it holds more than three
     * bytes; it holds eight. */
    uint32_t (*bio_uart_open)(uint32_t baud, uint32_t flags);
    /* As uart_read(). *errors counts bytes with a framing error and bytes
     * the receiver lost because its FIFO was full. */
    uint32_t (*bio_uart_read)(uint8_t *buffer, uint32_t max, uint32_t *errors);
    /* Puts up to `length` bytes into the transmit FIFO, as many as it has room
     * for (at most 8), and returns how many. */
    uint32_t (*bio_uart_write)(const uint8_t *buffer, uint32_t length);
    /* Stops both cores; PC7 and PC8 become plain inputs again. */
    void (*bio_uart_close)(void);

    uint32_t reset_magic;
    /* Resets the whole system at once (on the Dabao through sysctrl's
     * RCURST0, which ends in boot1) and does not return. Console output that
     * was not sent is lost. Callable with interrupts on or off. */
    void (*system_reset)(void);
};

/* Counters of the DShot generator and recorder wrap at this many bits. */
#define IO_DSHOT_CLOCK_BITS 30u

#endif
