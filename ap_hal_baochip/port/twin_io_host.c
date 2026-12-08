/*
 * QEMU twin of the Dabao host for AP_HAL_Baochip blobs: the timer of
 * dabao/freertos/twin_rt_host.c plus models of the peripherals behind
 * io_host.h. The models work at the level of those functions; no pin, clock
 * or register is emulated, so the twin checks the drivers' logic and says
 * nothing about the hardware:
 *
 *   SPI     MISO is wired to MOSI: every byte that goes out comes back in,
 *           so a test sees which bytes the driver clocked and where it put
 *           what came in. (On a Dabao nothing is connected and every byte
 *           reads 0xff.) The transfer ends at once and raises the machine
 *           software interrupt as its end-of-transfer interrupt.
 *   DShot   the packets are remembered; the recorder answers with the edges
 *           an ideal generator would make for the frames sent since it was
 *           armed.
 *   UART    RX is wired to TX: what is sent arrives at once, and the
 *           supervisor software interrupt stands for the receive interrupt.
 *           Built with TWIN_UART_SILENT the RX line stays silent, as on a
 *           board with nothing connected; what is sent goes nowhere.
 *           Built with TWIN_UART_STDIO the wire is QEMU's serial port, which
 *           the console uses too: what is sent leaves as lines "~U <hex>"
 *           between the console's lines, at the pace of the baud rate (a
 *           send is busy for its bytes' time, as on the chip), and what
 *           arrives on the serial port's input is what the UART receives.
 *           There is no receive interrupt then: the driver's 1 kHz poll
 *           collects the bytes. For a ground station on the other side
 *           (copter/live/twin_gcs.py).
 *   BIO UART the same, with a wire of its own and the same interrupt; a
 *           send takes at most the 8 bytes of the transmit FIFO.
 *           TWIN_UART_SILENT silences it too. The loopback flag changes
 *           nothing: RX is always wired to TX.
 *   Watchdog a count of the twin's time since the last feed, see below.
 *
 * Freestanding: no libc, no floating point.
 */

#include <stddef.h>

#define twin_main twin_rt_main
#include "twin_rt_host.c"
#undef twin_main

#include "io_host.h"

#define CLINT_MSIP (*(volatile uint32_t *)0x02000000u)
#define MIP_SSIP 0x2u
#define MIP_MSIP 0x8u
#define MIP_MTIP 0x80u

#define SPI_BUFFER_BYTES 1024u
#define DSHOT_CLOCK_MASK ((1u << IO_DSHOT_CLOCK_BITS) - 1u)
/* Generator clocks per processor tick, as on the chip. */
#define DSHOT_CLOCKS_PER_TICK 2u
/* From taking the packets to the first edge: building the bit table. */
#define DSHOT_PREPARE_CLOCKS 2000u
#define DSHOT_BITS 16u
#define DSHOT_QUANTA_PER_BIT 8u

/* As the chip's UDMA UART: one send of at most this many bytes at a time. */
#define UART_SEND_BYTES 2048u
/* The wire plus the receiver: what can wait to be read. */
#define UART_WIRE_BYTES 4096u
/* The BIO UART's transmit FIFO. */
#define BIO_FIFO_WORDS 8u

static int spi_is_open;
static uint8_t spi_received[SPI_BUFFER_BYTES];
static int spi_transfer_running;

/* Frames the recorder can hold: 256 changes of 32 per frame. */
#define RECORDER_FRAMES 8u

static uint32_t dshot_bit_clocks;
static uint32_t dshot_tokens[3];
static int dshot_frame_waiting;
static uint32_t recorder_mask;
static int recorder_armed;
/* Since recorder_arm(): each frame's packets and the clock of its first edge. */
static uint16_t recorded_packets[RECORDER_FRAMES][4];
static uint32_t recorded_start[RECORDER_FRAMES];
static uint32_t recorded_frames;

#ifdef TWIN_UART_STDIO
#define UART_RBR (*(volatile uint8_t *)0x10000000u)
#define UART_FCR (*(volatile uint8_t *)0x10000002u)
#define UART_FCR_ENABLE_AND_CLEAR 0x07u
#define UART_LSR_DATA_READY 0x01u
/* The console is in the middle of a line. */
static int console_mid_line;
/* A send is on the wire from uart_tx_start for uart_tx_counts of mtime. */
static uint32_t uart_counts_per_byte;
static uint32_t uart_tx_start;
static uint32_t uart_tx_counts;

static void console_putc(uint32_t c)
{
    uart_putc(c);
    console_mid_line = c != '\n';
}
#else
#define console_putc uart_putc
#endif

static int uart_is_open;
static uint8_t uart_wire[UART_WIRE_BYTES];
static uint32_t uart_wire_head;
static uint32_t uart_wire_tail;
static int bio_uart_is_open;
static uint8_t bio_wire[UART_WIRE_BYTES];
static uint32_t bio_wire_head;
static uint32_t bio_wire_tail;
static int timer_running;

static void io_timer_stop(void)
{
    __asm__ volatile("csrc mie, %0" : : "r"(MIP_MSIP | MIP_SSIP));
    timer_running = 0;
    timer_stop();
}

static void io_timer_start(uint32_t period_ticks)
{
    timer_start(period_ticks);
    timer_running = period_ticks != 0;
    if (timer_running && spi_is_open) {
        __asm__ volatile("csrs mie, %0" : : "r"(MIP_MSIP));
    }
    if (timer_running && (uart_is_open || bio_uart_is_open)) {
        __asm__ volatile("csrs mie, %0" : : "r"(MIP_SSIP));
    }
}

static uint32_t pending_and_enabled(void)
{
    uint32_t pending;
    uint32_t enabled;
    __asm__ volatile("csrr %0, mip" : "=r"(pending));
    __asm__ volatile("csrr %0, mie" : "=r"(enabled));
    return pending & enabled;
}

/* The watchdog: as on the chip, the first feed starts it. When it is not fed
 * for half of WATCHDOG_SECONDS it raises IO_SOURCE_WATCHDOG with every
 * interrupt that is taken; when it is not fed for WATCHDOG_SECONDS the twin
 * ends with "TWIN watchdog_reset" and status 7 (looked at once per tick
 * period, in timer_take()). system_reset() ends the twin with
 * "TWIN system_reset" and status 8. Either way, what the blob still kept of
 * its console output is lost, as in a reset. The twin has no model of a core
 * reset that leaves the chip dead. */
#define WATCHDOG_SECONDS 30u
#define WATCHDOG_COUNTS (WATCHDOG_SECONDS * (TICKS_PER_SECOND / INSTRUCTIONS_PER_COUNT))
#define WATCHDOG_STATUS 7u
#define SYSTEM_RESET_STATUS 8u

static int watchdog_running;
static uint32_t watchdog_fed_at;

static void watchdog_feed(void)
{
    watchdog_running = 1;
    watchdog_fed_at = MTIME_LOW;
}

static int watchdog_expired_once(void)
{
    return watchdog_running && MTIME_LOW - watchdog_fed_at > WATCHDOG_COUNTS / 2u;
}

static void system_reset(void)
{
    uart_puts("TWIN system_reset\n");
    finish(SYSTEM_RESET_STATUS);
}

static uint32_t irq_sources(void)
{
    const uint32_t pending = pending_and_enabled();
    uint32_t sources = watchdog_expired_once() ? IO_SOURCE_WATCHDOG : 0;
    if (pending & MIP_MTIP) {
        sources |= IO_SOURCE_TIMER;
    }
    if (pending & MIP_MSIP) {
        CLINT_MSIP = 0;
        sources |= IO_SOURCE_SPI;
    }
    if (pending & MIP_SSIP) {
        __asm__ volatile("csrc mip, %0" : : "r"(MIP_SSIP));
        if (uart_is_open) {
            sources |= IO_SOURCE_UART;
        }
        if (bio_uart_is_open) {
            sources |= IO_SOURCE_BIO_UART;
        }
    }
    return sources;
}

static uint32_t timer_expired(void)
{
    return (pending_and_enabled() & MIP_MTIP) != 0;
}

static uint32_t io_timer_take(void)
{
    if (watchdog_running && MTIME_LOW - watchdog_fed_at > WATCHDOG_COUNTS) {
        uart_puts("TWIN watchdog_reset\n");
        finish(WATCHDOG_STATUS);
    }
    return timer_take();
}

static uint32_t spi_open(uint32_t divider)
{
    (void)divider;
    spi_is_open = 1;
    __asm__ volatile("csrs mie, %0" : : "r"(MIP_MSIP));
    /* the Dabao's peripheral clock */
    return 99804500u;
}

static int32_t spi_set_divider(uint32_t divider)
{
    (void)divider;
    return spi_is_open ? 0 : -1;
}

static int32_t spi_start(const uint8_t *tx, uint32_t length)
{
    if (!spi_is_open || length == 0 || length > SPI_BUFFER_BYTES) {
        return -1;
    }
    for (uint32_t i = 0; i < length; i++) {
        spi_received[i] = tx[i];
    }
    spi_transfer_running = 1;
    CLINT_MSIP = 1;
    return 0;
}

static const uint8_t *spi_finish(void)
{
    if (!spi_transfer_running) {
        return NULL;
    }
    spi_transfer_running = 0;
    return spi_received;
}

static void spi_close(void)
{
    __asm__ volatile("csrc mie, %0" : : "r"(MIP_MSIP));
    spi_is_open = 0;
}

static uint32_t uart_open(uint32_t baud)
{
    uart_is_open = 1;
    uart_wire_head = 0;
    uart_wire_tail = 0;
    if (timer_running) {
        __asm__ volatile("csrs mie, %0" : : "r"(MIP_SSIP));
    }
#ifdef TWIN_UART_STDIO
    (void)uart_wire;
    /* The serial port's 16-byte receive FIFO: one byte per poll is too slow. */
    UART_FCR = UART_FCR_ENABLE_AND_CLEAR;
    /* 8N1: ten bits a byte. */
    uart_counts_per_byte = 10u * (TICKS_PER_SECOND / INSTRUCTIONS_PER_COUNT) / baud;
    uart_tx_counts = 0;
#endif
    /* the divider of the Dabao's peripheral clock, as the chip rounds it */
    return 99804500u / (99804500u / baud);
}

static uint32_t uart_read(uint8_t *buffer, uint32_t max, uint32_t *errors)
{
    (void)errors;
    uint32_t count = 0;
#ifdef TWIN_UART_STDIO
    while (uart_is_open && count < max && (UART_LSR & UART_LSR_DATA_READY)) {
        buffer[count++] = UART_RBR;
    }
#else
    while (count < max && uart_wire_tail != uart_wire_head) {
        buffer[count++] = uart_wire[uart_wire_tail % UART_WIRE_BYTES];
        uart_wire_tail++;
    }
#endif
    return count;
}

static uint32_t uart_write(const uint8_t *buffer, uint32_t length)
{
    if (!uart_is_open) {
        return 0;
    }
    if (length > UART_SEND_BYTES) {
        length = UART_SEND_BYTES;
    }
#if defined(TWIN_UART_STDIO)
    if (MTIME_LOW - uart_tx_start < uart_tx_counts) {
        return 0;
    }
    if (length != 0) {
        if (console_mid_line) {
            console_putc('\n');
        }
        uart_puts("~U ");
        for (uint32_t i = 0; i < length; i++) {
            uart_putc((uint8_t)"0123456789abcdef"[buffer[i] >> 4]);
            uart_putc((uint8_t)"0123456789abcdef"[buffer[i] & 0xfu]);
        }
        uart_putc('\n');
        uart_tx_start = MTIME_LOW;
        uart_tx_counts = length * uart_counts_per_byte;
    }
#elif !defined(TWIN_UART_SILENT)
    for (uint32_t i = 0; i < length && uart_wire_head - uart_wire_tail < UART_WIRE_BYTES; i++) {
        uart_wire[uart_wire_head % UART_WIRE_BYTES] = buffer[i];
        uart_wire_head++;
    }
    if (length != 0) {
        __asm__ volatile("csrs mip, %0" : : "r"(MIP_SSIP));
    }
#else
    (void)buffer;
#endif
    return length;
}

static void uart_close(void)
{
    uart_is_open = 0;
    if (!bio_uart_is_open) {
        __asm__ volatile("csrc mie, %0" : : "r"(MIP_SSIP));
    }
}

static uint32_t bio_uart_open(uint32_t baud, uint32_t flags)
{
    (void)flags;
    if (baud < 2400u || baud > 1000000u) {
        return 0;
    }
    bio_uart_is_open = 1;
    bio_wire_head = 0;
    bio_wire_tail = 0;
    if (timer_running) {
        __asm__ volatile("csrs mie, %0" : : "r"(MIP_SSIP));
    }
    /* The Dabao's 700 MHz BIO clock over 8 quanta per bit, with the divider's
     * fraction left out (the chip keeps 8 bits of it), so up to 0.2% above
     * the board's figure at 230400 baud. No 64-bit division here. */
    const uint32_t quantum_clock = 700000000u / 8u;
    return quantum_clock / (quantum_clock / baud);
}

static uint32_t bio_uart_read(uint8_t *buffer, uint32_t max, uint32_t *errors)
{
    (void)errors;
    uint32_t count = 0;
    while (bio_uart_is_open && count < max && bio_wire_tail != bio_wire_head) {
        buffer[count++] = bio_wire[bio_wire_tail % UART_WIRE_BYTES];
        bio_wire_tail++;
    }
    return count;
}

static uint32_t bio_uart_write(const uint8_t *buffer, uint32_t length)
{
    if (!bio_uart_is_open) {
        return 0;
    }
    if (length > BIO_FIFO_WORDS) {
        length = BIO_FIFO_WORDS;
    }
#ifndef TWIN_UART_SILENT
    for (uint32_t i = 0; i < length && bio_wire_head - bio_wire_tail < UART_WIRE_BYTES; i++) {
        bio_wire[bio_wire_head % UART_WIRE_BYTES] = buffer[i];
        bio_wire_head++;
    }
    if (length != 0) {
        __asm__ volatile("csrs mip, %0" : : "r"(MIP_SSIP));
    }
#else
    (void)buffer;
#endif
    return length;
}

static void bio_uart_close(void)
{
    bio_uart_is_open = 0;
    if (!uart_is_open) {
        __asm__ volatile("csrc mie, %0" : : "r"(MIP_SSIP));
    }
}

static uint32_t dshot_clock(void)
{
    return (instructions() * DSHOT_CLOCKS_PER_TICK) & DSHOT_CLOCK_MASK;
}

static uint32_t dshot_open(uint32_t rate_kbit)
{
    const uint32_t clock_hz = TICKS_PER_SECOND * DSHOT_CLOCKS_PER_TICK;
    dshot_bit_clocks = clock_hz / (rate_kbit * 1000u);
    dshot_frame_waiting = 0;
    recorder_armed = 0;
    recorded_frames = 0;
    return clock_hz;
}

static int32_t dshot_take_tokens(uint32_t tokens[3])
{
    if (!dshot_frame_waiting) {
        return 0;
    }
    const uint32_t frame_clocks = (dshot_tokens[2] - dshot_tokens[0]) & DSHOT_CLOCK_MASK;
    if (((dshot_clock() - dshot_tokens[0]) & DSHOT_CLOCK_MASK) < frame_clocks) {
        return 0;
    }
    for (int i = 0; i < 3; i++) {
        tokens[i] = dshot_tokens[i];
    }
    dshot_frame_waiting = 0;
    return 1;
}

static void dshot_send(const uint16_t packets[4])
{
    dshot_tokens[0] = dshot_clock();
    dshot_tokens[1] = (dshot_tokens[0] + DSHOT_PREPARE_CLOCKS) & DSHOT_CLOCK_MASK;
    dshot_tokens[2] = (dshot_tokens[1] + DSHOT_BITS * dshot_bit_clocks) & DSHOT_CLOCK_MASK;
    dshot_frame_waiting = 1;
    if (recorder_armed && recorded_frames < RECORDER_FRAMES) {
        for (int i = 0; i < 4; i++) {
            recorded_packets[recorded_frames][i] = packets[i];
        }
        recorded_start[recorded_frames] = dshot_tokens[1];
        recorded_frames++;
    }
}

static void dshot_close(void)
{
    dshot_frame_waiting = 0;
}

static void recorder_arm(uint32_t mask, uint32_t changes)
{
    (void)changes;
    recorder_mask = mask;
    recorder_armed = 1;
    recorded_frames = 0;
}

/* The rising and falling edge of every bit on the one pin in the mask, as an
 * ideal generator makes them, for every frame sent since recorder_arm(). */
static uint32_t recorder_read(uint32_t *clocks, uint32_t *states, uint32_t wanted)
{
    recorder_armed = 0;
    uint32_t motor = 0;
    while (motor < 3 && !(recorder_mask & (2u << motor))) {
        motor++;
    }
    const uint32_t quantum = dshot_bit_clocks / DSHOT_QUANTA_PER_BIT;
    uint32_t count = 0;
    for (uint32_t frame = 0; frame < recorded_frames; frame++) {
        for (uint32_t bit = 0; bit < DSHOT_BITS && count + 2 <= wanted; bit++) {
            const uint32_t rise = recorded_start[frame] + bit * dshot_bit_clocks;
            const int one = (recorded_packets[frame][motor] >> (DSHOT_BITS - 1u - bit)) & 1u;
            clocks[count] = rise & DSHOT_CLOCK_MASK;
            states[count++] = recorder_mask;
            clocks[count] = (rise + (one ? 6u : 3u) * quantum) & DSHOT_CLOCK_MASK;
            states[count++] = 0;
        }
    }
    recorded_frames = 0;
    return count;
}

__attribute__((noreturn)) void twin_main(void)
{
    static const struct fc_io_host host = {
        {
            {console_putc, instructions, 1},
            io_timer_start,
            io_timer_stop,
            io_timer_take,
            timer_since_expiry,
            TICKS_PER_SECOND,
            SAMPLES_PER_RUN,
            TWIN_EKF_PASSES,
        },
        IO_HOST_MAGIC,
        irq_sources,
        timer_expired,
        watchdog_feed,
        spi_open,
        spi_set_divider,
        spi_start,
        spi_finish,
        spi_close,
        dshot_open,
        dshot_take_tokens,
        dshot_send,
        dshot_close,
        recorder_arm,
        recorder_read,
        IO_HOST_UART_MAGIC,
        uart_open,
        uart_read,
        uart_write,
        uart_close,
        IO_HOST_BIO_UART_MAGIC,
        bio_uart_open,
        bio_uart_read,
        bio_uart_write,
        bio_uart_close,
        IO_HOST_RESET_MAGIC,
        system_reset,
    };
    /* As the Dabao's host, which calls the blob with interrupts on. None is
     * enabled in mie yet. */
    __asm__ volatile("csrsi mstatus, 8");
    finish((uint32_t)blob_entry(&host.rt.base) & 0xffu);
}
