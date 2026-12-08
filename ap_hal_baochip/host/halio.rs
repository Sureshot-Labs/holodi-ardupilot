//! Peripheral access for AP_HAL_Baochip's drivers (ap_hal_baochip/port/io_host.h):
//! SPIM2 through the bao1x HAL's UDMA driver, DShot from a BIO core, UART2,
//! a UART from two more BIO cores, the hardware watchdog, the system reset and
//! the list of pending interrupt sources.
//!
//! The blob that holds ArduPilot's HAL never touches hardware itself, so the
//! same machine code runs on a Dabao and in the QEMU twin. Everything here is
//! called from FreeRTOS threads or from the blob's interrupt handler; the
//! functions never wait on the timer and never print.

use core::sync::atomic::{AtomicU32, Ordering};

use bao1x_api::bio::IoConfigMode;
use bao1x_api::*;
use bao1x_hal::ifram::IframRange;
use bao1x_hal::iox::Iox;
use bao1x_hal::udma::{
    Bank, GlobalConfig, Spim, SpimClkPha, SpimClkPol, SpimCmd, SpimCs, Udma, Uart, UartReg,
};
use bao1x_hal::wdt::Wdt;
use utralib::{CSR, utra};
use vexriscv::register::vexriscv::{mim, mip};

use crate::platform::iobench::{Bio, bio_code, bio_load, fifo_level, sampler_kernel};

/// "BHIO": the blob refuses a host whose table does not start with this.
const MAGIC: u32 = 0x4f49_4842;
pub const SOURCE_TIMER: u32 = 1;
pub const SOURCE_SPI: u32 = 2;
pub const SOURCE_UART: u32 = 4;
pub const SOURCE_BIO_UART: u32 = 8;
pub const SOURCE_WATCHDOG: u32 = 16;
/// "UART": the blob uses the UART functions only when this follows recorder_read.
const UART_MAGIC: u32 = 0x5452_4155;
/// One send of the UDMA UART: the first half of its IFRAM page.
const UART_SEND_BYTES: usize = 2048;
/// UART2's events in IRQARRAY5: RX (bit 8) to ERR (bit 11).
const UART2_EVENTS: u32 = 0xf << 8;
/// "BIOU": the blob uses the BIO UART functions only when this follows uart_close.
const BIO_UART_MAGIC: u32 = 0x554f_4942;

/// DMA buffers of the SPI controller: transmit data, then received data.
const SPI_BUFFER_BYTES: usize = 1024;
/// Register polls before a peripheral that does not answer is given up on;
/// one poll takes about a quarter of a microsecond.
const POLL_LIMIT: u32 = 200_000;
/// BIO pins 1..4 are PB1..PB4 on the Dabao header: motors 0..3.
const MOTOR_PINS: u32 = 0b1_1110;
const QUANTA_PER_BIT: u64 = 8;
const CLOCK_MASK: u32 = 0x3fff_ffff;
/// "SRST": the blob refuses a host whose table does not have this after bio_uart_close.
const RESET_MAGIC: u32 = 0x5453_5253;
/// The watchdog counts at half the peripheral clock. The first time it reaches
/// zero without having been fed it raises an interrupt, the second time it
/// resets the core.
const WATCHDOG_SECONDS_PER_EXPIRY: u32 = 15;
/// The watchdog's interrupt in irqarray2: event 29 of `soc_top.sv`
/// (`ev[31:0] = {aowkupint, aoint, wdgintr, tmintr, ...}`), the upper half of
/// which is irqarray2. The register map calls the bit `NC_B2S13`.
const WATCHDOG_EVENT: u32 = 1 << 13;
/// sysctrl's RCURST0 and the key that makes it reset the system.
const RCURST0: *mut u32 = 0x4004_0080 as *mut u32;
const RESET_KEY: u32 = 0x55aa;

#[repr(C)]
pub struct IoHost {
    magic: u32,
    irq_sources: extern "C" fn() -> u32,
    timer_expired: extern "C" fn() -> u32,
    watchdog_feed: extern "C" fn(),
    spi_open: extern "C" fn(u32) -> u32,
    spi_set_divider: extern "C" fn(u32) -> i32,
    spi_start: extern "C" fn(*const u8, u32) -> i32,
    spi_finish: extern "C" fn() -> *const u8,
    spi_close: extern "C" fn(),
    dshot_open: extern "C" fn(u32) -> u32,
    dshot_take_tokens: extern "C" fn(*mut u32) -> i32,
    dshot_send: extern "C" fn(*const u16),
    dshot_close: extern "C" fn(),
    recorder_arm: extern "C" fn(u32, u32),
    recorder_read: extern "C" fn(*mut u32, *mut u32, u32) -> u32,
    uart_magic: u32,
    uart_open: extern "C" fn(u32) -> u32,
    uart_read: extern "C" fn(*mut u8, u32, *mut u32) -> u32,
    uart_write: extern "C" fn(*const u8, u32) -> u32,
    uart_close: extern "C" fn(),
    bio_uart_magic: u32,
    bio_uart_open: extern "C" fn(u32, u32) -> u32,
    bio_uart_read: extern "C" fn(*mut u8, u32, *mut u32) -> u32,
    bio_uart_write: extern "C" fn(*const u8, u32) -> u32,
    bio_uart_close: extern "C" fn(),
    reset_magic: u32,
    system_reset: extern "C" fn() -> !,
}

pub fn host() -> IoHost {
    IoHost {
        magic: MAGIC,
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
        uart_magic: UART_MAGIC,
        uart_open,
        uart_read,
        uart_write,
        uart_close,
        bio_uart_magic: BIO_UART_MAGIC,
        bio_uart_open,
        bio_uart_read,
        bio_uart_write,
        bio_uart_close,
        reset_magic: RESET_MAGIC,
        system_reset: host_system_reset,
    }
}

// ----------------------------------------------------------------- interrupts

/// Interrupt lines, besides TIMER0, that stay unmasked while the blob owns
/// the trap vector (fcbench.rs applies it).
static EXTRA_MASK: AtomicU32 = AtomicU32::new(0);

pub fn extra_interrupt_mask() -> usize { EXTRA_MASK.load(Ordering::Relaxed) as usize }

/// The sources that asked for the interrupt being handled. Acknowledges the
/// SPI controller's event; TIMER0 is acknowledged by the timer functions.
extern "C" fn irq_sources() -> u32 {
    let pending = mip::read() & mim::read();
    let mut sources = 0;
    if pending & (1 << utra::irqarray2::IRQARRAY2_IRQ) != 0 && watchdog_expired_once() {
        sources |= SOURCE_WATCHDOG;
    }
    if pending & (1 << utra::timer0::TIMER0_IRQ) != 0 {
        sources |= SOURCE_TIMER;
    }
    if pending & (1 << utra::irqarray6::IRQARRAY6_IRQ) != 0 {
        let mut events = CSR::new(utra::irqarray6::HW_IRQARRAY6_BASE as *mut u32);
        let raised = events.r(utra::irqarray6::EV_PENDING);
        events.wo(utra::irqarray6::EV_PENDING, raised);
        sources |= SOURCE_SPI;
    }
    if pending & (1 << utra::irqarray5::IRQARRAY5_IRQ) != 0 {
        let mut events = CSR::new(utra::irqarray5::HW_IRQARRAY5_BASE as *mut u32);
        let raised = events.r(utra::irqarray5::EV_PENDING) & UART2_EVENTS;
        events.wo(utra::irqarray5::EV_PENDING, raised);
        sources |= SOURCE_UART;
    }
    if pending & (1 << utra::irqarray18::IRQARRAY18_IRQ) != 0 {
        let mut events = CSR::new(utra::irqarray18::HW_IRQARRAY18_BASE as *mut u32);
        let raised = events.r(utra::irqarray18::EV_PENDING) & BIO_IRQ0_EVENT;
        events.wo(utra::irqarray18::EV_PENDING, raised);
        sources |= SOURCE_BIO_UART;
    }
    sources
}

/// Nonzero while TIMER0 has expired and its interrupt has not been taken.
extern "C" fn timer_expired() -> u32 {
    CSR::new(utra::timer0::HW_TIMER0_BASE as *mut u32).rf(utra::timer0::EV_PENDING_ZERO)
}

// --------------------------------------------------------- watchdog and reset

/// Resets the whole system through sysctrl's RCURST0, which ends in boot1.
/// The watchdog's own reset and RCURST1 reset the core only and leave the bus
/// matrix and the RAM controllers alone; after such a reset during a RAM
/// write the board can stay dead until its power is removed. Callable from anywhere, with
/// interrupts on or off.
pub fn system_reset() -> ! {
    // safety: a write of the reset key to the reset register
    unsafe { RCURST0.write_volatile(RESET_KEY) };
    loop {
        core::hint::spin_loop();
    }
}

extern "C" fn host_system_reset() -> ! { system_reset() }

/// The watchdog reached zero once without having been fed and its interrupt
/// is switched on.
fn watchdog_expired_once() -> bool {
    let events = CSR::new(utra::irqarray2::HW_IRQARRAY2_BASE as *mut u32);
    events.r(utra::irqarray2::EV_PENDING) & events.r(utra::irqarray2::EV_ENABLE) & WATCHDOG_EVENT != 0
}

/// For the image's trap handler, first thing in an external interrupt:
/// `pending` is `mip`. Does not return when the watchdog asked for the
/// interrupt.
pub fn on_external_interrupt(pending: usize) {
    if pending & (1 << utra::irqarray2::IRQARRAY2_IRQ) != 0 && watchdog_expired_once() {
        system_reset();
    }
}

/// Starts the hardware watchdog. Without `watchdog_feed()` its first expiry
/// raises an interrupt, which the trap handler of whoever owns the trap
/// vector answers with a system reset (`on_external_interrupt()` here,
/// SOURCE_WATCHDOG in the blob). Only when that interrupt cannot be taken
/// (interrupts off, a damaged trap vector) does the second expiry come, with
/// the watchdog's core reset.
pub fn watchdog_start() {
    let mut events = CSR::new(utra::irqarray2::HW_IRQARRAY2_BASE as *mut u32);
    events.wo(utra::irqarray2::EV_PENDING, WATCHDOG_EVENT);
    events.wo(utra::irqarray2::EV_ENABLE, events.r(utra::irqarray2::EV_ENABLE) | WATCHDOG_EVENT);
    EXTRA_MASK.fetch_or(1 << utra::irqarray2::IRQARRAY2_IRQ, Ordering::Relaxed);
    mim::write(mim::read() | (1 << utra::irqarray2::IRQARRAY2_IRQ));
    Wdt::new().enable(crate::platform::iobench::perclk() / 2 * WATCHDOG_SECONDS_PER_EXPIRY, true);
}

/// Stops the watchdog; returns whether it was running.
pub fn watchdog_stop() -> bool {
    let mut watchdog = Wdt::new();
    let was_running = watchdog.is_enabled();
    watchdog.disable();
    let mut events = CSR::new(utra::irqarray2::HW_IRQARRAY2_BASE as *mut u32);
    events.wo(utra::irqarray2::EV_ENABLE, events.r(utra::irqarray2::EV_ENABLE) & !WATCHDOG_EVENT);
    events.wo(utra::irqarray2::EV_PENDING, WATCHDOG_EVENT);
    EXTRA_MASK.fetch_and(!(1 << utra::irqarray2::IRQARRAY2_IRQ), Ordering::Relaxed);
    mim::write(mim::read() & !(1 << utra::irqarray2::IRQARRAY2_IRQ));
    was_running
}

/// The first call starts the watchdog, so a blob that never calls this (one
/// built before the watchdog existed) runs without it.
extern "C" fn watchdog_feed() {
    let mut watchdog = Wdt::new();
    if watchdog.is_enabled() {
        watchdog.feed();
    } else {
        watchdog_start();
    }
}

// ------------------------------------------------------------------------ SPI

/// Only touched by the thread that holds the HAL's bus lock.
static mut SPIM: Option<Spim> = None;

fn spim() -> Option<&'static mut Spim> {
    // safety: the HAL serialises all SPI calls with the bus lock
    unsafe { (*core::ptr::addr_of_mut!(SPIM)).as_mut() }
}

fn spi_idle(spim: &Spim) -> bool {
    for _ in 0..POLL_LIMIT {
        if !(spim.udma_busy(Bank::Tx) || spim.udma_busy(Bank::Rx) || spim.udma_busy(Bank::Custom)) {
            return true;
        }
    }
    false
}

/// PC0 clock, PC1 MOSI, PC3 chip select; PC2 MISO with a pull-up, so that an
/// empty bus reads as ones.
fn spi_pins_claim() {
    let iox = Iox::new(utra::iox::HW_IOX_BASE as *mut u32);
    for pin in [0, 1, 3] {
        iox.setup_pin(
            IoxPort::PC,
            pin,
            Some(IoxDir::Output),
            Some(IoxFunction::AF2),
            None,
            None,
            Some(IoxEnable::Enable),
            Some(IoxDriveStrength::Drive4mA),
        );
    }
    iox.setup_pin(
        IoxPort::PC,
        2,
        Some(IoxDir::Input),
        Some(IoxFunction::AF2),
        Some(IoxEnable::Enable),
        Some(IoxEnable::Enable),
        None,
        None,
    );
}

fn spi_pins_release() {
    let iox = Iox::new(utra::iox::HW_IOX_BASE as *mut u32);
    for pin in 0..4 {
        iox.setup_pin(IoxPort::PC, pin, Some(IoxDir::Input), Some(IoxFunction::Gpio), None, None, None, None);
    }
}

/// SPIM2 on PC0..PC3 in mode 3, clock = peripheral clock / (2 * divider).
/// Returns the peripheral clock in Hz, 0 when the controller does not answer.
extern "C" fn spi_open(divider: u32) -> u32 {
    spi_pins_claim();
    GlobalConfig::new().clock_on(PeriphId::from(SpimChannel::Channel2));
    // safety: the UDMA clock is on and the page is the one the board reserves for SPI
    let spim = unsafe {
        Spim::new_with_ifram(
            SpimChannel::Channel2,
            1,
            divider,
            SpimClkPol::LeadingEdgeFall,
            SpimClkPha::CaptureOnTrailing,
            SpimCs::Cs0,
            0,
            0,
            None,
            SPI_BUFFER_BYTES,
            SPI_BUFFER_BYTES,
            None,
            None,
            IframRange::from_raw_parts(
                bao1x_hal::board::SPIM_RAM_IFRAM_ADDR,
                bao1x_hal::board::SPIM_RAM_IFRAM_ADDR,
                4096,
            ),
        )
    };
    if !spi_idle(&spim) {
        return 0;
    }
    // safety: no transfer is running, so nothing else uses the controller
    unsafe { *core::ptr::addr_of_mut!(SPIM) = Some(spim) };
    let mut events = CSR::new(utra::irqarray6::HW_IRQARRAY6_BASE as *mut u32);
    events.wo(utra::irqarray6::EV_PENDING, events.r(utra::irqarray6::EV_PENDING));
    events.wfo(utra::irqarray6::EV_ENABLE_SPIM2_EOT, 1);
    EXTRA_MASK.fetch_or(1 << utra::irqarray6::IRQARRAY6_IRQ, Ordering::Relaxed);
    mim::write(mim::read() | (1 << utra::irqarray6::IRQARRAY6_IRQ));
    crate::platform::iobench::perclk()
}

extern "C" fn spi_set_divider(divider: u32) -> i32 {
    let Some(spim) = spim() else { return -1 };
    spim.send_cmd_list(&[SpimCmd::Config(
        SpimClkPol::LeadingEdgeFall,
        SpimClkPha::CaptureOnTrailing,
        divider as u8,
    )]);
    if spi_idle(spim) { 0 } else { -1 }
}

/// Starts one transfer with chip select: `length` bytes go out while as many
/// come in. The controller raises its end-of-transfer interrupt when done.
extern "C" fn spi_start(tx: *const u8, length: u32) -> i32 {
    let Some(spim) = spim() else { return -1 };
    if length == 0 || length as usize > SPI_BUFFER_BYTES {
        return -1;
    }
    // safety: the HAL passes a buffer of `length` bytes
    let data = unsafe { core::slice::from_raw_parts(tx, length as usize) };
    if spim.txrx_data_async(data, true, true).is_ok() { 0 } else { -1 }
}

/// The bytes that came in during the transfer; null when it has not ended.
extern "C" fn spi_finish() -> *const u8 {
    let Some(spim) = spim() else { return core::ptr::null() };
    if !spi_idle(spim) {
        return core::ptr::null();
    }
    match spim.txrx_await(false) {
        Ok(received) => received.as_ptr(),
        Err(_) => core::ptr::null(),
    }
}

extern "C" fn spi_close() {
    EXTRA_MASK.fetch_and(!(1 << utra::irqarray6::IRQARRAY6_IRQ), Ordering::Relaxed);
    mim::write(mim::read() & !(1 << utra::irqarray6::IRQARRAY6_IRQ));
    let mut events = CSR::new(utra::irqarray6::HW_IRQARRAY6_BASE as *mut u32);
    events.wfo(utra::irqarray6::EV_ENABLE_SPIM2_EOT, 0);
    // safety: the HAL no longer uses the controller
    unsafe { *core::ptr::addr_of_mut!(SPIM) = None };
    spi_pins_release();
}

// ---------------------------------------------------------------------- DShot

// DShot for four motors on BIO pins 1..4, all four frames at once. This is
// the kernel of dabao/io/iobench.rs with one more token: the clock counter at
// the moment the first packet is taken from the FIFO.
//
// FIFO0 in: four 16-bit DShot packets, motor 0 first.
// FIFO1 out: the core's clock counter when it took the first packet, when the
// frame starts on the pins and when it ends.
//
// One bit takes 8 quanta: all pins go high, pins sending a 0 go low after 3
// quanta, all pins go low after 6.
#[rustfmt::skip]
bio_code!(dshot_kernel, HALIO_DSHOT_START, HALIO_DSHOT_END,
    "li x4, 0x1e",
    "mv x26, x4",        // this core drives only the motor pins
    "mv x24, x4",        // as outputs
    "mv x23, x0",        // low
"20:",
    "mv x5, x16",
    "mv x17, x31",       // taken token
    "mv x6, x16",
    "mv x7, x16",
    "mv x8, x16",
    // table at 0x800: for each bit, the pins that stay high after 3 quanta
    "li x9, 0x800",
    "li x11, 16",
"21:",
    "srli x12, x5, 15",
    "andi x12, x12, 1",
    "slli x12, x12, 1",
    "srli x13, x6, 15",
    "andi x13, x13, 1",
    "slli x13, x13, 2",
    "or x12, x12, x13",
    "srli x13, x7, 15",
    "andi x13, x13, 1",
    "slli x13, x13, 3",
    "or x12, x12, x13",
    "srli x13, x8, 15",
    "andi x13, x13, 1",
    "slli x13, x13, 4",
    "or x12, x12, x13",
    "sw x12, 0(x9)",
    "addi x9, x9, 4",
    "slli x5, x5, 1",
    "slli x6, x6, 1",
    "slli x7, x7, 1",
    "slli x8, x8, 1",
    "addi x11, x11, -1",
    "bne x11, x0, 21b",
    "li x9, 0x800",
    "li x11, 16",
    "mv x20, x0",
    "mv x17, x31",       // start token
"30:",
    "lw x12, 0(x9)",
    "mv x20, x0",
    "mv x22, x4",        // all high
    "mv x20, x0",
    "mv x20, x0",
    "mv x20, x0",
    "mv x23, x12",       // zeros go low
    "mv x20, x0",
    "mv x20, x0",
    "mv x20, x0",
    "mv x23, x0",        // all low
    "addi x9, x9, 4",
    "addi x11, x11, -1",
    "mv x20, x0",
    "bne x11, x0, 30b",
    "mv x17, x31",       // end token
    "j 20b"
);

fn bio() -> Bio { Bio { bio: CSR::new(utra::bio_bdma::HW_BIO_BDMA_BASE as *mut u32) } }

/// Cores and FIFOs of the four-motor DShot generator and of the edge recorder.
const DSHOT_CORE: u32 = 0b0001;
const DSHOT_FIFOS: u32 = 0b0011;
const RECORDER_CORE: u32 = 0b0010;
const RECORDER_FIFOS: u32 = 0b1100;

/// Stops the given cores (bit n = core n) and leaves the others running.
fn bio_stop_cores(bio: &mut Bio, cores: u32) {
    let running = bio.bio.r(utra::bio_bdma::SFR_CTRL) & 0xf;
    bio.bio.wo(utra::bio_bdma::SFR_CTRL, running & !cores);
}

/// Enables and restarts the given cores, with their clock dividers, and
/// leaves the others running. Returns whether the restart completed.
fn bio_start_cores(bio: &mut Bio, cores: u32) -> bool {
    let running = bio.bio.r(utra::bio_bdma::SFR_CTRL) & 0xf;
    let restart = cores << 4 | cores << 8;
    bio.bio.wo(utra::bio_bdma::SFR_CTRL, running | cores | restart);
    for _ in 0..POLL_LIMIT {
        if bio.bio.r(utra::bio_bdma::SFR_CTRL) & restart == 0 {
            return true;
        }
    }
    false
}

/// The block's clocking set-up of xous-bio-bdma's init(), done only while no
/// core runs: clocking mode 3, no external clocks.
fn bio_clocking_when_idle(bio: &mut Bio) {
    if bio.bio.r(utra::bio_bdma::SFR_CTRL) & 0xf == 0 {
        bio.bio.wfo(utra::bio_bdma::SFR_CONFIG_CLOCKING_MODE, 3);
        bio.bio.wo(utra::bio_bdma::SFR_EXTCLOCK, 0);
    }
}

/// Takes the BIO pins in `pins` away from the BIO and leaves the others.
fn bio_pins_release(pins: u32) {
    let iox = Iox::new(utra::iox::HW_IOX_BASE as *mut u32);
    iox.set_ports_from_bio_bitmask(iox.get_bio_mapping_bitmask() & !pins, IoConfigMode::Overwrite);
}

/// DShot at `rate_kbit` on PB1..PB4 from BIO core 0, with the edge recorder
/// of iobench.rs on core 1 unless the BIO UART is open: the recorder's FIFOs 2
/// and 3 are then the UART's. Calling it again restarts both cores and leaves
/// the UART's cores 2 and 3 running. Returns the BIO clock in Hz, 0 when the
/// cores do not start.
extern "C" fn dshot_open(rate_kbit: u32) -> u32 {
    let bio_clock_hz = crate::platform::SYSTEM_CLOCK_FREQUENCY;
    let with_recorder = BIO_UART_OPEN.load(Ordering::Relaxed) == 0;
    let (cores, fifos) = if with_recorder {
        (DSHOT_CORE | RECORDER_CORE, DSHOT_FIFOS | RECORDER_FIFOS)
    } else {
        (DSHOT_CORE, DSHOT_FIFOS)
    };
    let iox = Iox::new(utra::iox::HW_IOX_BASE as *mut u32);
    let mut bio = bio();
    bio_stop_cores(&mut bio, cores);
    bio_clocking_when_idle(&mut bio);
    iox.set_ports_from_bio_bitmask(MOTOR_PINS, IoConfigMode::SetOnly);
    bio.bio.wfo(utra::bio_bdma::SFR_FIFO_CLR_SFR_FIFO_CLR, fifos);
    if !bio_load(utralib::HW_BIO_IMEM0_MEM, dshot_kernel())
        || (with_recorder && !bio_load(utralib::HW_BIO_IMEM1_MEM, sampler_kernel()))
    {
        return 0;
    }
    // quantum clock = bit rate * 8, as a divider with 8 fractional bits
    let divider = (bio_clock_hz as u64 * 256 / (rate_kbit as u64 * 1000 * QUANTA_PER_BIT)) as u32;
    bio.bio.wo(utra::bio_bdma::SFR_QDIV0, (divider >> 8) << 16 | (divider & 0xff) << 8);
    if with_recorder {
        bio.bio.wo(utra::bio_bdma::SFR_QDIV1, 0);
    }
    if bio_start_cores(&mut bio, cores) { bio_clock_hz } else { 0 }
}

/// The three tokens of the frame before: clock counter when the packets were
/// taken, at the first edge and at the end. Returns 1 when they were there.
extern "C" fn dshot_take_tokens(tokens: *mut u32) -> i32 {
    let bio = bio();
    if fifo_level(&bio, 1) < 3 {
        return 0;
    }
    for i in 0..3 {
        // safety: the HAL passes room for three words
        unsafe { tokens.add(i).write(bio.bio.r(utra::bio_bdma::SFR_RXF1) & CLOCK_MASK) };
    }
    1
}

extern "C" fn dshot_send(packets: *const u16) {
    let mut bio = bio();
    for i in 0..4 {
        // safety: the HAL passes four packets
        bio.bio.wo(utra::bio_bdma::SFR_TXF0, unsafe { packets.add(i).read() } as u32);
    }
}

/// Stops the generator and the recorder; the BIO UART, if open, runs on.
extern "C" fn dshot_close() {
    bio_stop_cores(&mut bio(), DSHOT_CORE | RECORDER_CORE);
    bio_pins_release(MOTOR_PINS);
}

/// Asks the recorder for the next `changes` changes of the BIO pins in `mask`.
/// It needs about 100 us to note the pins' present state. Does nothing while
/// the BIO UART is open: the recorder does not run then.
extern "C" fn recorder_arm(mask: u32, changes: u32) {
    if BIO_UART_OPEN.load(Ordering::Relaxed) != 0 {
        return;
    }
    let mut bio = bio();
    bio.bio.wo(utra::bio_bdma::SFR_TXF2, mask);
    bio.bio.wo(utra::bio_bdma::SFR_TXF2, changes);
}

/// Reads up to `wanted` recorded changes: clock counter and pin state of
/// each. Returns how many arrived; fewer means the recorder still waits and
/// `dshot_open()` has to restart it. None while the BIO UART is open.
extern "C" fn recorder_read(clocks: *mut u32, states: *mut u32, wanted: u32) -> u32 {
    if BIO_UART_OPEN.load(Ordering::Relaxed) != 0 {
        return 0;
    }
    let bio = bio();
    for i in 0..wanted as usize {
        let mut pair = [0u32; 2];
        for word in pair.iter_mut() {
            let mut polls = 0;
            while fifo_level(&bio, 3) == 0 {
                polls += 1;
                if polls > POLL_LIMIT {
                    return i as u32;
                }
            }
            *word = bio.bio.r(utra::bio_bdma::SFR_RXF3);
        }
        // safety: the HAL passes room for `wanted` entries in both arrays
        unsafe {
            clocks.add(i).write(pair[0] & CLOCK_MASK);
            states.add(i).write(pair[1]);
        }
    }
    wanted
}

// ---------------------------------------------------------------------- UART

// UART2 is the only UDMA UART on the Dabao's header (RX PB13, TX PB14). The
// bare-metal image and boot1 use it as their console at 1,000,000 baud, with
// its receive event in IRQARRAY5 enabled and the pins already set up
// (debug.rs, setup_rx()); while a blob runs the console goes to USB. These
// functions only change its rate, read its receive register and send from
// the IFRAM page the console uses for it, and uart_close() puts the console's
// rate back. The rate is in the UDMA UART's "poll" mode as the console sets
// it: every byte is read from the Valid/Data registers.

static UART_OPEN: AtomicU32 = AtomicU32::new(0);

fn uart2() -> Uart {
    let page = crate::platform::UART_IFRAM_ADDR;
    // safety: the console initialised UART2 with this page at start-up
    unsafe { Uart::get_handle(utra::udma_uart_2::HW_UDMA_UART_2_BASE, page, page) }
}

fn uart_register(uart: &Uart, register: UartReg) -> *mut u32 {
    // safety: the custom bank of a UDMA UART holds these registers
    unsafe { uart.csr().base().add(Bank::Custom as usize).add(register as usize) }
}

fn uart_irq_mask(on: bool) {
    let bit: u32 = 1 << utra::irqarray5::IRQARRAY5_IRQ;
    if on {
        EXTRA_MASK.fetch_or(bit, Ordering::Relaxed);
        mim::write(mim::read() | bit as usize);
    } else {
        EXTRA_MASK.fetch_and(!bit, Ordering::Relaxed);
        mim::write(mim::read() & !(bit as usize));
    }
}

/// UART2 at `baud`, 8N1, with its receive event raising SOURCE_UART. Returns
/// the rate the divider gives, 0 for a rate the divider cannot reach.
extern "C" fn uart_open(baud: u32) -> u32 {
    let perclk = crate::platform::iobench::perclk();
    if baud == 0 || perclk / baud == 0 || perclk / baud > 0xffff {
        return 0;
    }
    let mut uart = uart2();
    uart.set_baud(baud, perclk);
    uart.setup_async_read();
    let mut events = CSR::new(utra::irqarray5::HW_IRQARRAY5_BASE as *mut u32);
    events.rmwf(utra::irqarray5::EV_ENABLE_UART2_RX, 1);
    events.wo(utra::irqarray5::EV_PENDING, UART2_EVENTS);
    UART_OPEN.store(1, Ordering::Relaxed);
    uart_irq_mask(true);
    perclk / (perclk / baud)
}

/// Moves what the receiver holds into `buffer`, at most `max` bytes. Bytes
/// that came with an error (framing, parity, overrun) are dropped and counted.
extern "C" fn uart_read(buffer: *mut u8, max: u32, errors: *mut u32) -> u32 {
    if UART_OPEN.load(Ordering::Relaxed) == 0 {
        return 0;
    }
    let uart = uart2();
    let valid = uart_register(&uart, UartReg::Valid);
    let error = uart_register(&uart, UartReg::Error);
    let data = uart_register(&uart, UartReg::Data);
    let mut count = 0;
    let mut dropped = 0;
    // safety: registers of UART2; the HAL passes room for `max` bytes and one counter
    unsafe {
        while count < max && valid.read_volatile() != 0 {
            let failed = error.read_volatile() != 0;
            let byte = data.read_volatile() as u8;
            if failed {
                dropped += 1;
            } else {
                buffer.add(count as usize).write(byte);
                count += 1;
            }
        }
        *errors += dropped;
    }
    count
}

/// Starts sending up to UART_SEND_BYTES of `buffer` when the transmitter is
/// idle; returns how many bytes it took.
extern "C" fn uart_write(buffer: *const u8, length: u32) -> u32 {
    if UART_OPEN.load(Ordering::Relaxed) == 0 {
        return 0;
    }
    let uart = uart2();
    if uart.udma_busy(Bank::Tx) || uart.tx_busy() {
        return 0;
    }
    let count = (length as usize).min(UART_SEND_BYTES);
    let page = crate::platform::UART_IFRAM_ADDR as *mut u8;
    // safety: the first half of UART2's IFRAM page is its send buffer, which
    // nothing else uses while the blob owns the port; the HAL passes `length` bytes
    unsafe {
        core::ptr::copy_nonoverlapping(buffer, page, count);
        uart.udma_enqueue(Bank::Tx, core::slice::from_raw_parts(page as *const u8, count), 0);
    }
    count as u32
}

/// Back to the console: its rate, its receive set-up, its interrupt masked
/// again until the host's own mask is restored.
extern "C" fn uart_close() {
    if UART_OPEN.swap(0, Ordering::Relaxed) == 0 {
        return;
    }
    uart_irq_mask(false);
    let mut uart = uart2();
    uart.wait_tx_done();
    uart.set_baud(crate::platform::UART_BAUD, crate::platform::iobench::perclk());
    uart.setup_async_read();
    let mut events = CSR::new(utra::irqarray5::HW_IRQARRAY5_BASE as *mut u32);
    events.wo(utra::irqarray5::EV_PENDING, UART2_EVENTS);
}

// ------------------------------------------------------------------ BIO UART

// A UART on two pins of the Dabao's header that no boot stage uses, from two
// BIO cores: RX on core 2 with FIFO 2, TX on core 3 with FIFO 3. DShot keeps
// core 0 with FIFOs 0 and 1; the edge recorder (core 1, FIFOs 2 and 3) does
// not run while the UART is open. Both cores count 8 quanta per bit, so one
// divider serves both and rates down to 2400 baud fit the 16-bit divider.
//
// The receiver's words in FIFO 2: the byte in bits 0..7, bit 8 set when the
// stop bit was low (framing error, the byte is dropped), in bits 16..31 the
// bytes lost before this one because the FIFO was full. FIFO 2 raises BIO
// interrupt 0 (IRQARRAY18) while it holds more than RX_IRQ_LEVEL words, so
// the CPU takes one interrupt per four bytes; the timer thread collects the
// rest. Eight words wait in the FIFO: 694 us at 115200 baud, 347 us at 230400.

/// RX on BIO bit 23 = PC7 (header pin 9), TX on bit 24 = PC8 (header pin 7).
const BIO_UART_RX_BIT: u32 = 23;
const BIO_UART_TX_BIT: u32 = 24;
const BIO_UART_RX_PIN: u8 = 7;
const BIO_UART_TX_PIN: u8 = 8;
const BIO_UART_CORES: u32 = 0b1100;
const BIO_UART_FIFOS: u32 = 0b1100;
const BIO_UART_QUANTA_PER_BIT: u64 = 8;
/// The divider's integer part has 16 bits: 700 MHz / 65536 / 8 = 1335 baud.
const BIO_UART_MIN_BAUD: u32 = 2400;
const BIO_UART_MAX_BAUD: u32 = 1_000_000;
/// bio_uart_open()'s flags: RX listens to the TX pin (a test without wires).
const BIO_UART_LOOPBACK: u32 = 1;
const BIO_FIFO_WORDS: u32 = 8;
/// FIFO 2's event slot 0 is "more than RX_IRQ_LEVEL words" (event bit 28, the
/// interrupt), slot 1 is "full" (event bit 29, which the RX kernel reads).
const RX_IRQ_LEVEL: u32 = 3;
const RX_IRQ_EVENT_SLOT: u32 = 4;
const RX_FULL_EVENT_SLOT: u32 = 5;
const RX_IRQ_EVENT: u32 = 1 << (24 + RX_IRQ_EVENT_SLOT);
/// BIO interrupt 0 in IRQARRAY18.
const BIO_IRQ0_EVENT: u32 = 1;
const RX_FRAMING_ERROR: u32 = 1 << 8;

/// Set from the first open to the close: cores 2 and 3 and FIFOs 2 and 3 are
/// the UART's, so the edge recorder stays off.
static BIO_UART_OPEN: AtomicU32 = AtomicU32::new(0);
/// Set only while both cores run and have their set-up words: before that a
/// byte written to FIFO 3 would be taken for the TX pin mask, and a word read
/// from FIFO 2 could be the receiver's set-up word.
static BIO_UART_READY: AtomicU32 = AtomicU32::new(0);

// Receiver, core 2. FIFO 2 in: the pin mask, then the pins to make inputs
// (the same mask, or 0 when listening to the TX pin); then one word out per
// byte. A falling edge seen at a quantum starts a byte; the bits are sampled
// 12 quanta later and every 8 after, the stop bit included. Event bit 23 is
// set once and never cleared, so that reading x30 returns the events at once.
#[rustfmt::skip]
bio_code!(bio_uart_rx_kernel, HALIO_BIO_UART_RX_START, HALIO_BIO_UART_RX_END,
    "mv x26, x18",       // the RX pin
    "mv x25, x18",       // made an input, unless it is the TX pin
    "li x7, 1",
    "slli x7, x7, 23",
    "mv x28, x7",        // event bit 23 on
    "mv x27, x7",        // x30 waits for it only
    "li x8, 0",          // bytes lost since the last word
"10:",
    "mv x20, x0",
    "mv x5, x21",
    "and x5, x5, x26",
    "bne x5, x0, 10b",   // high: no start bit yet
    "li x6, 12",         // to the middle of bit 0
"11:",
    "mv x20, x0",
    "addi x6, x6, -1",
    "bne x6, x0, 11b",
    "li x3, 8",
    "li x2, 0",
"12:",
    "mv x5, x21",
    "and x5, x5, x26",
    "srli x2, x2, 1",
    "beq x5, x0, 13f",
    "ori x2, x2, 0x80",
"13:",
    "li x6, 8",          // to the middle of the next bit, the stop bit last
"14:",
    "mv x20, x0",
    "addi x6, x6, -1",
    "bne x6, x0, 14b",
    "addi x3, x3, -1",
    "bne x3, x0, 12b",
    "mv x5, x21",
    "and x5, x5, x26",
    "bne x5, x0, 15f",
    "ori x2, x2, 0x100", // stop bit low: framing error
"15:",
    "mv x5, x30",        // the events; bit 29: FIFO 2 is full
    "srli x5, x5, 29",
    "andi x5, x5, 1",
    "beq x5, x0, 16f",
    "addi x8, x8, 1",    // no room: the byte is lost and counted
    "j 17f",
"16:",
    "slli x9, x8, 16",
    "or x2, x2, x9",
    "mv x18, x2",
    "li x8, 0",
"17:",
    "mv x5, x21",        // wait for the line to be high again
    "and x5, x5, x26",
    "bne x5, x0, 10b",
    "mv x20, x0",
    "j 17b"
);

// Transmitter, core 3. FIFO 3 in: the pin mask, then one byte per word, sent
// 8N1, least significant bit first, 8 quanta per bit. The pin goes high
// before it becomes an output, so the receiver sees no false start bit.
#[rustfmt::skip]
bio_code!(bio_uart_tx_kernel, HALIO_BIO_UART_TX_START, HALIO_BIO_UART_TX_END,
    "mv x26, x19",       // the TX pin
    "mv x22, x26",       // high
    "mv x24, x26",       // then an output
"20:",
    "mv x2, x19",        // the next byte; waits while there is none
    "ori x2, x2, 0x100", // the stop bit after the data bits
    "slli x2, x2, 1",    // the start bit before them
    "li x3, 10",
    "mv x20, x0",        // start on a quantum
"21:",
    "andi x4, x2, 1",
    "beq x4, x0, 22f",
    "mv x22, x26",
    "j 23f",
"22:",
    "mv x23, x0",
"23:",
    "li x6, 8",
"24:",
    "mv x20, x0",
    "addi x6, x6, -1",
    "bne x6, x0, 24b",
    "srli x2, x2, 1",
    "addi x3, x3, -1",
    "bne x3, x0, 21b",
    "j 20b"
);

fn bio_uart_irq(on: bool) {
    let bit: u32 = 1 << utra::irqarray18::IRQARRAY18_IRQ;
    let mut events = CSR::new(utra::irqarray18::HW_IRQARRAY18_BASE as *mut u32);
    if on {
        events.wo(utra::irqarray18::EV_PENDING, BIO_IRQ0_EVENT);
        events.rmwf(utra::irqarray18::EV_ENABLE_PIOIRQ0_DUPE, 1);
        EXTRA_MASK.fetch_or(bit, Ordering::Relaxed);
        mim::write(mim::read() | bit as usize);
    } else {
        EXTRA_MASK.fetch_and(!bit, Ordering::Relaxed);
        mim::write(mim::read() & !(bit as usize));
        events.rmwf(utra::irqarray18::EV_ENABLE_PIOIRQ0_DUPE, 0);
        events.wo(utra::irqarray18::EV_PENDING, BIO_IRQ0_EVENT);
    }
}

/// FIFO 2's two level events (interrupt and full) and BIO interrupt 0 on the
/// first of them, level-triggered.
fn bio_uart_events(bio: &mut Bio) {
    bio.bio.rmwf(utra::bio_bdma::SFR_ELEVEL_FIFO_EVENT_LEVEL4, RX_IRQ_LEVEL);
    bio.bio.rmwf(utra::bio_bdma::SFR_ELEVEL_FIFO_EVENT_LEVEL5, BIO_FIFO_WORDS);
    // SFR_ETYPE: "less than" bits 0..7, "equal" 8..15, "greater than" 16..23
    let slots: u32 = (1 << RX_IRQ_EVENT_SLOT) | (1 << RX_FULL_EVENT_SLOT);
    let others = bio.bio.r(utra::bio_bdma::SFR_ETYPE) & !(slots | (slots << 8) | (slots << 16));
    let full_equal = 1 << (8 + RX_FULL_EVENT_SLOT);
    let irq_greater = 1 << (16 + RX_IRQ_EVENT_SLOT);
    bio.bio.wo(utra::bio_bdma::SFR_ETYPE, others | full_equal | irq_greater);
    bio.bio.wo(utra::bio_bdma::SFR_IRQMASK_0, RX_IRQ_EVENT);
    let edge = bio.bio.r(utra::bio_bdma::SFR_IRQ_EDGE);
    bio.bio.wo(utra::bio_bdma::SFR_IRQ_EDGE, edge & !1);
}

/// RX with the pad's pull-up and Schmitt trigger, so that an open line idles
/// high instead of producing start bits; TX at 4 mA.
fn bio_uart_pads(loopback: bool) {
    let iox = Iox::new(utra::iox::HW_IOX_BASE as *mut u32);
    let drive = Some(IoxDriveStrength::Drive4mA);
    iox.setup_pin(IoxPort::PC, BIO_UART_TX_PIN, None, None, None, None, None, drive);
    if !loopback {
        iox.setup_pin(
            IoxPort::PC,
            BIO_UART_RX_PIN,
            None,
            None,
            Some(IoxEnable::Enable),
            Some(IoxEnable::Enable),
            None,
            None,
        );
    }
}

/// The UART at `baud` (2400 to 1,000,000), 8N1, RX on PC7 and TX on PC8, or
/// with BIO_UART_LOOPBACK in `flags` RX listening to PC8 and PC7 untouched.
/// Calling it again restarts both cores at the new rate. Stops the edge
/// recorder; DShot runs on. Returns the rate the divider gives, 0 on failure.
extern "C" fn bio_uart_open(baud: u32, flags: u32) -> u32 {
    if !(BIO_UART_MIN_BAUD..=BIO_UART_MAX_BAUD).contains(&baud) {
        return 0;
    }
    let loopback = flags & BIO_UART_LOOPBACK != 0;
    let bio_clock_hz = crate::platform::SYSTEM_CLOCK_FREQUENCY as u64;
    let mut bio = bio();
    BIO_UART_READY.store(0, Ordering::Relaxed);
    bio_uart_irq(false);
    bio_stop_cores(&mut bio, BIO_UART_CORES | RECORDER_CORE);
    BIO_UART_OPEN.store(1, Ordering::Relaxed);
    bio_clocking_when_idle(&mut bio);
    bio.bio.wfo(utra::bio_bdma::SFR_FIFO_CLR_SFR_FIFO_CLR, BIO_UART_FIFOS);
    if !bio_load(utralib::HW_BIO_IMEM2_MEM, bio_uart_rx_kernel())
        || !bio_load(utralib::HW_BIO_IMEM3_MEM, bio_uart_tx_kernel())
    {
        bio_uart_close();
        return 0;
    }
    // quantum = baud * 8, as a divider with 8 fractional bits
    let divider = bio_clock_hz * 256 / (baud as u64 * BIO_UART_QUANTA_PER_BIT);
    let qdiv = ((divider >> 8) << 16 | (divider & 0xff) << 8) as u32;
    bio.bio.wo(utra::bio_bdma::SFR_QDIV2, qdiv);
    bio.bio.wo(utra::bio_bdma::SFR_QDIV3, qdiv);
    bio_uart_events(&mut bio);
    let tx_mask = 1 << BIO_UART_TX_BIT;
    let rx_mask = if loopback { tx_mask } else { 1 << BIO_UART_RX_BIT };
    let iox = Iox::new(utra::iox::HW_IOX_BASE as *mut u32);
    iox.set_ports_from_bio_bitmask(tx_mask | rx_mask, IoConfigMode::SetOnly);
    bio_uart_pads(loopback);
    if !bio_start_cores(&mut bio, BIO_UART_CORES) {
        bio_uart_close();
        return 0;
    }
    bio.bio.wo(utra::bio_bdma::SFR_TXF3, tx_mask);
    bio.bio.wo(utra::bio_bdma::SFR_TXF2, rx_mask);
    bio.bio.wo(utra::bio_bdma::SFR_TXF2, if loopback { 0 } else { rx_mask });
    // The receiver takes both words within a few cycles; what stays in FIFO 2
    // after this is received data.
    for _ in 0..POLL_LIMIT {
        if fifo_level(&bio, 2) == 0 {
            break;
        }
    }
    BIO_UART_READY.store(1, Ordering::Relaxed);
    bio_uart_irq(true);
    (bio_clock_hz * 256 / (divider * BIO_UART_QUANTA_PER_BIT)) as u32
}

/// Moves what FIFO 2 holds into `buffer`, at most `max` bytes. Bytes with a
/// framing error, and bytes the receiver lost to a full FIFO, are added to
/// `*errors`.
extern "C" fn bio_uart_read(buffer: *mut u8, max: u32, errors: *mut u32) -> u32 {
    if BIO_UART_READY.load(Ordering::Relaxed) == 0 {
        return 0;
    }
    let bio = bio();
    let mut count = 0;
    let mut failed = 0;
    while count < max && fifo_level(&bio, 2) != 0 {
        let word = bio.bio.r(utra::bio_bdma::SFR_RXF2);
        failed += word >> 16;
        if word & RX_FRAMING_ERROR != 0 {
            failed += 1;
        } else {
            // safety: the HAL passes room for `max` bytes
            unsafe { buffer.add(count as usize).write(word as u8) };
            count += 1;
        }
    }
    // safety: the HAL passes one counter
    unsafe { *errors += failed };
    count
}

/// Puts as many of `length` bytes into FIFO 3 as it has room for (at most 8)
/// and returns how many.
extern "C" fn bio_uart_write(buffer: *const u8, length: u32) -> u32 {
    if BIO_UART_READY.load(Ordering::Relaxed) == 0 {
        return 0;
    }
    let mut bio = bio();
    let count = length.min(BIO_FIFO_WORDS - fifo_level(&bio, 3).min(BIO_FIFO_WORDS));
    for i in 0..count as usize {
        // safety: the HAL passes `length` bytes
        bio.bio.wo(utra::bio_bdma::SFR_TXF3, unsafe { buffer.add(i).read() } as u32);
    }
    count
}

/// Waits (at most about 50 ms) until FIFO 3 is empty, so that only the byte
/// being sent can be cut off, then stops both cores and gives PC7 and PC8 back
/// as plain inputs. The edge recorder comes back with the next dshot_open().
extern "C" fn bio_uart_close() {
    if BIO_UART_OPEN.load(Ordering::Relaxed) == 0 {
        return;
    }
    BIO_UART_READY.store(0, Ordering::Relaxed);
    bio_uart_irq(false);
    let mut bio = bio();
    for _ in 0..POLL_LIMIT {
        if fifo_level(&bio, 3) == 0 {
            break;
        }
    }
    bio_stop_cores(&mut bio, BIO_UART_CORES);
    bio.bio.wo(utra::bio_bdma::SFR_IRQMASK_0, 0);
    bio.bio.wfo(utra::bio_bdma::SFR_FIFO_CLR_SFR_FIFO_CLR, BIO_UART_FIFOS);
    bio_pins_release(1 << BIO_UART_RX_BIT | 1 << BIO_UART_TX_BIT);
    let iox = Iox::new(utra::iox::HW_IOX_BASE as *mut u32);
    for pin in [BIO_UART_RX_PIN, BIO_UART_TX_PIN] {
        let (input, gpio) = (Some(IoxDir::Input), Some(IoxFunction::Gpio));
        iox.setup_pin(IoxPort::PC, pin, input, gpio, None, None, None, None);
    }
    BIO_UART_OPEN.store(0, Ordering::Relaxed);
}

/// Gives every port a blob may have taken back to the host. Called when a
/// blob has returned, however it ended.
pub fn release_all() {
    uart_close();
    bio_uart_close();
}
