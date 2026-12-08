//! `fcbench` REPL command: runs a blob flashed next to this image and times it
//! with TIMER0.
//!
//! A blob is self-contained machine code with a small header (see
//! dabao/blob/fc_host.h). It either executes in place from RRAM or is copied
//! to the RAM address it was linked for.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};

use utralib::{CSR, utra};
use vexriscv::register::vexriscv::mim;

/// Peripheral functions for AP_HAL_Baochip's drivers (ap_hal_baochip/host).
#[path = "halio.rs"]
pub mod halio;

const MAGIC: u32 = 0x3142_4346;
/// Blobs may only be copied above the heap and the exception scratch page.
const RAM_BLOB_START: usize = crate::platform::RAM_BASE + 0x10_0000;
const RAM_BLOB_END: usize = crate::platform::RAM_BASE + 0x18_0000;
/// Start of the Xous kernel region: room for a blob that does not fit into this
/// image and is flashed as its own UF2 file (dabao/ardupilot.sh).
const EXTERNAL_BLOB: usize = 0x600A_0000;
/// Free-running counter of the RTC block. On a Dabao it advances about 770
/// times per second and drifts, so the host measures its rate (capture.py).
const RTC_COUNTER: *const u32 = 0x4006_1000 as *const u32;
const RTC_CONTROL: *mut u32 = 0x4006_100c as *mut u32;
/// About a third of a second.
const CALIBRATION_COUNTS: u32 = 256;
/// Far longer than one RTC count at any plausible timer clock.
const CALIBRATION_TIMEOUT_TICKS: u64 = 20_000_000_000;

#[repr(C)]
struct Header {
    magic: u32,
    load_addr: u32,
    load_size: u32,
    entry: u32,
    name: [u8; 32],
}

#[repr(C)]
struct Host {
    putc: extern "C" fn(u32),
    ticks: extern "C" fn() -> u32,
    empty_cost: u32,
}

pub(crate) fn flush() {
    #[cfg(feature = "bao1x-usb")]
    if crate::USB_CONNECTED.load(core::sync::atomic::Ordering::SeqCst) {
        crate::usb::flush();
    }
}

/// How long the panic handler waits for the USB console, in loop iterations
/// (some tens of milliseconds).
#[cfg(feature = "bao1x-usb")]
const PANIC_USB_WAIT: u32 = 2_000_000;

/// Whether the USB console has sent what it had, within PANIC_USB_WAIT.
#[cfg(feature = "bao1x-usb")]
pub(crate) fn wait_usb_idle() -> bool {
    for _ in 0..PANIC_USB_WAIT {
        if crate::platform::usb::TX_IDLE.load(core::sync::atomic::Ordering::SeqCst) {
            return true;
        }
    }
    false
}

/// Last step of the panic handler, after the message is queued: a system
/// reset. With interrupts on it first gives the USB console a bounded time to
/// send the message. With interrupts off (a panic in the trap handler) the
/// console cannot make progress, so it does not wait: a wait there ends in
/// the watchdog's core reset, which the chip does not always come back from.
pub(crate) fn panic_exit() -> ! {
    #[cfg(feature = "bao1x-usb")]
    if riscv::register::mstatus::read().mie()
        && crate::USB_CONNECTED.load(core::sync::atomic::Ordering::SeqCst)
        && wait_usb_idle()
    {
        crate::usb::flush();
        wait_usb_idle();
    }
    halio::system_reset()
}

extern "C" fn host_putc(c: u32) {
    let uart = crate::debug::Uart {};
    if c as u8 == b'\n' {
        uart.putc(b'\r');
        uart.putc(b'\n');
        flush();
    } else {
        uart.putc(c as u8);
    }
}

/// TIMER0 counts down; return it as an up-counter.
pub(crate) extern "C" fn host_ticks() -> u32 {
    let mut timer = CSR::new(utra::timer0::HW_TIMER0_BASE as *mut u32);
    timer.wfo(utra::timer0::UPDATE_VALUE_UPDATE_VALUE, 1);
    0u32.wrapping_sub(timer.rf(utra::timer0::VALUE_VALUE))
}

/// Free-running, 2^32 ticks per period. `delay()` does not work until
/// `crate::platform::setup_timer()` restores the 1 ms tick.
pub(crate) fn take_timer() {
    let mut timer = CSR::new(utra::timer0::HW_TIMER0_BASE as *mut u32);
    timer.wfo(utra::timer0::EN_EN, 0);
    timer.wfo(utra::timer0::EV_ENABLE_ZERO, 0);
    timer.wfo(utra::timer0::LOAD_LOAD, u32::MAX);
    timer.wfo(utra::timer0::RELOAD_RELOAD, u32::MAX);
    timer.wfo(utra::timer0::EN_EN, 1);
}

fn rtc_counter() -> u32 { unsafe { RTC_COUNTER.read_volatile() } }

/// Polls until the RTC counter changes, adding elapsed ticks to `elapsed`.
/// Returns false when the RTC does not advance.
fn wait_rtc_edge(last_ticks: &mut u32, elapsed: &mut u64) -> bool {
    let count = rtc_counter();
    let deadline = *elapsed + CALIBRATION_TIMEOUT_TICKS;
    while rtc_counter() == count {
        let now = host_ticks();
        *elapsed += now.wrapping_sub(*last_ticks) as u64;
        *last_ticks = now;
        if *elapsed > deadline {
            return false;
        }
    }
    true
}

/// Counts TIMER0 ticks over a fixed number of RTC counts. Together with the
/// RTC rate that the host measures, this gives the timer's tick rate.
pub(crate) fn calibrate() {
    // start the RTC, as the `bogomips` command does
    unsafe { RTC_CONTROL.write_volatile(1) };
    let mut last = host_ticks();
    let mut elapsed = 0u64;
    if !wait_rtc_edge(&mut last, &mut elapsed) {
        crate::println!("FCBENCH cal error=rtc_not_running");
        flush();
        return;
    }
    crate::println!("FCBENCH cal begin");
    flush();
    last = host_ticks();
    elapsed = 0;
    for _ in 0..CALIBRATION_COUNTS {
        if !wait_rtc_edge(&mut last, &mut elapsed) {
            crate::println!("FCBENCH cal error=rtc_stopped");
            flush();
            return;
        }
    }
    crate::println!("FCBENCH cal end rtc_counts={} ticks={}", CALIBRATION_COUNTS, elapsed);
    flush();
}

fn run(slot: &str, stored_addr: usize) {
    let host = Host { putc: host_putc, ticks: host_ticks, empty_cost: 0 };
    run_with(slot, stored_addr, &host);
}

fn run_with(slot: &str, stored_addr: usize, host: *const Host) {
    // safety: `stored_addr` is in memory-mapped RRAM; a slot without a blob fails the magic check
    let header = unsafe { (stored_addr as *const Header).read_unaligned() };
    if header.magic != MAGIC {
        crate::println!("FCBENCH error slot={} bad_magic=0x{:08x}", slot, header.magic);
        return;
    }
    let load_addr = header.load_addr as usize;
    let load_size = header.load_size as usize;
    let name_len = header.name.iter().position(|&b| b == 0).unwrap_or(header.name.len());
    let name = core::str::from_utf8(&header.name[..name_len]).unwrap_or("?");

    let placement = if load_addr == stored_addr {
        "xip"
    } else if load_addr >= RAM_BLOB_START && load_addr + load_size <= RAM_BLOB_END {
        // safety: the range is above the heap and scratch page and far below the stack
        unsafe {
            core::ptr::copy_nonoverlapping(stored_addr as *const u8, load_addr as *mut u8, load_size);
            // fence.i: drop instruction-cache lines left from a previous blob
            core::arch::asm!(".word 0x0000100f");
        }
        "ram"
    } else {
        crate::println!(
            "FCBENCH error slot={} linked_for=0x{:08x} stored_at=0x{:08x}",
            slot,
            load_addr,
            stored_addr
        );
        return;
    };

    crate::println!(
        "FCBENCH begin slot={} name={} placement={} load=0x{:08x} size={}",
        slot,
        name,
        placement,
        load_addr,
        load_size
    );
    flush();
    // safety: the header was produced by the blob's own linker script
    let entry: extern "C" fn(*const Host) -> i32 = unsafe { core::mem::transmute(header.entry as usize) };
    let code = entry(host);
    crate::println!("FCBENCH end slot={} name={} rc={}", slot, name, code);
    flush();
}

/// What the FreeRTOS test blob gets on top of `Host` (dabao/freertos/rt_host.h):
/// TIMER0 as a periodic interrupt or free-running, with every other interrupt
/// source masked while the blob owns the trap vector, except those that the
/// peripheral functions of halio.rs (ap_hal_baochip/port/io_host.h) switch on.
#[repr(C)]
struct RtHost {
    base: Host,
    timer_start: extern "C" fn(u32),
    timer_stop: extern "C" fn(),
    timer_take: extern "C" fn() -> u32,
    timer_since_expiry: extern "C" fn() -> u32,
    ticks_per_second: u32,
    samples_per_run: u32,
    ekf_passes: u32,
    io: halio::IoHost,
}

static RT_RELOAD: AtomicU32 = AtomicU32::new(0);
static RT_SAVED_MASK: AtomicUsize = AtomicUsize::new(0);
static RT_MASKED: AtomicBool = AtomicBool::new(false);

/// Current value of the down-counter.
#[inline(always)]
fn timer_value() -> u32 {
    let mut timer = CSR::new(utra::timer0::HW_TIMER0_BASE as *mut u32);
    timer.wfo(utra::timer0::UPDATE_VALUE_UPDATE_VALUE, 1);
    timer.rf(utra::timer0::VALUE_VALUE)
}

extern "C" fn rt_timer_start(period_ticks: u32) {
    let mut timer = CSR::new(utra::timer0::HW_TIMER0_BASE as *mut u32);
    timer.wfo(utra::timer0::EV_ENABLE_ZERO, 0);
    if !RT_MASKED.swap(true, Ordering::Relaxed) {
        RT_SAVED_MASK.store(mim::read(), Ordering::Relaxed);
    }
    mim::write(0);
    if period_ticks == 0 {
        take_timer();
        return;
    }
    timer.wfo(utra::timer0::EN_EN, 0);
    timer.wfo(utra::timer0::EV_PENDING_ZERO, 1);
    timer.wfo(utra::timer0::LOAD_LOAD, period_ticks - 1);
    timer.wfo(utra::timer0::RELOAD_RELOAD, period_ticks - 1);
    RT_RELOAD.store(period_ticks - 1, Ordering::Relaxed);
    timer.wfo(utra::timer0::EN_EN, 1);
    timer.wfo(utra::timer0::EV_PENDING_ZERO, 1);
    timer.wfo(utra::timer0::EV_ENABLE_ZERO, 1);
    mim::write((1 << utra::timer0::TIMER0_IRQ) | halio::extra_interrupt_mask());
    // safety: the blob's trap handler is installed and expects these interrupts
    unsafe { riscv::register::mie::set_mext() };
}

extern "C" fn rt_timer_stop() {
    let mut timer = CSR::new(utra::timer0::HW_TIMER0_BASE as *mut u32);
    timer.wfo(utra::timer0::EV_ENABLE_ZERO, 0);
    timer.wfo(utra::timer0::EV_PENDING_ZERO, 1);
    take_timer();
    if RT_MASKED.swap(false, Ordering::Relaxed) {
        mim::write(RT_SAVED_MASK.load(Ordering::Relaxed));
    }
}

/// The counter was reloaded one tick after it reached zero.
extern "C" fn rt_timer_take() -> u32 {
    let value = timer_value();
    let mut timer = CSR::new(utra::timer0::HW_TIMER0_BASE as *mut u32);
    timer.wfo(utra::timer0::EV_PENDING_ZERO, 1);
    RT_RELOAD.load(Ordering::Relaxed).wrapping_sub(value)
}

extern "C" fn rt_timer_since_expiry() -> u32 { RT_RELOAD.load(Ordering::Relaxed).wrapping_sub(timer_value()) }

/// Runs the FreeRTOS latency test flashed at EXTERNAL_BLOB.
fn run_rt() {
    let host = RtHost {
        base: Host { putc: host_putc, ticks: host_ticks, empty_cost: 0 },
        timer_start: rt_timer_start,
        timer_stop: rt_timer_stop,
        timer_take: rt_timer_take,
        timer_since_expiry: rt_timer_since_expiry,
        ticks_per_second: crate::platform::SYSTEM_CLOCK_FREQUENCY / 2,
        samples_per_run: 100_000,
        ekf_passes: 1,
        io: halio::host(),
    };
    // safety: the address is in memory-mapped RRAM
    let header = unsafe { (EXTERNAL_BLOB as *const Header).read_unaligned() };
    if header.magic != MAGIC || !header.name.starts_with(b"freertos") {
        crate::println!("FCBENCH error slot=x no_freertos_blob_at=0x{:08x}", EXTERNAL_BLOB);
        return;
    }
    run_with("x", EXTERNAL_BLOB, &host.base);
    // A blob that took UART2 leaves it at its own rate; the console wants its own back.
    halio::release_all();
    // An AP_HAL_Baochip blob starts the watchdog with its first feed. If it
    // then stops feeding, whatever it is stuck in, the chip resets instead of
    // leaving a board that nothing can reach.
    let guarded = halio::watchdog_stop();
    crate::println!("FCBENCH watchdog was_running={}", guarded as u32);
}

/// Shows that the watchdog brings a stuck board back: interrupts off, no
/// feeding, forever. The chip must reset within about half a minute. With
/// interrupts off the watchdog's interrupt is not taken, so this is its core
/// reset; the loop has no memory access.
fn watchdog_test() -> ! {
    crate::println!("FCBENCH wdt armed; the chip must reset by itself");
    flush();
    halio::watchdog_start();
    // safety: this function never returns
    unsafe { riscv::register::mstatus::clear_mie() };
    loop {}
}

extern "C" fn discard_putc(_c: u32) {}

/// Runs the blob at EXTERNAL_BLOB as a workload: its output is dropped and it
/// gets `ticks` as its clock, so it does not touch TIMER0. Returns its exit
/// code, or None when no blob that executes in place is flashed there.
pub(crate) fn run_external_as_load(ticks: extern "C" fn() -> u32) -> Option<i32> {
    // safety: the address is in memory-mapped RRAM
    let header = unsafe { (EXTERNAL_BLOB as *const Header).read_unaligned() };
    if header.magic != MAGIC || header.load_addr as usize != EXTERNAL_BLOB {
        return None;
    }
    let host = Host { putc: discard_putc, ticks, empty_cost: 0 };
    // safety: the header was produced by the blob's own linker script
    let entry: extern "C" fn(*const Host) -> i32 = unsafe { core::mem::transmute(header.entry as usize) };
    Some(entry(&host))
}

/// `fcbench cal` measures the timer clock; `fcbench x` runs the blob flashed
/// separately at EXTERNAL_BLOB.
/// `fcbench rt` runs the FreeRTOS latency test (dabao/freertos) flashed there.
/// `fcbench io` hands over to the I/O timing tests of iobench.rs.
/// `fcbench wdt` hangs on purpose to show that the watchdog resets the chip.
pub fn command(args: &[alloc::string::String]) {
    let what = args.first().map(|s| s.as_str()).unwrap_or("");
    crate::println!(
        "FCBENCH start unit=timer0_ticks configured_fclk_hz={} configured_cpu_hz={}",
        crate::platform::SYSTEM_CLOCK_FREQUENCY,
        crate::platform::SYSTEM_CLOCK_FREQUENCY / 2
    );
    flush();
    take_timer();
    match what {
        "cal" => calibrate(),
        "x" => {
            calibrate();
            run("x", EXTERNAL_BLOB);
            calibrate();
        }
        "rt" => {
            calibrate();
            run_rt();
            calibrate();
        }
        "wdt" => watchdog_test(),
        "io" => {
            crate::platform::iobench::command(&args[1..]);
            return;
        }
        _ => crate::println!("usage: fcbench cal|x|rt|wdt|io [irq|dshot|spi]"),
    }
    crate::platform::setup_timer();
    crate::println!("FCBENCH done");
    flush();
}
