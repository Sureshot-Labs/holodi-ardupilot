//! `iobench` REPL command: times the I/O paths a flight controller depends on,
//! on the chip itself, with nothing attached to the pins.
//!
//! - `irq`: latency of a periodic TIMER0 interrupt, idle and under load.
//! - `dshot`: DShot frames for four motors from a BIO core, checked by a second
//!   BIO core that timestamps the edges it sees on the pins.
//! - `spi`: IMU-shaped transfers on SPIM2 (PC0 clock, PC1 MOSI, PC2 MISO,
//!   PC3 chip select), MISO floating; the GPIO input register shows the pins.
//!
//! All times are printed in TIMER0 ticks (one CPU clock cycle) or in BIO clock
//! cycles; dabao/io/report.py converts them.

use alloc::boxed::Box;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, Ordering};

use bao1x_api::bio::IoConfigMode;
use bao1x_api::*;
use bao1x_hal::ifram::IframRange;
use bao1x_hal::iox::Iox;
use bao1x_hal::udma::{Bank, GlobalConfig, Spim, SpimClkPha, SpimClkPol, SpimCs, Udma};
use utralib::{CSR, utra};
use vexriscv::register::vexriscv::mim;

use crate::platform::fcbench::{calibrate, flush, host_ticks, run_external_as_load, take_timer};

/// TIMER0 counts CPU clock cycles.
const TICKS_PER_SECOND: u32 = crate::platform::SYSTEM_CLOCK_FREQUENCY / 2;

static PERCLK: AtomicU32 = AtomicU32::new(0);

/// Called once at boot with the peripheral clock that the clock setup chose.
pub fn set_perclk(hz: u32) { PERCLK.store(hz, Ordering::Relaxed); }

pub fn perclk() -> u32 { PERCLK.load(Ordering::Relaxed) }

fn timer() -> CSR<u32> { CSR::new(utra::timer0::HW_TIMER0_BASE as *mut u32) }

/// Current value of the down-counter.
#[inline(always)]
fn timer_value() -> u32 {
    let mut timer = timer();
    timer.wfo(utra::timer0::UPDATE_VALUE_UPDATE_VALUE, 1);
    timer.rf(utra::timer0::VALUE_VALUE)
}

/// Ends a line of output and waits until the USB interrupts that sending it
/// causes are over, so that they do not land in the next measurement. Needs
/// TIMER0 free-running.
fn settle() {
    flush();
    wait_ticks(TICKS_PER_SECOND / 100);
}

fn wait_ticks(ticks: u32) {
    let start = host_ticks();
    while host_ticks().wrapping_sub(start) < ticks {}
}

// ---------------------------------------------------------------- interrupts

const BINS: usize = 1024;
/// One histogram bin is 4 ticks.
const BIN_SHIFT: u32 = 2;
const INTERRUPTS_PER_RUN: u32 = 100_000;
/// A step of the idle loop's clock larger than this is an interrupt.
const GAP_THRESHOLD: u32 = 100;

struct IrqStats {
    count: u32,
    min: u32,
    max: u32,
    sum: u64,
    body_max: u32,
    body_sum: u64,
    /// Interrupt entries that had a source other than TIMER0 pending.
    foreign: u32,
    hist: [u32; BINS],
}

static IRQ_ACTIVE: AtomicBool = AtomicBool::new(false);
static IRQ_RELOAD: AtomicU32 = AtomicU32::new(0);
static IRQ_STATS: AtomicPtr<IrqStats> = AtomicPtr::new(core::ptr::null_mut());

/// First thing the trap handler does: the timer value at handler entry.
#[inline(always)]
pub fn irq_entry() -> u32 { if IRQ_ACTIVE.load(Ordering::Relaxed) { timer_value() } else { 0 } }

/// Called by the trap handler with the pending interrupt lines.
#[inline(always)]
pub fn note_pending(pending: u32) {
    if IRQ_ACTIVE.load(Ordering::Relaxed) && pending & !(1 << utra::timer0::TIMER0_IRQ) != 0 {
        // safety: only the trap handler writes while a run is active
        unsafe { (*IRQ_STATS.load(Ordering::Relaxed)).foreign += 1 };
    }
}

/// Handles a TIMER0 interrupt of a running latency test. Returns false when no
/// test is running, so that the image's own handler takes it.
pub fn timer_irq(entry_value: u32) -> bool {
    if !IRQ_ACTIVE.load(Ordering::Relaxed) {
        return false;
    }
    timer().wfo(utra::timer0::EV_PENDING_ZERO, 1);
    let reload = IRQ_RELOAD.load(Ordering::Relaxed);
    // safety: only the trap handler writes while a run is active
    let stats = unsafe { &mut *IRQ_STATS.load(Ordering::Relaxed) };
    // The counter was reloaded one tick after it reached zero.
    let latency = reload.wrapping_sub(entry_value);
    stats.count += 1;
    stats.sum += latency as u64;
    stats.min = stats.min.min(latency);
    stats.max = stats.max.max(latency);
    let bin = ((latency >> BIN_SHIFT) as usize).min(BINS - 1);
    stats.hist[bin] += 1;

    let exit_value = timer_value();
    let body =
        if exit_value <= entry_value { entry_value - exit_value } else { entry_value + reload + 1 - exit_value };
    stats.body_sum += body as u64;
    stats.body_max = stats.body_max.max(body);
    true
}

fn irq_count() -> u32 {
    // safety: a u32 read; the handler may be updating other fields
    unsafe { core::ptr::addr_of!((*IRQ_STATS.load(Ordering::Relaxed)).count).read_volatile() }
}

fn irq_start(period_ticks: u32) {
    if IRQ_STATS.load(Ordering::Relaxed).is_null() {
        let stats = Box::new(IrqStats {
            count: 0,
            min: 0,
            max: 0,
            sum: 0,
            body_max: 0,
            body_sum: 0,
            foreign: 0,
            hist: [0; BINS],
        });
        IRQ_STATS.store(Box::leak(stats), Ordering::Relaxed);
    }
    // safety: no test is active, so the handler does not touch the statistics
    let stats = unsafe { &mut *IRQ_STATS.load(Ordering::Relaxed) };
    stats.count = 0;
    stats.min = u32::MAX;
    stats.max = 0;
    stats.sum = 0;
    stats.body_max = 0;
    stats.body_sum = 0;
    stats.foreign = 0;
    stats.hist.fill(0);

    let mut timer = timer();
    timer.wfo(utra::timer0::EN_EN, 0);
    timer.wfo(utra::timer0::EV_ENABLE_ZERO, 0);
    timer.wfo(utra::timer0::EV_PENDING_ZERO, 1);
    timer.wfo(utra::timer0::LOAD_LOAD, period_ticks - 1);
    timer.wfo(utra::timer0::RELOAD_RELOAD, period_ticks - 1);
    IRQ_RELOAD.store(period_ticks - 1, Ordering::Relaxed);
    timer.wfo(utra::timer0::EN_EN, 1);
}

fn irq_enable() {
    IRQ_ACTIVE.store(true, Ordering::Relaxed);
    timer().wfo(utra::timer0::EV_PENDING_ZERO, 1);
    timer().wfo(utra::timer0::EV_ENABLE_ZERO, 1);
    crate::platform::irq::enable_irq(utra::timer0::TIMER0_IRQ);
}

fn irq_stop() {
    timer().wfo(utra::timer0::EV_ENABLE_ZERO, 0);
    mim::write(mim::read() & !(1 << utra::timer0::TIMER0_IRQ));
    IRQ_ACTIVE.store(false, Ordering::Relaxed);
    timer().wfo(utra::timer0::EV_PENDING_ZERO, 1);
}

/// Smallest latency that at least `permille` of 1000 interrupts stayed below.
fn percentile(stats: &IrqStats, permille: u64) -> u32 {
    let wanted = (stats.count as u64 * permille).div_ceil(1000);
    let mut seen = 0u64;
    for (bin, &n) in stats.hist.iter().enumerate() {
        seen += n as u64;
        if seen >= wanted {
            return ((bin as u32) + 1) << BIN_SHIFT;
        }
    }
    u32::MAX
}

fn irq_report(rate_hz: u32, load: &str, period_ticks: u32) {
    // safety: the test has stopped
    let stats = unsafe { &*IRQ_STATS.load(Ordering::Relaxed) };
    let count = stats.count.max(1) as u64;
    crate::println!(
        "IOBENCH irq rate_hz={} load={} period_ticks={} count={} lat_min={} lat_mean={} lat_p50={} lat_p99={} \
         lat_p999={} lat_max={} body_mean={} body_max={} foreign={} over_range={}",
        rate_hz,
        load,
        period_ticks,
        stats.count,
        stats.min,
        stats.sum / count,
        percentile(stats, 500),
        percentile(stats, 990),
        percentile(stats, 999),
        stats.max,
        stats.body_sum / count,
        stats.body_max,
        stats.foreign,
        stats.hist[BINS - 1]
    );
    settle();
}

struct Spin {
    iterations: u64,
    elapsed: u64,
    gaps: u32,
    gap_max: u32,
}

/// The idle workload: reads the timer in a loop and adds up how far it moved.
/// Ends after `iterations` rounds or once `interrupts` were counted.
#[inline(never)]
fn spin(period_ticks: u32, iterations: u64, interrupts: u32) -> Spin {
    let mut result = Spin { iterations: 0, elapsed: 0, gaps: 0, gap_max: 0 };
    let mut previous = timer_value();
    while result.iterations < iterations && irq_count() < interrupts {
        let value = timer_value();
        let step = if value <= previous { previous - value } else { previous + period_ticks - value };
        previous = value;
        result.elapsed += step as u64;
        result.iterations += 1;
        if step > GAP_THRESHOLD {
            result.gaps += 1;
            result.gap_max = result.gap_max.max(step);
        }
    }
    result
}

static LOAD_CLOCK: AtomicU32 = AtomicU32::new(0);

/// Clock for the blob that serves as load; TIMER0 is busy making interrupts.
extern "C" fn load_ticks() -> u32 { LOAD_CLOCK.fetch_add(1000, Ordering::Relaxed) }

fn irq_test(rate_hz: u32) {
    let period_ticks = TICKS_PER_SECOND / rate_hz;

    // Idle: first the loop's own pace with the interrupt off, then with it on.
    irq_start(period_ticks);
    let quiet = spin(period_ticks, 1 << 20, u32::MAX);
    irq_enable();
    // Twice the time that the wanted number of interrupts takes, as a limit.
    let limit = 2 * INTERRUPTS_PER_RUN as u64 * period_ticks as u64 * quiet.iterations / quiet.elapsed.max(1);
    let busy = spin(period_ticks, limit, INTERRUPTS_PER_RUN);
    irq_stop();
    take_timer();
    irq_report(rate_hz, "idle", period_ticks);
    let own_time = busy.iterations * quiet.elapsed / quiet.iterations.max(1);
    crate::println!(
        "IOBENCH irq_cost rate_hz={} interrupts={} stolen_ticks={} loop_iterations={} loop_ticks={} gaps={} \
         gap_max={} quiet_gaps={} quiet_gap_max={}",
        rate_hz,
        irq_count(),
        busy.elapsed.saturating_sub(own_time),
        quiet.iterations,
        quiet.elapsed,
        busy.gaps,
        busy.gap_max,
        quiet.gaps,
        quiet.gap_max
    );
    settle();

    // Load: the blob flashed in the kernel region (ArduPilot's EKF3), repeated
    // until enough interrupts have been taken.
    irq_start(period_ticks);
    irq_enable();
    let mut runs = 0;
    let mut exit_code = None;
    while irq_count() < INTERRUPTS_PER_RUN && runs < 8 {
        exit_code = run_external_as_load(load_ticks);
        if exit_code.is_none() {
            break;
        }
        runs += 1;
    }
    irq_stop();
    take_timer();
    match exit_code {
        Some(code) => {
            irq_report(rate_hz, "ekf3", period_ticks);
            crate::println!("IOBENCH irq_load rate_hz={} blob_runs={} last_exit_code={}", rate_hz, runs, code);
        }
        None => crate::println!("IOBENCH irq_load rate_hz={} error=no_blob_at_0x600a0000", rate_hz),
    }
    settle();
}

// ----------------------------------------------------------------------- BIO

/// BIO pins 1..4 are PB1..PB4 on the Dabao header: motors 0..3.
const MOTOR_PINS: u32 = 0b1_1110;
const BIO_CLOCK_HZ: u32 = crate::platform::SYSTEM_CLOCK_FREQUENCY;
/// Quanta per DShot bit: high for 3 (a zero) or 6 (a one) of them.
const QUANTA_PER_BIT: u32 = 8;
const FIFO_TIMEOUT_TICKS: u32 = TICKS_PER_SECOND / 20;
const CLOCK_MASK: u32 = 0x3fff_ffff;

/// The four BIO cores' registers and the instruction memories of cores 0 and 1.
pub(crate) struct Bio {
    pub(crate) bio: CSR<u32>,
}

/// Assembles a BIO program into this image; `$name()` returns its bytes.
macro_rules! bio_code {
    ($name:ident, $start:ident, $end:ident, $($line:expr),*) => {
        pub(crate) fn $name() -> &'static [u8] {
            extern "C" {
                static $start: u8;
                static $end: u8;
            }
            // safety: both labels are defined below, around the program
            unsafe {
                let start = core::ptr::addr_of!($start);
                let end = core::ptr::addr_of!($end);
                core::slice::from_raw_parts(start, end as usize - start as usize)
            }
        }
        core::arch::global_asm!(
            // data for this image: only a BIO core ever executes it
            concat!(".pushsection .rodata.", stringify!($name), ", \"a\""),
            ".p2align 2",
            concat!(".globl ", stringify!($start)),
            concat!(stringify!($start), ":"),
            $($line),*,
            ".p2align 2",
            concat!(".globl ", stringify!($end)),
            concat!(stringify!($end), ":"),
            ".popsection",
        );
    };
}

// ap_hal_baochip/host/halio.rs assembles its own DShot kernel with this.
pub(crate) use bio_code;

// DShot for four motors on BIO pins 1..4, all four frames at once.
//
// FIFO0 in: four 16-bit DShot packets, motor 0 first.
// FIFO1 out: the core's clock counter when the frame starts and when it ends.
//
// One bit takes 8 quanta: all pins go high, pins sending a 0 go low after 3
// quanta, all pins go low after 6.
#[rustfmt::skip]
bio_code!(dshot_kernel, IOBENCH_DSHOT_START, IOBENCH_DSHOT_END,
    "li x4, 0x1e",
    "mv x26, x4",        // this core drives only the motor pins
    "mv x24, x4",        // as outputs
    "mv x23, x0",        // low
"20:",
    "mv x5, x16",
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

// Edge recorder.
//
// FIFO2 in: a pin mask, then the number of changes to record (at most 256).
//   With a count of 0 it answers with its clock counter alone.
// FIFO3 out: for every change of the masked pins, the core's clock counter
//   and the new state of the masked pins.
#[rustfmt::skip]
bio_code!(sampler_kernel, IOBENCH_SAMPLER_START, IOBENCH_SAMPLER_END,
    "mv x26, x0",        // this core drives nothing
"10:",
    "mv x4, x18",
    "mv x11, x18",
    "li x9, 0x800",
    "beq x11, x0, 40f",
    "mv x13, x21",
    "and x13, x13, x4",
"20:",
    "mv x12, x21",
    "and x12, x12, x4",
    "beq x12, x13, 20b",
    "mv x14, x31",
    "mv x13, x12",
    "sw x14, 0(x9)",
    "sw x12, 4(x9)",
    "addi x9, x9, 8",
    "addi x11, x11, -1",
    "bne x11, x0, 20b",
    "li x10, 0x800",
"30:",
    "lw x14, 0(x10)",
    "mv x19, x14",
    "lw x14, 4(x10)",
    "mv x19, x14",
    "addi x10, x10, 8",
    "bne x10, x9, 30b",
    "j 10b",
"40:",
    "mv x19, x31",
    "j 10b"
);

/// Loads both kernels and starts them with the given quantum divider on the
/// DShot core. Restarting is also how a recorder that waits for edges that
/// never come is recovered.
fn bio_start(bio: &mut Bio, dshot_qdiv: u32) {
    bio.bio.wo(utra::bio_bdma::SFR_CTRL, 0);
    bio.bio.wfo(utra::bio_bdma::SFR_FIFO_CLR_SFR_FIFO_CLR, 0xf);
    let loaded = bio_load(utralib::HW_BIO_IMEM0_MEM, dshot_kernel())
        && bio_load(utralib::HW_BIO_IMEM1_MEM, sampler_kernel());
    if !loaded {
        crate::println!("IOBENCH bio error=program_readback_differs");
    }
    bio.bio.wo(utra::bio_bdma::SFR_QDIV0, dshot_qdiv);
    bio.bio.wo(utra::bio_bdma::SFR_QDIV1, 0);
    // enable, restart and clock-divider restart of cores 0 and 1
    bio.bio.wo(utra::bio_bdma::SFR_CTRL, 0x333);
    let start = host_ticks();
    while bio.bio.r(utra::bio_bdma::SFR_CTRL) & 0xff0 != 0 {
        if host_ticks().wrapping_sub(start) > FIFO_TIMEOUT_TICKS {
            crate::println!("IOBENCH bio error=cores_did_not_start ctrl=0x{:x}", bio.bio.r(utra::bio_bdma::SFR_CTRL));
            break;
        }
    }
}

/// Writes a program to the start of a core's instruction memory and reads it back.
pub(crate) fn bio_load(memory: usize, program: &[u8]) -> bool {
    let memory = memory as *mut u32;
    let mut same = true;
    for (i, chunk) in program.chunks(4).enumerate() {
        let mut bytes = [0u8; 4];
        bytes[..chunk.len()].copy_from_slice(chunk);
        let word = u32::from_le_bytes(bytes);
        // safety: the program is far shorter than the 4 KiB of instruction memory
        unsafe {
            memory.add(i).write_volatile(word);
            same &= memory.add(i).read_volatile() == word;
        }
    }
    same
}

pub(crate) fn fifo_level(bio: &Bio, fifo: u32) -> u32 {
    (bio.bio.r(utra::bio_bdma::SFR_FLEVEL) >> (4 * fifo)) & 0xf
}

fn fifo_read(bio: &Bio, fifo: u32) -> Option<u32> {
    let start = host_ticks();
    while fifo_level(bio, fifo) == 0 {
        if host_ticks().wrapping_sub(start) > FIFO_TIMEOUT_TICKS {
            return None;
        }
    }
    Some(match fifo {
        1 => bio.bio.r(utra::bio_bdma::SFR_RXF1),
        2 => bio.bio.r(utra::bio_bdma::SFR_RXF2),
        3 => bio.bio.r(utra::bio_bdma::SFR_RXF3),
        _ => bio.bio.r(utra::bio_bdma::SFR_RXF0),
    })
}

/// Asks the recorder for `count` changes of the pins in `mask`.
fn recorder_arm(bio: &mut Bio, mask: u32, count: u32) {
    bio.bio.wo(utra::bio_bdma::SFR_TXF2, mask);
    bio.bio.wo(utra::bio_bdma::SFR_TXF2, count);
    // long enough for the recorder to have read the pins' present state
    wait_ticks(TICKS_PER_SECOND / 10_000);
}

/// Reads the recorded changes: clock counters into `clocks`, pin states into
/// `states`. Returns how many arrived before the recorder went silent.
fn recorder_read(bio: &Bio, clocks: &mut [u32], states: &mut [u32]) -> usize {
    for i in 0..clocks.len() {
        let (Some(clock), Some(state)) = (fifo_read(bio, 3), fifo_read(bio, 3)) else {
            return i;
        };
        clocks[i] = clock & CLOCK_MASK;
        states[i] = state;
    }
    clocks.len()
}

fn bio_clock_check(bio: &mut Bio) {
    let mut reading = [(0u32, 0u32); 2];
    for slot in reading.iter_mut() {
        bio.bio.wo(utra::bio_bdma::SFR_TXF2, 0);
        bio.bio.wo(utra::bio_bdma::SFR_TXF2, 0);
        let Some(clock) = fifo_read(bio, 3) else {
            crate::println!("IOBENCH bio_clock error=recorder_silent");
            return;
        };
        *slot = (clock & CLOCK_MASK, host_ticks());
        wait_ticks(TICKS_PER_SECOND / 10);
    }
    crate::println!(
        "IOBENCH bio_clock clocks={} ticks={} assumed_hz={}",
        reading[1].0.wrapping_sub(reading[0].0) & CLOCK_MASK,
        reading[1].1.wrapping_sub(reading[0].1),
        BIO_CLOCK_HZ
    );
    settle();
}

fn dshot_packet(throttle: u32) -> u32 {
    let value = (throttle & 0x7ff) << 1;
    let crc = (value ^ (value >> 4) ^ (value >> 8)) & 0xf;
    (value << 4) | crc
}

fn dshot_send(bio: &mut Bio, throttles: [u32; 4]) {
    for throttle in throttles {
        bio.bio.wo(utra::bio_bdma::SFR_TXF0, dshot_packet(throttle));
    }
}

/// Start and end tokens of one frame: its length in BIO clock cycles.
fn dshot_frame_clocks(bio: &Bio) -> Option<u32> {
    let start = fifo_read(bio, 1)?;
    let end = fifo_read(bio, 1)?;
    Some(end.wrapping_sub(start) & CLOCK_MASK)
}

/// One frame per motor pin, with the recorder watching that pin.
fn dshot_waveform(bio: &mut Bio, rate_kbit: u32, qdiv: u32) {
    const EDGES: usize = 32;
    let throttles = [48, 1047, 2047, 0x555];
    for motor in 0..4 {
        let mut clocks = [0u32; EDGES];
        let mut states = [0u32; EDGES];
        recorder_arm(bio, 1 << (motor + 1), EDGES as u32);
        dshot_send(bio, throttles);
        let seen = recorder_read(bio, &mut clocks, &mut states);
        let frame = dshot_frame_clocks(bio).unwrap_or(0);
        crate::print!(
            "IOBENCH dshot_wave rate_kbit={} motor={} packet=0x{:04x} frame_clocks={} edges_seen={} edges=",
            rate_kbit,
            motor,
            dshot_packet(throttles[motor]),
            frame,
            seen
        );
        for i in 0..seen {
            let level = if states[i] != 0 { 'h' } else { 'l' };
            crate::print!("{}{},", clocks[i].wrapping_sub(clocks[0]) & CLOCK_MASK, level);
        }
        crate::println!("");
        settle();
        if seen != EDGES {
            bio_start(bio, qdiv);
        }
    }
}

/// One second of frames at the loop rate of a flight controller.
fn dshot_loop(bio: &mut Bio, rate_kbit: u32, loop_hz: u32) {
    let period = TICKS_PER_SECOND / loop_hz;
    let (mut cpu_min, mut cpu_max, mut cpu_sum) = (u32::MAX, 0u32, 0u64);
    let (mut frame_min, mut frame_max) = (u32::MAX, 0u32);
    let mut missing = 0;
    let mut deadline = host_ticks().wrapping_add(period);
    for i in 0..loop_hz {
        while (host_ticks().wrapping_sub(deadline) as i32) < 0 {}
        let start = host_ticks();
        if i > 0 {
            // tokens of the previous frame; it ended long ago
            if fifo_level(bio, 1) >= 2 {
                let begin = bio.bio.r(utra::bio_bdma::SFR_RXF1);
                let end = bio.bio.r(utra::bio_bdma::SFR_RXF1);
                let clocks = end.wrapping_sub(begin) & CLOCK_MASK;
                frame_min = frame_min.min(clocks);
                frame_max = frame_max.max(clocks);
            } else {
                missing += 1;
            }
        }
        dshot_send(bio, [48 + i, 500 + i, 1000 + i, 2047 - i]);
        let cost = host_ticks().wrapping_sub(start);
        cpu_min = cpu_min.min(cost);
        cpu_max = cpu_max.max(cost);
        cpu_sum += cost as u64;
        deadline = deadline.wrapping_add(period);
    }
    if dshot_frame_clocks(bio).is_none() {
        missing += 1;
    }
    crate::println!(
        "IOBENCH dshot_loop rate_kbit={} loop_hz={} frames={} cpu_min={} cpu_mean={} cpu_max={} \
         frame_clocks_min={} frame_clocks_max={} missing={}",
        rate_kbit,
        loop_hz,
        loop_hz,
        cpu_min,
        cpu_sum / loop_hz as u64,
        cpu_max,
        frame_min,
        frame_max,
        missing
    );
    settle();
}

fn dshot_test(bio: &mut Bio) {
    for rate_kbit in [600u32, 300] {
        // quantum clock = bit rate * 8, as a divider with 8 fractional bits
        let divider = (BIO_CLOCK_HZ as u64 * 256 / (rate_kbit as u64 * 1000 * QUANTA_PER_BIT as u64)) as u32;
        let qdiv = (divider >> 8) << 16 | (divider & 0xff) << 8;
        bio_start(bio, qdiv);
        crate::println!("IOBENCH dshot rate_kbit={} divider_x256={} qdiv=0x{:08x}", rate_kbit, divider, qdiv);
        if rate_kbit == 600 {
            bio_clock_check(bio);
        }
        dshot_waveform(bio, rate_kbit, qdiv);
        for loop_hz in [400, 1000] {
            dshot_loop(bio, rate_kbit, loop_hz);
        }
    }
}

// ----------------------------------------------------------------------- SPI

const SPI_BUFFER_BYTES: usize = 1024;
const SPI_TIMEOUT_TICKS: u32 = TICKS_PER_SECOND / 20;
const SPI_REPEATS: u32 = 200;
/// Transfer lengths: a register pair, 1 + 14 bytes of sensor data, and a FIFO
/// read of 1, 8 and 16 packets of 16 bytes after the address byte.
const SPI_LENGTHS: [usize; 5] = [3, 15, 17, 129, 257];

fn spi_busy(spim: &Spim) -> bool {
    spim.udma_busy(Bank::Tx) || spim.udma_busy(Bank::Rx) || spim.udma_busy(Bank::Custom)
}

fn spi_wait(spim: &Spim) -> bool {
    let start = host_ticks();
    while spi_busy(spim) {
        if host_ticks().wrapping_sub(start) > SPI_TIMEOUT_TICKS {
            return false;
        }
    }
    true
}

/// One full-duplex transfer with chip select; false when it does not finish.
fn spi_transfer(spim: &mut Spim, tx: &[u8], rx: &mut [u8]) -> Option<(u32, u32, u32)> {
    let start = host_ticks();
    if spim.txrx_data_async(tx, true, false).is_err() {
        return None;
    }
    let queued = host_ticks();
    if !spi_wait(spim) {
        return None;
    }
    let done = host_ticks();
    let received = spim.txrx_await(false).ok()?;
    rx[..tx.len()].copy_from_slice(received);
    let copied = host_ticks();
    Some((queued.wrapping_sub(start), done.wrapping_sub(start), copied.wrapping_sub(done)))
}

/// Chip-select low time and the clock edges of one transfer, as the GPIO input
/// register shows them. Interrupts are off, so every poll takes the same time
/// and positions are counted in polls. One poll is about as long as half a
/// clock period at the slowest divider, so clock edges are only counted there.
fn spi_wire_check(iox: &Iox, spim: &mut Spim, divider: u32, length: usize) {
    const CLOCK: u16 = 1 << 0;
    const SELECT: u16 = 1 << 3;
    const MAX_POLLS: u32 = 200_000;
    let tx = [0x80u8; 16];
    let mut previous = SELECT | CLOCK;
    let (mut select_fall, mut select_rise) = (0u32, 0u32);
    let (mut clock_edges, mut last_edge, mut step_min, mut step_max) = (0u32, 0u32, u32::MAX, 0u32);
    let mut polls = 0u32;

    // safety: interrupts are enabled again right after the loop, which is bounded
    unsafe { riscv::register::mstatus::clear_mie() };
    let queued = spim.txrx_data_async(&tx[..length], true, false).is_ok();
    let start = host_ticks();
    while queued && select_rise == 0 && polls < MAX_POLLS {
        let pins = iox.get_gpio_bank(IoxPort::PC);
        polls += 1;
        let changed = pins ^ previous;
        previous = pins;
        if changed & SELECT != 0 {
            if pins & SELECT == 0 {
                select_fall = polls;
            } else {
                select_rise = polls;
            }
        }
        if changed & CLOCK != 0 {
            if clock_edges > 0 {
                step_min = step_min.min(polls - last_edge);
                step_max = step_max.max(polls - last_edge);
            }
            clock_edges += 1;
            last_edge = polls;
        }
    }
    let poll_ticks = host_ticks().wrapping_sub(start);
    // safety: restores the state from before the loop
    unsafe { riscv::register::mstatus::set_mie() };

    let finished = queued && spi_wait(spim) && spim.txrx_await(false).is_ok();
    crate::println!(
        "IOBENCH spi_wire divider={} bytes={} finished={} polls={} poll_ticks={} select_low_polls={} \
         clock_edges_wanted={} clock_edges={} step_min_polls={} step_max_polls={}",
        divider,
        length,
        finished,
        polls,
        poll_ticks,
        select_rise.saturating_sub(select_fall),
        16 * length,
        clock_edges,
        step_min,
        step_max
    );
    settle();
}

fn spi_abort(spim: &Spim) {
    spim.udma_reset(Bank::Rx);
    spim.udma_reset(Bank::Tx);
    spim.udma_reset(Bank::Custom);
    for bank in [Bank::Rx, Bank::Tx, Bank::Custom] {
        // safety: registers of this SPI controller's DMA channel: address, then configuration
        unsafe {
            let registers = spim.csr().base().add(bank as usize);
            registers.write_volatile(0);
            registers.add(2).write_volatile(0);
        }
    }
}

fn spi_test() {
    let iox = Iox::new(utra::iox::HW_IOX_BASE as *mut u32);
    let output = |pin: u8| {
        iox.setup_pin(
            IoxPort::PC,
            pin,
            Some(IoxDir::Output),
            Some(IoxFunction::AF2),
            None,
            None,
            Some(IoxEnable::Enable),
            Some(IoxDriveStrength::Drive4mA),
        )
    };
    output(0);
    output(1);
    output(3);
    // MISO: nothing drives it, so the pull-up gives it a level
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
    GlobalConfig::new().clock_on(PeriphId::from(SpimChannel::Channel2));
    crate::println!("IOBENCH spi perclk_hz={}", PERCLK.load(Ordering::Relaxed));
    settle();

    let tx = [0x80u8; 260];
    let mut rx = [0u8; 260];
    for divider in [32u32, 16, 8, 4, 3, 2, 1, 0] {
        // safety: the UDMA clock is on and the page is the one the board reserves for SPI
        let mut spim = unsafe {
            Spim::new_with_ifram(
                SpimChannel::Channel2,
                1,
                divider,
                // mode 3, as ArduPilot uses for the ICM-426xx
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
        if !spi_wait(&spim) {
            crate::println!("IOBENCH spi_time divider={} error=configuration_never_finished", divider);
            spi_abort(&spim);
            break;
        }
        let mut failed = false;
        for length in SPI_LENGTHS {
            let (mut queue_sum, mut queue_max) = (0u64, 0u32);
            let (mut total_sum, mut total_min, mut total_max) = (0u64, u32::MAX, 0u32);
            let mut copy_sum = 0u64;
            for _ in 0..SPI_REPEATS {
                let Some((queued, total, copied)) = spi_transfer(&mut spim, &tx[..length], &mut rx) else {
                    failed = true;
                    break;
                };
                queue_sum += queued as u64;
                queue_max = queue_max.max(queued);
                total_sum += total as u64;
                total_min = total_min.min(total);
                total_max = total_max.max(total);
                copy_sum += copied as u64;
            }
            if failed {
                crate::println!("IOBENCH spi_time divider={} bytes={} error=transfer_never_finished", divider, length);
                spi_abort(&spim);
                break;
            }
            let n = SPI_REPEATS as u64;
            crate::println!(
                "IOBENCH spi_time divider={} bytes={} repeats={} queue_mean={} queue_max={} total_min={} \
                 total_mean={} total_max={} copy_mean={} last_rx=0x{:02x}",
                divider,
                length,
                SPI_REPEATS,
                queue_sum / n,
                queue_max,
                total_min,
                total_sum / n,
                total_max,
                copy_sum / n,
                rx[length - 1]
            );
            settle();
        }
        if failed {
            break;
        }
        spi_wire_check(&iox, &mut spim, divider, 15);
    }

    for pin in 0..4 {
        iox.setup_pin(IoxPort::PC, pin, Some(IoxDir::Input), Some(IoxFunction::Gpio), None, None, None, None);
    }
}

// ------------------------------------------------------------------- command

fn bio_setup() -> Bio {
    let iox = Iox::new(utra::iox::HW_IOX_BASE as *mut u32);
    let mut bio = Bio { bio: CSR::new(utra::bio_bdma::HW_BIO_BDMA_BASE as *mut u32) };
    bio.bio.wo(utra::bio_bdma::SFR_CTRL, 0);
    // as xous-bio-bdma's init(): clocking mode 3, no external clocks
    bio.bio.wfo(utra::bio_bdma::SFR_CONFIG_CLOCKING_MODE, 3);
    bio.bio.wo(utra::bio_bdma::SFR_EXTCLOCK, 0);
    iox.set_ports_from_bio_bitmask(MOTOR_PINS, IoConfigMode::Overwrite);
    bio_start(&mut bio, 0);
    bio
}

fn bio_release(bio: &mut Bio) {
    bio.bio.wo(utra::bio_bdma::SFR_CTRL, 0);
    let iox = Iox::new(utra::iox::HW_IOX_BASE as *mut u32);
    iox.set_ports_from_bio_bitmask(0, IoConfigMode::Overwrite);
}

/// `iobench` runs everything; `iobench irq|dshot|spi` runs one part.
pub fn command(args: &[alloc::string::String]) {
    let what = args.first().map(|s| s.as_str()).unwrap_or("all");
    if !["all", "irq", "dshot", "spi"].contains(&what) {
        crate::println!("usage: iobench [all|irq|dshot|spi]");
        return;
    }
    crate::println!(
        "FCBENCH start unit=timer0_ticks configured_fclk_hz={} configured_cpu_hz={}",
        crate::platform::SYSTEM_CLOCK_FREQUENCY,
        TICKS_PER_SECOND
    );
    flush();
    take_timer();
    calibrate();
    if what == "all" || what == "dshot" {
        let mut bio = bio_setup();
        dshot_test(&mut bio);
        bio_release(&mut bio);
    }
    if what == "all" || what == "spi" {
        spi_test();
    }
    if what == "all" || what == "irq" {
        for rate_hz in [1000, 8000] {
            irq_test(rate_hz);
        }
    }
    take_timer();
    calibrate();
    crate::platform::setup_timer();
    crate::println!("FCBENCH done");
    flush();
}
