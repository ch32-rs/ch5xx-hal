//! CH573 bring-up: clock tree, SysTick rate, and the RTC as an independent
//! timebase.
//!
//! Nothing is wired. The example reads the latched reset cause, decodes
//! `SYS.CLK_CFG`, and compares three views of `Fsys`: the nominal value from
//! [`rcc::clocks`], the SysTick rate the HAL measured against the RTC, and a
//! one-second [`Delay`] checked against the RTC directly.
//!
//! CH573's SysTick is the V3A core timer: a 64-bit down-counter that is
//! loaded once with `STRELOAD`. The raw reads below prove the direction and
//! that the counter runs; `delay_us` converts through the same counter.
//!
//! Run without a time driver so [`Delay`] polls the raw counter:
//!
//! ```console
//! cargo run --release --bin bringup --no-default-features
//! ```
//!
//! With a time driver the clock switch is skipped: the driver's timebase is
//! built from `Fsys` at `init` and a later change would invalidate it.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::delay::Delay;
use hal::rcc;
use hal::rtc::Rtc;
use hal::watchdog::{ResetCause, reset_cause};
use panic_halt as _;
use qingke_rt::entry;

/// 32 kHz counts in one second.
const ONE_SECOND: u32 = 32_768;
/// Accepted error on the RTC-referenced delay, in percent.
const TOLERANCE_PCT: u32 = 3;
/// Checks run with a time driver, and with the PLL switch added.
const CHECKS: u32 = if cfg!(feature = "time-driver-systick") { 3 } else { 4 };

#[entry]
fn main() -> ! {
    let p = hal::init(rcc::Config::default().into());
    let rtc = Rtc::new(p.RTC);
    let mut delay = Delay;

    match reset_cause() {
        ResetCause::Software => info!("reset cause: software"),
        ResetCause::PowerOn => info!("reset cause: power-on"),
        ResetCause::Watchdog => info!("reset cause: watchdog"),
        ResetCause::Pin => info!("reset cause: reset pin"),
        ResetCause::ShutdownWake => info!("reset cause: shutdown wake"),
        ResetCause::Other(flag) => info!("reset cause: other {}", flag),
    }

    let mut passed = 0;
    passed += check_clock(&rtc, &mut delay, 0, 5, "reset 6.4 MHz");

    // A down-counter: the two reads must differ and the second must be below
    // the first until the 32-bit low half wraps (about 71 s at 60 MHz).
    let first = hal::pac::SYSTICK.cntl().read().cntl();
    for _ in 0..1000 {
        core::hint::spin_loop();
    }
    let second = hal::pac::SYSTICK.cntl().read().cntl();
    let ctlr = hal::pac::SYSTICK.ctlr().read();
    if first != second && second < first && ctlr.ste() {
        passed += 1;
        info!("systick down-counter: {} -> {}, STE {}", first, second, ctlr.ste());
    } else {
        error!("systick not counting down: {} -> {}, STE {}", first, second, ctlr.ste());
    }

    // The high half only moves once the low half wraps, so it must stay put.
    let hi = hal::pac::SYSTICK.cnth().read().cnth();
    if hi == hal::pac::SYSTICK.cnth().read().cnth() && hi == u32::MAX {
        passed += 1;
        info!("systick high word: {}", hi);
    } else {
        error!("systick high word moved: {}", hi);
    }

    // The 60 MHz PLL is the fastest CH573 point. `recalibrate` re-measures the
    // counter after the switch, which is what a real application would do.
    #[cfg(not(feature = "time-driver-systick"))]
    {
        info!("switching to PLL 60 MHz");
        unsafe {
            rcc::set_config(rcc::Config::PLL_60MHZ);
            hal::delay::recalibrate();
        }
        passed += check_clock(&rtc, &mut delay, 1, 8, "PLL 60 MHz");
    }

    if passed == CHECKS {
        info!("SELFTEST PASS: {}/{} clock checks", passed, CHECKS);
    } else {
        error!("SELFTEST FAIL: {}/{} clock checks", passed, CHECKS);
    }

    loop {
        core::hint::spin_loop();
    }
}

/// Check the current tree against `mode`/`div` and measure a one-second delay
/// against the RTC.
fn check_clock(
    rtc: &Rtc<'_, hal::peripherals::RTC>,
    delay: &mut Delay,
    mode: u8,
    div: u8,
    name: &str,
) -> u32 {
    let cfg = hal::pac::SYS.clk_cfg().read();
    let nominal = rcc::clocks().sysclk.0;
    let measured = hal::delay::measured_sysclk().0;
    info!(
        "{}: CLK_CFG mode {} div {}, nominal {} Hz, measured {} Hz",
        name,
        cfg.clk_sys_mod(),
        cfg.clk_pll_div(),
        nominal,
        measured
    );
    if cfg.clk_sys_mod() != mode || cfg.clk_pll_div() != div {
        error!("{}: CLK_CFG does not hold the applied mode {} div {}", name, mode, div);
        return 0;
    }

    let start = rtc.cycle_count();
    delay.delay_ms(1000);
    let slept = rtc.cycle_count().wrapping_sub(start);
    let error = slept.abs_diff(ONE_SECOND);
    info!("{}: 1 s delay took {} RTC counts (expected ~{})", name, slept, ONE_SECOND);
    if error as u64 * 100 <= u64::from(ONE_SECOND) * u64::from(TOLERANCE_PCT) {
        1
    } else {
        error!("{}: delay is outside {}% of one second", name, TOLERANCE_PCT);
        0
    }
}
