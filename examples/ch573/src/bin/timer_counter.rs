//! CH573 timer counters: all four instances have the timer-local DMA block.
//!
//! Nothing is wired. Each timer counts at `Fsys` with a period above the
//! measurement window; the 32 kHz RTC measures the same interval, so the
//! observed tick rate proves the `Fsys` ratio independently of the busy-wait
//! delay. A 1 kHz period then has to raise `CYCLE_END`.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::delay::Delay;
use hal::rtc::Rtc;
use hal::timer::low_level::Timer;
use hal::timer::{Events, PeriodTicks, MAX_PERIOD};
use panic_halt as _;
use qingke_rt::entry;

const MEASURE_MS: u32 = 100;
/// Accepted error between the `Fsys` tick count and the RTC-measured interval.
const TOLERANCE_PCT: u64 = 5;

#[entry]
fn main() -> ! {
    let p = hal::init(hal::rcc::Config::default().into());
    let mut rtc = Rtc::new(p.RTC);
    let mut delay = Delay;
    rtc.stop_timer();
    rtc.clear_timer();
    rtc.clear_trigger();

    let sysclk = hal::rcc::clocks().sysclk.0;
    info!("timer counter: Fsys {} Hz", sysclk);

    let mut ok = 0;
    ok += check_counter(&rtc, &mut delay, p.TMR0, "TMR0", sysclk);
    ok += check_counter(&rtc, &mut delay, p.TMR1, "TMR1", sysclk);
    ok += check_counter(&rtc, &mut delay, p.TMR2, "TMR2", sysclk);
    ok += check_counter(&rtc, &mut delay, p.TMR3, "TMR3", sysclk);

    if ok == 4 {
        info!("SELFTEST PASS: 4/4 counters");
    } else {
        error!("SELFTEST FAIL: {}/4 counters", ok);
    }

    loop {
        core::hint::spin_loop();
    }
}

/// Count for `MEASURE_MS` and compare the tick rate with the RTC interval.
fn check_counter<T: hal::timer::Instance>(
    rtc: &Rtc<'_, hal::peripherals::RTC>,
    delay: &mut Delay,
    peri: hal::Peri<'_, T>,
    name: &str,
    sysclk: u32,
) -> u32 {
    let period = PeriodTicks::new(MAX_PERIOD).unwrap();
    let khz = PeriodTicks::from_hz(sysclk, 1000).unwrap();
    let mut timer = Timer::new(peri);

    timer.configure_counter(period);
    timer.start();
    let start_rtc = rtc.cycle_count();
    let start = timer.count();
    delay.delay_ms(MEASURE_MS);
    let ticks = timer.count().wrapping_sub(start);
    let rtc_ticks = rtc.cycle_count().wrapping_sub(start_rtc);
    let expected = (rtc_ticks as u64 * sysclk as u64 / 32_768) as u32;
    let rate_ok = expected > 0
        && ticks.abs_diff(expected) as u64 * 100 <= expected as u64 * TOLERANCE_PCT;

    timer.configure_counter(khz);
    timer.start();
    delay.delay_ms(10);
    let cycle_ok = timer.events().contains(Events::CYCLE_END);
    timer.acknowledge(Events::ALL);

    if rate_ok && cycle_ok {
        info!(
            "{}: {} ticks in {} RTC ticks (expected {}), cycle end",
            name, ticks, rtc_ticks, expected
        );
        1
    } else {
        error!(
            "{}: {} ticks, expected {}, cycle end {}",
            name,
            ticks,
            expected,
            if cycle_ok { "raised" } else { "missing" }
        );
        0
    }
}
