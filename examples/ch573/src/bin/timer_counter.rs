//! Check TMR0-TMR3 against the V3A SysTick. Both count Fsys, independently of the RTC rate.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::delay::Delay;
use hal::timer::low_level::Timer;
use hal::timer::{Events, PeriodTicks, MAX_PERIOD};
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let p = hal::init(Default::default());
    let ok = [
        check_counter(p.TMR0, "TMR0"),
        check_counter(p.TMR1, "TMR1"),
        check_counter(p.TMR2, "TMR2"),
        check_counter(p.TMR3, "TMR3"),
    ];
    if ok.iter().all(|&pass| pass) {
        info!("SELFTEST PASS: 4/4 counters");
    } else {
        error!("SELFTEST FAIL: timer counter");
    }
    loop {
        core::hint::spin_loop();
    }
}

fn check_counter<T: hal::timer::Instance>(peri: hal::Peri<'_, T>, name: &str) -> bool {
    let mut timer = Timer::new(peri);
    timer.configure_counter(PeriodTicks::new(MAX_PERIOD).unwrap());
    timer.start();

    // No alarms are scheduled here. Bracket the timer reads to account for MMIO latency.
    let systick = || hal::pac::SYSTICK.cntl().read().cntl();
    let before = systick();
    let start = timer.count();
    let inner = systick();
    Delay.delay_ms(100);
    let min = inner.wrapping_sub(systick());
    let ticks = timer.count().wrapping_sub(start);
    let max = before.wrapping_sub(systick());
    let rate_ok = min > 0 && (min..=max).contains(&ticks);

    let sysclk = hal::rcc::clocks().sysclk.0;
    timer.configure_counter(PeriodTicks::from_hz(sysclk, 1000).unwrap());
    timer.start();
    Delay.delay_ms(10);
    let cycle_ok = timer.events().contains(Events::CYCLE_END);
    info!(
        "{}: {} ticks, SysTick {}..={}, cycle end {}",
        name, ticks, min, max, cycle_ok
    );
    rate_ok && cycle_ok
}
