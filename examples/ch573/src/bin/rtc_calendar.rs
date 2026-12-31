//! Check the calendar, alarm and interval timer after writing a known date.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::delay::Delay;
use hal::rtc::{DateTime, Period, Rtc};
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let p = hal::init(hal::rcc::Config::default().into());

    let mut rtc = Rtc::new(p.RTC);
    let mut delay = Delay;

    let start = DateTime {
        year: 2026,
        month: 11,
        day: 15,
        hour: 12,
        minute: 0,
        second: 0,
    };
    if rtc.set_datetime(start).is_err() {
        error!("SELFTEST FAIL: set_datetime rejected the value");
        loop {
            core::hint::spin_loop();
        }
    }

    info!("RTC calendar");
    let mut calendar_ok = true;
    for elapsed in 0..4 {
        let now = rtc.datetime();
        info!(
            "{}-{}-{} {}:{}:{}",
            now.year, now.month, now.day, now.hour, now.minute, now.second
        );
        let base = DateTime { second: 0, ..now };
        calendar_ok &= base == start && (elapsed..=elapsed + 1).contains(&now.second);
        delay.delay_ms(1000);
    }

    rtc.stop_timer();
    rtc.clear_timer();
    rtc.clear_trigger();
    rtc.set_alarm_in(32_768);
    rtc.start_timer(Period::S1);
    delay.delay_ms(1100);
    let alarm = rtc.trigger_pending();
    let timer = rtc.timer_pending();
    info!("alarm {} interval timer {}", alarm, timer);

    if calendar_ok && alarm && timer {
        info!("SELFTEST PASS: calendar, alarm and timer");
    } else {
        error!(
            "SELFTEST FAIL: calendar {}, alarm {}, timer {}",
            calendar_ok, alarm, timer
        );
    }

    loop {
        core::hint::spin_loop();
    }
}
