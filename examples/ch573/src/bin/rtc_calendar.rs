//! Set the CH573 real-time clock and read it back.
//!
//! Nothing is wired. The RTC layout is the one the CH585 uses: a day count plus
//! a 32 kHz count within the day, kept across a software reset. The calendar is
//! written, read four times one second apart, and an alarm plus the interval
//! timer are checked for their flags.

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
        error!("set_datetime rejected the value");
    }

    info!("RTC calendar");
    let mut last_second = start.second;
    let mut advanced = 0;
    for _ in 0..4 {
        let now = rtc.datetime();
        info!(
            "{}-{}-{} {}:{}:{}",
            now.year, now.month, now.day, now.hour, now.minute, now.second
        );
        if now.second != last_second {
            advanced += 1;
            last_second = now.second;
        }
        delay.delay_ms(1000);
    }

    rtc.clear_trigger();
    rtc.set_alarm_in(32_768);
    rtc.start_timer(Period::S1);
    delay.delay_ms(1100);
    let alarm = rtc.trigger_pending();
    let timer = rtc.timer_pending();
    info!("alarm {} interval timer {}", alarm, timer);

    let seconds_ok = advanced >= 3;
    if seconds_ok && alarm && timer {
        info!("SELFTEST PASS: calendar advanced {}, alarm and timer raised", advanced);
    } else {
        error!(
            "SELFTEST FAIL: calendar advanced {}, alarm {}, timer {}",
            advanced, alarm, timer
        );
    }

    loop {
        core::hint::spin_loop();
    }
}
