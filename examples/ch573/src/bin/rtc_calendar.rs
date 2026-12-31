//! Check a minute rollover, alarm and interval timer against raw RTC ticks.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::rtc::{DateTime, Period, Rtc};
use panic_halt as _;
use qingke_rt::entry;

const SECOND: u32 = 32_768;

#[entry]
fn main() -> ! {
    let p = hal::init(Default::default());
    let mut rtc = Rtc::new(p.RTC);
    if check_calendar(&mut rtc) {
        info!("SELFTEST PASS: minute rollover, alarm and interval timer");
    } else {
        error!(
            "SELFTEST FAIL: RTC count {}, alarm {}, timer {}",
            rtc.cycle_count(),
            rtc.trigger_pending(),
            rtc.timer_pending()
        );
    }
    loop {
        core::hint::spin_loop();
    }
}

fn check_calendar(rtc: &mut Rtc<'_, hal::peripherals::RTC>) -> bool {
    // No Embassy alarms run here. SysTick counts down at Fsys even if the RTC stops.
    let systick = || hal::pac::SYSTICK.cntl().read().cntl();
    let hz = hal::rcc::clocks().sysclk.0;
    let first = rtc.cycle_count();
    let start = systick();
    while rtc.cycle_count() == first {
        if start.wrapping_sub(systick()) > hz / 100 {
            return false;
        }
    }

    let date = DateTime {
        year: 2026,
        month: 11,
        day: 15,
        hour: 0,
        minute: 0,
        second: 59,
    };
    rtc.stop_timer();
    rtc.disable_alarm();
    if rtc.set_datetime(date).is_err() {
        return false;
    }
    let start = systick();
    while hal::pac::RTC.mode_ctrl().read().load_lo() {
        if start.wrapping_sub(systick()) > hz / 100 {
            return false;
        }
    }
    let base = rtc.cycle_count();
    if base / SECOND != 59 || rtc.datetime() != date {
        return false;
    }

    let start = systick();
    rtc.set_alarm_in(SECOND);
    rtc.start_timer(Period::S1);
    rtc.clear_trigger();
    rtc.clear_timer();
    // Even at 48 kHz, the alarm needs at least 32,767 whole RTC periods.
    let earliest = (SECOND - 1) * (hz / 48_000);
    let mut prev = base;
    // At 20 kHz a calendar second takes 1.6384 s. Bound both flags independently of LSI.
    loop {
        let alarm = rtc.trigger_pending();
        let interval = rtc.timer_pending();
        let now = rtc.cycle_count();
        let elapsed = start.wrapping_sub(systick());
        if elapsed >= 2 * hz || now < prev || now >= 61 * SECOND {
            return false;
        }
        if alarm && (elapsed < earliest || now < base + SECOND) {
            return false;
        }
        if alarm && interval {
            break;
        }
        prev = now;
    }
    let next = DateTime {
        minute: 1,
        second: 0,
        ..date
    };
    rtc.datetime() == next
}
