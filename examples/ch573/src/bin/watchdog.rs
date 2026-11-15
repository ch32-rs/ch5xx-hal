//! Exercise the CH573 window watchdog, including a real overflow reset.
//!
//! Nothing is wired. The first boot enables reset on overflow and stops
//! feeding, so the chip resets when the counter wraps. The boot after that sees
//! `RESET_STATUS = 010` (watchdog reset, datasheet 4.3) and checks the feed
//! path: the overflow flag must be clear just after a feed, set after the
//! counter wraps, and clear again after the next feed.
//!
//! The counter ticks at `Fsys / 131072`; at the 6.4 MHz reset clock that is
//! about 49 Hz, so a reload of 128 overflows in roughly 2.6 s.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::delay::Delay;
use hal::watchdog::{ResetCause, Watchdog, reset_cause};
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let p = hal::init(hal::rcc::Config::default().into());
    let mut delay = Delay;
    let cause = reset_cause();

    match cause {
        ResetCause::Software => info!("reset cause software"),
        ResetCause::PowerOn => info!("reset cause power-on"),
        ResetCause::Watchdog => info!("reset cause watchdog"),
        ResetCause::Pin => info!("reset cause reset pin"),
        ResetCause::ShutdownWake => info!("reset cause shutdown wake"),
        ResetCause::Other(flag) => info!("reset cause other {}", flag),
    }

    if cause != ResetCause::Watchdog {
        info!("arming watchdog reset");
        let watchdog = Watchdog::new(p.SYSTEM_CONTROL, 0);
        watchdog.enable_reset();
        loop {
            core::hint::spin_loop();
        }
    }

    info!("watchdog reset confirmed");
    let watchdog = Watchdog::new(p.SYSTEM_CONTROL, 128);
    watchdog.disable_reset();
    let clear_after_feed = !watchdog.overflowed();
    delay.delay_ms(5000);
    let set_after_wrap = watchdog.overflowed();
    watchdog.feed(128);
    let clear_after_second_feed = !watchdog.overflowed();
    info!(
        "overflow clear after feed {}, set after five seconds {}, clear after second feed {}",
        clear_after_feed, set_after_wrap, clear_after_second_feed
    );

    if clear_after_feed && set_after_wrap && clear_after_second_feed {
        info!("SELFTEST PASS: watchdog reset and overflow flag");
    } else {
        error!("SELFTEST FAIL: watchdog overflow flag");
    }

    loop {
        core::hint::spin_loop();
    }
}
