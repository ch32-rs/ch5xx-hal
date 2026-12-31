//! Leave PA14 and PA15 disconnected. PB4 is the active-low KEY button on the evaluation board.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::gpio::{Input, Level, Output, Pull, Speed};
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let mut p = hal::init(Default::default());
    let gpio = hal::pac::GPIO;
    let mut out = Output::new(p.PA14, Level::High, Speed::Low);
    let mut ok = gpio.pa_dir().read().pa_dir(14) && gpio.pa_pin().read().pa_pin(14);
    out.set_low();
    ok &= !gpio.pa_pin().read().pa_pin(14);
    out.toggle();
    ok &= out.is_set_high() && gpio.pa_pin().read().pa_pin(14);

    let up = Input::new(p.PA15.reborrow(), Pull::Up).is_high();
    let down = Input::new(p.PA15, Pull::Down).is_low();
    let key = Input::new(p.PB4, Pull::Up);
    info!("PB4 KEY pressed: {}", key.is_low());
    if ok && up && down {
        info!("SELFTEST PASS: PA14 output and PA15 pulls");
    } else {
        error!("SELFTEST FAIL: PA14 {}, PA15 pull-up {}, pull-down {}", ok, up, down);
    }
    loop {
        core::hint::spin_loop();
    }
}
