//! Read the internal temperature sensor using the factory calibration value.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::adc::{Adc, Config};
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let p = hal::init(hal::rcc::Config::default().into());

    let mut adc = Adc::new(p.ADC, Config::default());
    let mut temperature = adc.enable_temperature();

    info!("ADC temperature");
    let mut ok = 0;
    let mut last = 0i32;
    for _ in 0..4 {
        match adc.blocking_read(&mut temperature) {
            Ok(sample) => {
                last = adc.temperature(sample);
                info!("{} counts, {} C", sample, last);
                ok += 1;
            }
            Err(hal::adc::Error::Timeout) => error!("timed out"),
            Err(_) => error!("failed"),
        }
    }

    if ok == 4 && (0..=60).contains(&last) {
        info!("SELFTEST PASS: 4/4 conversions, {} C", last);
    } else {
        error!("SELFTEST FAIL: {}/4 conversions, {} C", ok, last);
    }

    loop {
        core::hint::spin_loop();
    }
}
