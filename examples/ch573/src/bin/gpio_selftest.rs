//! CH573 port register readback and internal pulls; no wiring required.
//!
//! PA14 is driven high and low and the `PA_DIR`/`PA_OUT`/`PA_PIN` bits are read
//! back through the PAC. PA15 is then read with the pull-up and the pull-down
//! enabled: on a floating pin the input follows the pull, which checks both the
//! pull and the input path. PB4 is the board's KEY button, so it is only
//! reported: a low reading with the pull-up on means the button is pressed.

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
    let mut p = hal::init(hal::rcc::Config::default().into());
    let gpio = hal::pac::GPIO;
    let mut passed = 0;

    // Output path: the direction bit, the latched level, and the pad it feeds
    // back.
    {
        let mut out = Output::new(p.PA14.reborrow(), Level::High, Speed::Low);
        let high_ok = gpio.pa_dir().read().pa_dir(14)
            && gpio.pa_out().read().pa_out(14)
            && gpio.pa_pin().read().pa_pin(14);
        out.set_low();
        let low_ok = gpio.pa_dir().read().pa_dir(14)
            && !gpio.pa_out().read().pa_out(14)
            && !gpio.pa_pin().read().pa_pin(14);
        out.toggle();
        let toggle_ok = out.is_set_high() && gpio.pa_pin().read().pa_pin(14);
        if high_ok && low_ok && toggle_ok {
            passed += 1;
            info!("PA14 output high/low/toggle: PASS");
        } else {
            error!(
                "PA14 output: FAIL (high {}, low {}, toggle {})",
                high_ok, low_ok, toggle_ok
            );
        }
    }

    // Pull path: with the pin floating, the input must follow the pull.
    {
        let up = Input::new(p.PA15.reborrow(), Pull::Up).is_high();
        let down = Input::new(p.PA15.reborrow(), Pull::Down).is_high();
        let pu_bit = gpio.pa_pu().read().pa_pu(15);
        let pd_bit = gpio.pa_pd_drv().read().pa_pd_drv(15);
        if up && !down {
            passed += 1;
            info!("PA15 pull-up {} pull-down {}: PASS", up, down);
        } else {
            error!(
                "PA15 pull: FAIL (high with pull-up {}, high with pull-down {}, PU {}, PD_DRV {})",
                up, down, pu_bit, pd_bit
            );
        }
    }

    // KEY button: PB4 to GND through a switch, so the pull-up should read high
    // unless the button is held.
    {
        let up = Input::new(p.PB4.reborrow(), Pull::Up).is_high();
        let down = Input::new(p.PB4.reborrow(), Pull::Down).is_high();
        info!("PB4 KEY: high with pull-up {}, high with pull-down {}", up, down);
    }

    if passed == 2 {
        info!("SELFTEST PASS: 2/2 GPIO checks");
    } else {
        error!("SELFTEST FAIL: {}/2 GPIO checks", passed);
    }

    loop {
        core::hint::spin_loop();
    }
}
