//! Connect PA14 (MOSI) to PA15 (MISO). Leave PA13 (SCK) unconnected.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use embedded_hal::spi::{MODE_0, MODE_3};
use hal::spi::{Config, Spi};
use hal::time::Hertz;
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let p = hal::init(Default::default());
    let mut config = Config::new(Hertz(800_000));
    let mut bus = Spi::new_blocking::<0>(p.SPI0, p.PA13, p.PA14, p.PA15, config).unwrap();
    let mut ok = true;

    // Exercise both clock modes with transfers longer than the eight-byte FIFO.
    let sent: [u8; 40] = core::array::from_fn(|i| (i as u8) ^ 0xa5);
    for (mode, number) in [(MODE_0, 0), (MODE_3, 3)] {
        config.mode = mode;
        bus.set_config(config).unwrap();
        let mut received = [0; 40];
        if bus.blocking_transfer(&mut received, &sent).is_err() || received != sent {
            error!("SPI0 mode {} failed, check the PA14 to PA15 jumper", number);
            ok = false;
        }
    }

    bus.set_config(Config::new(Hertz(100_000))).unwrap();
    let mut data = *b"SPI0 in place";
    if bus.blocking_transfer_in_place(&mut data).is_ok() && &data == b"SPI0 in place" && ok {
        info!("SELFTEST PASS: SPI0 loopback");
    } else {
        error!("SELFTEST FAIL: SPI0 loopback");
    }
    loop {
        core::hint::spin_loop();
    }
}
