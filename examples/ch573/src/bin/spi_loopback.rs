//! CH573 SPI0 loopback: PA14 (MOSI) must be jumpered to PA15 (MISO).
//!
//! SCK is PA13 and SCS is PA12; neither needs wiring, because there is no
//! slave. PA12 is toggled around each transfer the way the vendor example does.
//!
//! The bus runs at 1 MHz and then at 100 kHz from the 6.4 MHz reset clock, in
//! both clock modes the controller can produce (0 and 3). Two buffers are
//! longer than the eight-byte FIFO; one case is transfer-in-place.
//!
//! MISO carries a pull-up while it is an input, so a missing jumper reads back
//! as 0xFF and is reported as such.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::gpio::Level;
use hal::spi::{chip_select, ChipSelect, Config, Error, Instance, Spi};
use hal::time::Hertz;
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let p = hal::init(hal::rcc::Config::default().into());

    let mut bus = Spi::new_blocking::<0>(p.SPI0, p.PA13, p.PA14, p.PA15, Config::new(Hertz(1_000_000))).unwrap();
    let mut cs = chip_select(p.PA12, Level::High);
    info!("SPI0 loopback, jumper PA14 to PA15");

    let mut passed = 0;
    let mut total = 0;

    total += 1;
    if transfer(
        "mode 0, 1 MHz",
        &mut bus,
        &mut cs,
        &[0x00, 0xFF, 0xA5, 0x5A, 0x01, 0x80, 0x0F, 0xF0, 0x3C, 0xC3],
    ) {
        passed += 1;
    }

    // Mode 3 idles SCK high; the same wire has to carry both clock modes.
    let mut config = Config::new(Hertz(1_000_000));
    config.mode = embedded_hal::spi::MODE_3;
    bus.set_config(config).unwrap();
    let mut long = [0u8; 40];
    for (index, byte) in long.iter_mut().enumerate() {
        *byte = index as u8 * 7 + 3;
    }
    total += 1;
    if transfer("mode 3, 1 MHz", &mut bus, &mut cs, &long) {
        passed += 1;
    }

    // The slowest divider in the table, as a check on the timing path.
    let mut config = Config::new(Hertz(100_000));
    config.mode = embedded_hal::spi::MODE_0;
    bus.set_config(config).unwrap();
    let expected = [b'S', b'P', b'I', b'0', 0x11, 0x22, 0x33, 0x44, 0x55];
    let mut buffer = expected;
    let result = cs.select(|| bus.blocking_transfer_in_place(&mut buffer));
    total += 1;
    if report("100 kHz, in place", result, &buffer, &expected) {
        passed += 1;
    }

    if passed == total {
        info!("SELFTEST PASS: {}/{} SPI0 loopback cases", passed, total);
    } else {
        error!("SELFTEST FAIL: {}/{} SPI0 loopback cases", passed, total);
    }

    loop {
        core::hint::spin_loop();
    }
}

/// Full-duplex transfer of `bytes` and a report on what came back.
fn transfer<T: Instance>(
    label: &str,
    bus: &mut Spi<'_, T, hal::mode::Blocking>,
    cs: &mut ChipSelect<'_>,
    bytes: &[u8],
) -> bool {
    let mut received = [0u8; 40];
    let received = &mut received[..bytes.len()];
    let result = cs.select(|| bus.blocking_transfer(received, bytes));
    report(label, result, received, bytes)
}

fn report(label: &str, result: Result<(), Error>, received: &[u8], sent: &[u8]) -> bool {
    match result {
        Ok(()) if received == sent => {
            info!("{}: {} bytes matched", label, sent.len());
            true
        }
        Ok(()) if received.iter().all(|byte| *byte == 0xFF) => {
            error!("{}: all 0xFF, is PA14 jumpered to PA15?", label);
            false
        }
        Ok(()) => {
            error!("{}: {} bytes mismatched", label, sent.len());
            false
        }
        Err(Error::Timeout) => {
            error!("{}: transfer timed out", label);
            false
        }
        Err(Error::Overrun) => {
            error!("{}: fifo overran", label);
            false
        }
        Err(_) => {
            error!("{}: transfer failed", label);
            false
        }
    }
}
