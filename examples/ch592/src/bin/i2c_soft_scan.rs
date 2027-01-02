//! Scan PA12 (SCL) and PA13 (SDA) with external pull-ups to 3.3 V.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use ch5xx_hal::soft_i2c::{Config, Error, SoftI2c};
use defmt_rtt as _;
use panic_halt as _;
use qingke_rt::entry;

fn error_code(error: Error) -> &'static str {
    match error {
        Error::Bus => "bus",
        Error::ArbitrationLoss => "arbitration loss",
        Error::NoAcknowledge(_) => "NACK",
        Error::Overrun => "overrun",
        Error::Timeout => "timeout",
        Error::Address | Error::ZeroLength => "rejected by the driver",
        _ => "failed",
    }
}

#[entry]
fn main() -> ! {
    let p = hal::init(Default::default());

    let mut bus = SoftI2c::new(p.PA12, p.PA13, Config::default());
    defmt::info!(
        "soft I2C scan on PA12/PA13 at 100 kHz, {} us per half period",
        bus.half_period_us()
    );

    let mut acked = 0;
    for address in 0x08..=0x77 {
        match bus.blocking_write(address, &[]) {
            Ok(()) => {
                defmt::info!("0x{:02x} ACKed", address);
                acked += 1;
            }
            Err(Error::NoAcknowledge(_)) => {}
            Err(e) => {
                defmt::error!("0x{:02x}: scan error {}", address, error_code(e));
                break;
            }
        }
    }
    defmt::info!("scan done, {} ACK(s)", acked);

    loop {
        unsafe { core::arch::asm!("wfi") };
    }
}
