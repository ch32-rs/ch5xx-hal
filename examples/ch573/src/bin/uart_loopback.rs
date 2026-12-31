//! Jumper PA8 (RXD1) to PA9 (TXD1). Each chunk must fit in the eight-byte receive FIFO.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::uart::{Config, Uart};
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let mut p = hal::init(Default::default());
    let mut passed = 0;

    // The 6.4 MHz reset clock gives an exact 400 kbit/s at the minimum divisor.
    for baud in [9_600, 115_200, 400_000] {
        let config = Config::new(baud);
        let mut uart = Uart::new_blocking(p.UART1.reborrow(), p.PA8.reborrow(), p.PA9.reborrow(), config).unwrap();
        let sent = b"CH573\x00\x55\xaa";
        let mut buf = [0; 8];
        uart.blocking_write(sent).unwrap();
        uart.blocking_flush().unwrap();
        if received() && uart.blocking_read(&mut buf).is_ok() && &buf == sent {
            passed += 1;
        } else {
            error!("UART1 loopback failed at {} baud", baud);
        }
    }

    let uart = Uart::new_blocking(p.UART1, p.PA8, p.PA9, Config::default()).unwrap();
    let (mut tx, mut rx) = uart.split();
    let sent: [u8; 64] = core::array::from_fn(|i| i as u8);
    let mut data = [0; 64];
    for (chunk, buf) in sent.chunks(8).zip(data.chunks_mut(8)) {
        tx.blocking_write(chunk).unwrap();
        tx.blocking_flush().unwrap();
        if !received() || rx.blocking_read(buf).is_err() {
            break;
        }
    }
    if passed == 3 && data == sent {
        info!("SELFTEST PASS: UART1 loopback and split stream");
    } else {
        error!("SELFTEST FAIL: check the PA8 to PA9 jumper");
    }
    loop {
        core::hint::spin_loop();
    }
}

// Wait for the full chunk before blocking so an open wire cannot hang the example.
fn received() -> bool {
    for _ in 0..100 {
        if hal::pac::UART1.rfc().read().rfc() >= 8 {
            return true;
        }
        hal::delay::Delay.delay_us(10);
    }
    false
}
