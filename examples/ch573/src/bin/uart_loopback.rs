//! CH573 UART1 loopback: PA8 (RXD1) and PA9 (TXD1) must be jumpered.
//!
//! The receiver's FIFO holds eight bytes and the loopback is read back after
//! the transfer, so every chunk is kept at or below eight bytes: a longer
//! write would overrun the FIFO while the transmitter is still running and
//! the blocking read would report `Overrun` instead of the bytes.
//!
//! The example proves the jumper with the loopback itself; a plain GPIO
//! check is not reliable here because the board also routes PA8/PA9 to the
//! WCH-Link socket.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use hal::uart::{Config, Uart};
use panic_halt as _;
use qingke_rt::entry;

/// Bytes sent and expected back, in two FIFO-sized chunks.
const PATTERN: [u8; 16] = [
    0x00, 0xFF, 0x55, 0xAA, b'C', b'H', b'5', b'7', b'3', b' ', 0x01, 0x80, b'L', b'O', b'O', b'P',
];

/// Receiver FIFO depth.
const CHUNK: usize = 8;

#[entry]
fn main() -> ! {
    let mut p = hal::init(hal::rcc::Config::default().into());
    let mut passed = 0;

    // 400 kbit/s is Fsys/(8*2) at the 6.4 MHz reset clock; 1 Mbit/s is not
    // representable there and the constructor refuses it.
    for baudrate in [9_600, 115_200, 400_000] {
        let config = Config::new(baudrate);
        let mut uart = Uart::new_blocking(p.UART1.reborrow(), p.PA8.reborrow(), p.PA9.reborrow(), config).unwrap();
        let mut ok = true;
        for chunk in PATTERN.chunks(CHUNK) {
            let mut rx = [0u8; CHUNK];
            let rx = &mut rx[..chunk.len()];
            let sent = uart.blocking_write(chunk).and_then(|_| uart.blocking_flush());
            let read = match sent {
                Ok(()) => uart.blocking_read(rx),
                Err(err) => Err(err),
            };
            ok &= read.is_ok() && rx == chunk;
        }
        if ok {
            passed += 1;
            info!("{} baud: PASS", baudrate);
        } else {
            error!("{} baud: FAIL", baudrate);
        }
    }

    // A 64-byte stream, eight bytes at a time, through the split halves.
    {
        let uart = Uart::new_blocking(p.UART1.reborrow(), p.PA8.reborrow(), p.PA9.reborrow(), Config::default()).unwrap();
        let (mut tx, mut rx) = uart.split();
        let mut buffer = [0u8; 64];
        for (index, byte) in buffer.iter_mut().enumerate() {
            *byte = index as u8;
        }
        let mut ok = true;
        for chunk in buffer.chunks(CHUNK) {
            let mut back = [0u8; CHUNK];
            let back = &mut back[..chunk.len()];
            let sent = tx.blocking_write(chunk).and_then(|_| tx.blocking_flush());
            let read = match sent {
                Ok(()) => rx.blocking_read(back),
                Err(err) => Err(err),
            };
            ok &= read.is_ok() && back == chunk;
        }
        if ok {
            passed += 1;
            info!("64-byte stream: PASS");
        } else {
            error!("64-byte stream: FAIL");
        }
    }

    if passed == 4 {
        info!("SELFTEST PASS: 4/4 UART1 loopback cases");
    } else {
        error!("SELFTEST FAIL: {}/4 UART1 loopback cases", passed);
    }

    loop {
        core::hint::spin_loop();
    }
}
