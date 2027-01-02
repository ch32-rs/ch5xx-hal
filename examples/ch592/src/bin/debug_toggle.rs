//! PB4 temporarily disables two-wire debug to scan I2C0 on PB15/PB14. See the README.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt_rtt as _;
use embassy_time::{Duration, Instant, Timer};
use hal::gpio::{Input, Level, Output, Pull, Speed};
use hal::i2c::{Config, Error, I2c};
use hal::mode::Blocking;
use hal::time::Hertz;
use panic_halt as _;
use qingke_rt::entry;

const RB_DEBUG_DISABLE: u16 = 1 << 13;

static mut EVENTS: [(u64, u8); 16] = [(0, 0); 16];

fn record(event: u8) {
    let t = Instant::now().as_millis();
    unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(EVENTS);
        slot.rotate_left(1);
        let last = slot.len() - 1;
        slot[last] = (t, event);
    }
}

fn dump() {
    unsafe {
        let slot = &*core::ptr::addr_of!(EVENTS);
        for (t, e) in slot.iter().filter(|(_, e)| *e != 0) {
            defmt::info!("log: {} ms event {=u8:#04x}", t, e);
        }
    }
}

fn set_debug_disable(off: bool) {
    hal::pac::SYS.pin_alternate().modify(|w| {
        if off {
            w.0 |= RB_DEBUG_DISABLE;
        } else {
            w.0 &= !RB_DEBUG_DISABLE;
        }
    });
}

#[embassy_executor::task]
async fn heartbeat() {
    loop {
        Timer::after(Duration::from_secs(2)).await;
        defmt::info!("alive at {} ms", Instant::now().as_millis());
    }
}

// Report the result before the probe can reclaim the pins.
async fn signal(led: &mut Output<'static>, code: u8) {
    for _ in 0..2 {
        Timer::after(Duration::from_millis(600)).await;
        for _ in 0..code {
            led.set_high();
            Timer::after(Duration::from_millis(150)).await;
            led.set_low();
            Timer::after(Duration::from_millis(350)).await;
        }
    }
}

fn error_code(error: Error) -> u8 {
    match error {
        Error::Bus => 1,
        Error::ArbitrationLoss => 2,
        Error::NoAcknowledge(_) => 3,
        Error::Overrun => 4,
        Error::Timeout => 5,
        Error::Address | Error::ZeroLength => 6,
        _ => 7,
    }
}

#[embassy_executor::task]
async fn key_press(
    mut pin: Input<'static>,
    mut led: Output<'static>,
    mut bus: I2c<'static, hal::peripherals::I2C0, Blocking>,
) {
    loop {
        pin.wait_for_falling_edge().await;
        defmt::info!("key pressed: disabling debug interface, scanning I2C0");
        record(1);
        set_debug_disable(true);
        led.set_high();

        let mut verdict = 4u8; // completed scan: four LED pulses
        let mut acked = 0;
        // Diagnostic: the idle level of SCL=PB15/SDA=PB14 right after the
        // debug module releases them. 0x20|(scl<<1)|sda, both high is 0x23.
        let lines =
            hal::pac::GPIO.pb_pin().read().pb_pin(15) as u8 * 2 | hal::pac::GPIO.pb_pin().read().pb_pin(14) as u8;
        record(0x20 | lines);
        defmt::info!("SCL={} SDA={}", lines >> 1, lines & 1);
        for address in 0x08..=0x77u8 {
            match bus.blocking_write(address, &[]) {
                Ok(()) => {
                    defmt::info!("0x{:02x} ACKed", address);
                    record(0x80 | address);
                    acked += 1;
                }
                Err(Error::NoAcknowledge(_)) => {}
                Err(e) => {
                    let code = error_code(e);
                    defmt::error!("0x{:02x}: scan error {}", address, code);
                    record(0x40 | code);
                    verdict = code;
                    break;
                }
            }
        }
        defmt::info!("scan done, {} ACK(s)", acked);

        // Blink the verdict before handing the pins back to the probe.
        led.set_low();
        signal(&mut led, verdict).await;

        set_debug_disable(false);
        led.set_low();
        record(3);
        defmt::info!("debug re-enabled, dumping log");
        dump();
    }
}

#[entry]
fn main() -> ! {
    let p = hal::init(Default::default());
    let key = Input::new(p.PB4, Pull::Up);
    let led = Output::new(p.PA4, Level::Low, Speed::Low);
    let bus = I2c::new_blocking::<0>(p.I2C0, p.PB15, p.PB14, Config::new(Hertz(100_000)))
        .unwrap_or_else(|_| panic!("I2C0 init failed"));
    defmt::info!("PB4 key: press to disable debug and scan I2C0");

    static mut EXECUTOR: Option<embassy_executor::Executor> = None;
    #[allow(static_mut_refs)]
    let executor = unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(EXECUTOR);
        slot.insert(embassy_executor::Executor::new())
    };

    executor.run(move |spawner| {
        spawner.spawn(heartbeat().unwrap());
        spawner.spawn(key_press(key, led, bus).unwrap());
    })
}
