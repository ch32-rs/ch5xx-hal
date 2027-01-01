//! Compare async timers and blocking delays. Select a TMR driver to leave SysTick free.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use ch5xx_hal::delay::Delay;
use ch5xx_hal::gpio::{Level, Output, Speed};
use defmt::info;
use defmt_rtt as _;
use embassy_time::{Duration, Instant, Timer};
use panic_halt as _;
use qingke_rt::entry;

#[embassy_executor::task]
async fn blink(mut led0: Output<'static>, mut led1: Output<'static>) {
    let mut n: u32 = 0;
    loop {
        led0.toggle();
        led1.toggle();
        n += 1;
        info!("toggle {} at {} ms", n, Instant::now().as_millis());
        Timer::after(Duration::from_millis(500)).await;
    }
}

#[embassy_executor::task]
async fn measure() {
    let mut delay = Delay;
    loop {
        let start = Instant::now();
        Timer::after(Duration::from_millis(500)).await;
        info!("async timer elapsed {} ms", start.elapsed().as_millis());

        let start = Instant::now();
        delay.delay_ms(100);
        info!("blocking delay took {} ms", start.elapsed().as_millis());
    }
}

#[entry]
fn main() -> ! {
    let p = hal::init(Default::default());

    info!("embassy sysclk = {} Hz", hal::rcc::clocks().sysclk.0);

    let led0 = Output::new(p.PB16, Level::Low, Speed::Low);
    let led1 = Output::new(p.PB17, Level::High, Speed::Low);

    static mut EXECUTOR: Option<embassy_executor::Executor> = None;
    #[allow(static_mut_refs)]
    let executor = unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(EXECUTOR);
        slot.insert(embassy_executor::Executor::new())
    };

    executor.run(move |spawner| {
        spawner.spawn(blink(led0, led1).unwrap());
        spawner.spawn(measure().unwrap());
    })
}
