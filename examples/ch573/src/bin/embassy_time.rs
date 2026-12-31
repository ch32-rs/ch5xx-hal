//! Measure a 500 ms Embassy timer on the V3A SysTick or a dedicated TMR.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::info;
use defmt_rtt as _;
use embassy_time::{Instant, Timer};
use panic_halt as _;
use qingke_rt::entry;

#[embassy_executor::task]
async fn measure() {
    loop {
        let start = Instant::now();
        Timer::after_millis(500).await;
        info!("elapsed {} ms", start.elapsed().as_millis());
    }
}

#[entry]
fn main() -> ! {
    let _ = hal::init(Default::default());
    info!("embassy sysclk = {} Hz", hal::rcc::clocks().sysclk.0);

    // The entry point runs once and never returns, so the executor lives forever.
    static mut EXECUTOR: Option<embassy_executor::Executor> = None;
    let executor = unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(EXECUTOR);
        slot.insert(embassy_executor::Executor::new())
    };
    executor.run(|spawner| spawner.spawn(measure().unwrap()))
}
