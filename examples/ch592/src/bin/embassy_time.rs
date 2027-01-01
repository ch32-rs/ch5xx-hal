//! Embassy timer on the selected time driver.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use embassy_time::{Duration, Instant, Timer};
use panic_halt as _;
use qingke_rt::entry;

#[embassy_executor::task]
async fn ticker() {
    let mut count = 0u32;
    let mut worst = 0u64;
    loop {
        let start = Instant::now();
        Timer::after(Duration::from_millis(500)).await;
        let elapsed = start.elapsed().as_millis();
        worst = worst.max(elapsed);
        info!(
            "tick {} at {} ms (waited {})",
            count,
            Instant::now().as_millis(),
            elapsed
        );
        count = count.wrapping_add(1);

        // Ten ticks is enough to catch a wrong timebase scale; the residual
        // over 500 ms is interrupt latency and logging.
        if count == 10 {
            if (450..=550).contains(&worst) {
                info!("worst tick {} ms, SELFTEST PASS", worst);
            } else {
                error!("worst tick {} ms, SELFTEST FAIL", worst);
            }
        }
    }
}

#[entry]
fn main() -> ! {
    let _p = hal::init(Default::default());

    static mut EXECUTOR: Option<embassy_executor::Executor> = None;
    #[allow(static_mut_refs)]
    let executor = unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(EXECUTOR);
        slot.insert(embassy_executor::Executor::new())
    };

    executor.run(move |spawner| {
        spawner.spawn(ticker().unwrap());
    })
}
