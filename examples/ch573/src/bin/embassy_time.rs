//! Embassy timers on the CH573 (QingKe V3A).
//!
//! ```console
//! cargo run --release --bin embassy_time                                   # SysTick reload counter
//! cargo run --release --bin embassy_time --no-default-features --features time-driver-tmr0
//! ```
//!
//! The SysTick driver is the CH573-specific one: the V3A core timer reloads
//! itself from `CMP` at every zero crossing, so the driver reprograms that
//! reload value for every alarm instead of running a free counter. With TMR0
//! the timer block provides the timebase and SysTick stays with `Delay`.
//!
//! Each round logs the requested interval and the measured one. The residual is
//! interrupt latency plus the cost of the log line, not clock drift. An
//! occasional round arrives ~25 ms late because defmt's RTT write waits for the
//! host in a critical section, which blocks the alarm; the window allows for it.

#![no_std]
#![no_main]

#[cfg(not(any(
    feature = "time-driver-systick",
    feature = "time-driver-tmr0",
    feature = "time-driver-tmr1",
    feature = "time-driver-tmr2",
    feature = "time-driver-tmr3"
)))]
compile_error!(
    "pick a time driver: cargo run --release --bin embassy_time --no-default-features --features time-driver-systick"
);

use ch5xx_hal as hal;
use defmt::info;
use defmt_rtt as _;
use embassy_time::{Duration, Instant, Timer};
use panic_halt as _;
use qingke_rt::entry;

/// A future that is never ready and re-wakes itself, so the executor never
/// runs out of work. On this core `wfi` is `wfe`, and sleeping gates the SDI
/// clock: an idle executor makes the WCH-Link unable to attach and RTT
/// unreadable. The task keeps the core running for the duration of the test.
struct YieldNow;

impl core::future::Future for YieldNow {
    type Output = ();

    fn poll(self: core::pin::Pin<&mut Self>, cx: &mut core::task::Context<'_>) -> core::task::Poll<()> {
        cx.waker().wake_by_ref();
        core::task::Poll::Pending
    }
}

#[embassy_executor::task]
async fn keep_awake() {
    loop {
        YieldNow.await;
    }
}

#[embassy_executor::task]
async fn tick() {
    let mut n: u32 = 0;
    loop {
        n += 1;
        info!("tick {} at {} ms", n, Instant::now().as_millis());
        Timer::after(Duration::from_millis(500)).await;
    }
}

#[embassy_executor::task]
async fn measure() {
    loop {
        let start = Instant::now();
        Timer::after(Duration::from_millis(500)).await;
        let elapsed = start.elapsed().as_millis();
        // The upper bound covers the RTT stall above, not clock drift.
        if (495..=530).contains(&elapsed) {
            info!("elapsed {} ms: PASS", elapsed);
        } else {
            defmt::error!("elapsed {} ms: FAIL", elapsed);
        }
    }
}

#[entry]
fn main() -> ! {
    let p = hal::init(hal::rcc::Config::default().into());

    info!("embassy sysclk = {} Hz", hal::rcc::clocks().sysclk.0);
    let mut delay = hal::delay::Delay;
    delay.delay_ms(10);
    info!("blocking delay through the HAL works");
    let _ = p;

    // `Executor::new` is not `const`, so it must be built at runtime. This
    // function never returns, so it is safe to hand out a `'static` reference.
    static mut EXECUTOR: Option<embassy_executor::Executor> = None;
    #[allow(static_mut_refs)]
    let executor = unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(EXECUTOR);
        slot.insert(embassy_executor::Executor::new())
    };

    executor.run(move |spawner| {
        spawner.spawn(tick().unwrap());
        spawner.spawn(measure().unwrap());
        spawner.spawn(keep_awake().unwrap());
    })
}
