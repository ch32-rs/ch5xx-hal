//! Check SysTick against the RTC. Run with --no-default-features to also try the 60 MHz PLL.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info, Debug2Format};
use defmt_rtt as _;
use hal::delay::Delay;
use hal::rcc;
use hal::rtc::Rtc;
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let p = hal::init(Default::default());
    let rtc = Rtc::new(p.RTC);
    info!("reset cause {}", Debug2Format(&hal::watchdog::reset_cause()));

    let mut ok = check_clock(&rtc, 0, 5);
    let counter = hal::pac::SYSTICK;
    let first = counter.cntl().read().cntl();
    Delay.delay_us(10);
    ok &= counter.ctlr().read().ste() && counter.cntl().read().cntl() < first;

    // A running time driver depends on its original clock rate and reload value.
    #[cfg(not(feature = "time-driver"))]
    {
        ok &= counter.cnth().read().cnth() == u32::MAX;
        unsafe {
            rcc::set_config(rcc::Config::PLL_60MHZ);
            hal::delay::recalibrate();
        }
        ok &= check_clock(&rtc, 1, 8);
    }

    if ok {
        info!("SELFTEST PASS: clock and SysTick");
    } else {
        error!("SELFTEST FAIL: clock or SysTick");
    }
    loop {
        core::hint::spin_loop();
    }
}

fn check_clock(rtc: &Rtc<'_, hal::peripherals::RTC>, mode: u8, div: u8) -> bool {
    let cfg = hal::pac::SYS.clk_cfg().read();
    let start = rtc.cycle_count();
    Delay.delay_ms(1000);
    let ticks = ch573_examples::rtc_elapsed(start, rtc.cycle_count());
    info!(
        "Fsys {} Hz, measured {} Hz, RTC ticks in 1 s: {}",
        rcc::clocks().sysclk.0,
        hal::delay::measured_sysclk().0,
        ticks
    );
    cfg.clk_sys_mod() == mode && cfg.clk_pll_div() == div && ticks.abs_diff(32_768) <= 32_768 * 3 / 100
}
