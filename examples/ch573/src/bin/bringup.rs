//! Check the delay in Fsys cycles. Run without a time driver to also try the 60 MHz PLL.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info, Debug2Format};
use defmt_rtt as _;
use hal::delay::Delay;
use hal::rcc;
use hal::rtc::Rtc;
use hal::timer::low_level::Timer;
use hal::timer::{PeriodTicks, MAX_PERIOD};
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let p = hal::init(Default::default());
    let rtc = Rtc::new(p.RTC);
    info!("reset cause {}", Debug2Format(&hal::watchdog::reset_cause()));

    #[cfg(feature = "time-driver-tmr0")]
    let mut timer = Timer::new(p.TMR1);
    #[cfg(not(feature = "time-driver-tmr0"))]
    let mut timer = Timer::new(p.TMR0);
    let mut ok = check_clock(&rtc, &mut timer, 0, 5);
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
        ok &= check_clock(&rtc, &mut timer, 1, 8);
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

fn check_clock<T: hal::timer::Instance>(
    rtc: &Rtc<'_, hal::peripherals::RTC>,
    timer: &mut Timer<'_, T>,
    mode: u8,
    div: u8,
) -> bool {
    let cfg = hal::pac::SYS.clk_cfg().read();
    let nominal = rcc::clocks().sysclk.0;
    let measured = hal::delay::measured_sysclk().0;
    // Embassy uses nominal Fsys. Raw Delay budgets cycles using the RTC-scaled estimate.
    let rate = if cfg!(feature = "time-driver-systick") {
        nominal
    } else {
        measured
    };
    let expected = rate / 4;

    // Even at 60 MHz with a 20 kHz LSI, a 250 ms request fits the 26-bit timer.
    timer.configure_counter(PeriodTicks::new(MAX_PERIOD).unwrap());
    timer.start();
    let start = rtc.cycle_count();
    let before = timer.count();
    Delay.delay_ms(250);
    let cycles = timer.count().wrapping_sub(before);
    let ticks = ch573_examples::rtc_elapsed(start, rtc.cycle_count());
    timer.stop();
    if cycles == 0 || ticks == 0 || timer.events().contains(hal::timer::Events::CYCLE_END) {
        return false;
    }
    let rtc_hz = u64::from(ticks) * u64::from(nominal) / u64::from(cycles);
    info!(
        "Fsys nominal {} Hz, RTC-scaled {} Hz, estimated RTC {} Hz",
        nominal, measured, rtc_hz
    );
    info!("250 ms delay: {} timer cycles, expected {}", cycles, expected);
    // Cross-check the startup calibration against this fresh TMR/RTC sample.
    let scaled = u64::from(cycles) * 32_768 / u64::from(ticks);
    cfg.clk_sys_mod() == mode
        && cfg.clk_pll_div() == div
        && cycles.abs_diff(expected) <= expected / 100
        && scaled.abs_diff(u64::from(measured)) <= u64::from(measured) / 100
}
