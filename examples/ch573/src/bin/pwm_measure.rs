//! Jumper PA13 (PWM5) to PA15. TMR2 counts the same clock as PWM.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use embedded_hal::pwm::SetDutyCycle;
use hal::gpio::{Input, Pull};
use hal::peripherals::TMR2;
use hal::pwm::{Config, Cycle, Polarity, Pwm, StaggerPair};
use hal::timer::low_level::Timer;
use hal::timer::{PeriodTicks, MAX_PERIOD};
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let mut p = hal::init(Default::default());
    let probe = Input::new(p.PA15, Pull::Down);
    let mut timer = Timer::new(p.TMR2);
    timer.configure_counter(PeriodTicks::new(MAX_PERIOD).unwrap());
    timer.start();

    let cases = [
        (Cycle::Clocks256, 50, false),
        (Cycle::Clocks256, 25, false),
        (Cycle::Clocks32, 50, true),
        (Cycle::Clocks32, 50, false),
    ];
    // Defer RTT output until sampling finishes because probe reads can hide edges.
    let readings = cases.map(|(cycle, duty, stagger)| {
        let pwm = Pwm::new(p.PWMX.reborrow(), Config::new(64, cycle)).unwrap();
        pwm.set_stagger(StaggerPair::Pwm4_5, stagger);
        let mut channel = pwm.channel(p.PA13.reborrow(), Polarity::ActiveHigh);
        channel.set_duty(channel.max_duty_cycle() * duty / 100);
        let expected = u32::from(cycle.clocks()) * if stagger { 128 } else { 64 };
        measure(&probe, &timer, expected).map(|(ticks, percent)| (ticks, expected, percent))
    });

    let mut ok = true;
    for ((cycle, duty, stagger), reading) in cases.into_iter().zip(readings) {
        let Some((ticks, expected, percent)) = reading else {
            error!("PWM5 edge timeout, check the PA13 to PA15 jumper");
            ok = false;
            continue;
        };
        info!(
            "{} clocks, stagger {}: {} ticks, {}% high",
            cycle.clocks(),
            stagger,
            ticks,
            percent
        );
        ok &= ticks.abs_diff(expected) * 100 <= expected * 2;
        if !stagger {
            ok &= percent.abs_diff(u32::from(duty)) <= 5;
        }
    }
    if ok {
        info!("SELFTEST PASS: PWM5 waveform");
    } else {
        error!("SELFTEST FAIL: PWM5 waveform");
    }
    loop {
        core::hint::spin_loop();
    }
}

fn measure(probe: &Input<'_>, timer: &Timer<'_, TMR2>, expected: u32) -> Option<(u32, u32)> {
    // Average 32 intervals to limit polling jitter. A missed edge can only increase the span.
    let mut best = u32::MAX;
    for _ in 0..5 {
        let start = timer.count();
        let mut first = 0;
        let mut edges = 0;
        let mut high = probe.is_high();
        loop {
            let prev = high;
            high = probe.is_high();
            let now = timer.count();
            if (now.wrapping_sub(start) & MAX_PERIOD) > expected * 200 {
                return None;
            }
            if high && !prev {
                if edges == 0 {
                    first = now;
                } else if edges == 32 {
                    best = best.min(now.wrapping_sub(first) & MAX_PERIOD);
                    break;
                }
                edges += 1;
            }
        }
    }

    let start = timer.count();
    let mut samples = 0u32;
    let mut high = 0u32;
    while (timer.count().wrapping_sub(start) & MAX_PERIOD) < expected * 40 {
        high += u32::from(probe.is_high());
        samples += 1;
    }
    Some(((best + 16) / 32, high * 100 / samples.max(1)))
}
