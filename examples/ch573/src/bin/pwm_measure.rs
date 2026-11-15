//! CH573 PWM output measured back through a GPIO input: jumper PA13 to PA15.
//!
//! PWM5 leaves on PA13 and PA15 samples it as a plain input with a pull-down,
//! so no capture hardware and no scope are involved. TMR2 counts `Fsys` too,
//! which makes its ticks equal to the PWM block's own clock cycles. The duty is
//! the share of high samples over forty periods; the period is the span over
//! many intervals, because one polling loop iteration is already a large part
//! of a short PWM period. This is the method used on CH592 in
//! `examples/ch592/src/bin/pwm_out.rs`.
//!
//! Three waveform cases then the PWM4/PWM5 stagger pair, which doubles the
//! period seen on PA13 because only PWM5 drives.
//!
//! A missing jumper leaves the input low, so no edges arrive; each check then
//! reports the wiring instead of hanging.
//!
//! Every reading is taken before the first log line. The debug probe reads RTT
//! by halting the core, and a halt longer than a PWM period swallows an edge,
//! which would inflate the measured span.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use embedded_hal::pwm::SetDutyCycle;
use hal::gpio::{Input, Pull};
use hal::pwm::{Config, Cycle, Polarity, Pwm, StaggerPair};
use hal::timer::low_level::Timer;
use hal::timer::{PeriodTicks, MAX_PERIOD};
use hal::peripherals::TMR2;
use panic_halt as _;
use qingke_rt::entry;

/// PWM clock divisor: the block runs at `Fsys / 64`.
const DIVISOR: u8 = 64;
/// Edges spanned by one period measurement. Dividing the span by this count
/// leaves the polling latency of the two end edges only.
const PERIOD_INTERVALS: u32 = 32;
/// Independent period readings, of which the smallest is kept. A debugger halt
/// can only drop edges, and a dropped edge only lengthens a span.
const PERIOD_READINGS: usize = 5;
/// Periods sampled for the duty check.
const DUTY_PERIODS: u32 = 40;
/// Accepted period error, in percent.
const PERIOD_TOLERANCE_PCT: u32 = 2;
/// Accepted duty error, in percentage points.
const DUTY_TOLERANCE_PCT: u32 = 5;

#[entry]
fn main() -> ! {
    let mut p = hal::init(hal::rcc::Config::default().into());

    let pwm = Pwm::new(p.PWMX.reborrow(), Config::new(DIVISOR, Cycle::Clocks256)).unwrap();
    let mut channel = pwm.channel(p.PA13.reborrow(), Polarity::ActiveHigh);
    let probe = Input::new(p.PA15, Pull::Down);

    // TMR2 counts `Fsys` with a period far above any measurement window, so it
    // is a free-running timebase. Its capture input (PA11) stays unused.
    let mut timer = Timer::new(p.TMR2);
    timer.configure_counter(PeriodTicks::new(MAX_PERIOD).unwrap());
    timer.start();

    let full_period = u32::from(DIVISOR) * u32::from(Cycle::Clocks256.clocks());
    let max = channel.max_duty_cycle();
    let full_half = u32::from(max / 2) * 100 / u32::from(max);
    let full_quarter = u32::from(max / 4) * 100 / u32::from(max);

    channel.set_duty(max / 2);
    let fifty = measure(&probe, &timer, full_period);
    // The same period at quarter duty: the duty register must reach the wire.
    channel.set_duty(max / 4);
    let quarter = measure(&probe, &timer, full_period);

    // A shorter cycle: PA13 must show the 32-clock period instead. The cycle
    // also sets the largest duty value, so it is read back separately.
    drop(channel);
    drop(pwm);
    let pwm = Pwm::new(p.PWMX.reborrow(), Config::new(DIVISOR, Cycle::Clocks32)).unwrap();
    let mut channel = pwm.channel(p.PA13.reborrow(), Polarity::ActiveHigh);
    let short_period = u32::from(DIVISOR) * u32::from(Cycle::Clocks32.clocks());
    let max = channel.max_duty_cycle();
    let short_half = u32::from(max / 2) * 100 / u32::from(max);
    channel.set_duty(max / 2);
    let short = measure(&probe, &timer, short_period);

    // With the pair staggered and only PWM5 driving, PA13 pulses on every
    // other cycle; clearing the pair has to restore the plain period.
    pwm.set_stagger(StaggerPair::Pwm4_5, true);
    let staggered = measure_period(&probe, &timer, short_period * 2);
    pwm.set_stagger(StaggerPair::Pwm4_5, false);
    let restored = measure_period(&probe, &timer, short_period);

    let mut passed = 0;
    let mut total = 0;
    total += 1;
    if report("64 x 256, 50 %", &fifty, full_period, full_half) {
        passed += 1;
    }
    total += 1;
    if report("64 x 256, 25 %", &quarter, full_period, full_quarter) {
        passed += 1;
    }
    total += 1;
    if report("64 x 32, 50 %", &short, short_period, short_half) {
        passed += 1;
    }
    total += 1;
    if report_stagger(staggered, restored, short_period) {
        passed += 1;
    }

    if passed == total {
        info!("SELFTEST PASS: {}/{} PWM5 waveform cases", passed, total);
    } else {
        error!("SELFTEST FAIL: {}/{} PWM5 waveform cases", passed, total);
    }

    loop {
        core::hint::spin_loop();
    }
}

/// One captured waveform: mean period in ticks and high share, in percent.
struct Reading {
    period: Option<u32>,
    duty_pct: u32,
}

/// Capture the period, then the duty over [`DUTY_PERIODS`] of those periods.
fn measure(probe: &Input<'_>, timer: &Timer<'_, TMR2>, expected: u32) -> Reading {
    match measure_period(probe, timer, expected) {
        Some(period) => Reading {
            period: Some(period),
            duty_pct: measure_duty(probe, timer, period),
        },
        None => Reading {
            period: None,
            duty_pct: 0,
        },
    }
}

/// Judge one captured waveform against what was programmed, and log it.
fn report(label: &str, reading: &Reading, expected: u32, duty_pct: u32) -> bool {
    let Some(period) = reading.period else {
        error!("{}: no edges, is PA13 jumpered to PA15?", label);
        return false;
    };
    let duty_ok = reading.duty_pct.abs_diff(duty_pct) <= DUTY_TOLERANCE_PCT;
    if within(period, expected) && duty_ok {
        info!(
            "{}: period {} (expected {}), duty {} % (expected {} %)",
            label, period, expected, reading.duty_pct, duty_pct
        );
        true
    } else {
        error!(
            "{}: period {} (expected {}), duty {} % (expected {} %)",
            label, period, expected, reading.duty_pct, duty_pct
        );
        false
    }
}

/// The staggered reading must double the period and clearing it restore it.
fn report_stagger(staggered: Option<u32>, restored: Option<u32>, short_period: u32) -> bool {
    match (staggered, restored) {
        (Some(staggered), Some(restored))
            if within(staggered, short_period * 2) && within(restored, short_period) =>
        {
            info!(
                "stagger: period {} (expected {}), restored {}",
                staggered,
                short_period * 2,
                restored
            );
            true
        }
        (Some(staggered), Some(restored)) => {
            error!(
                "stagger: period {} (expected {}), restored {}",
                staggered,
                short_period * 2,
                restored
            );
            false
        }
        _ => {
            error!("stagger: no edges");
            false
        }
    }
}

/// Mean period, as the smallest of [`PERIOD_READINGS`] spans of
/// [`PERIOD_INTERVALS`] rising-edge intervals each.
///
/// `None` when the first edge does not arrive inside `expected * 200` ticks.
fn measure_period(probe: &Input<'_>, timer: &Timer<'_, TMR2>, expected: u32) -> Option<u32> {
    let mut best = u32::MAX;
    for _ in 0..PERIOD_READINGS {
        best = best.min(period_once(probe, timer, expected)?);
    }
    Some(best)
}

fn period_once(probe: &Input<'_>, timer: &Timer<'_, TMR2>, expected: u32) -> Option<u32> {
    let mut prev_high = probe.is_high();
    let mut first = 0u32;
    let mut edges = 0u32;
    let start = timer.count();
    loop {
        let high = probe.is_high();
        if high && !prev_high {
            let now = timer.count();
            if edges == 0 {
                first = now;
            } else if edges == PERIOD_INTERVALS {
                return Some((elapsed(now, first) + PERIOD_INTERVALS / 2) / PERIOD_INTERVALS);
            }
            edges += 1;
        }
        prev_high = high;
        if edges == 0 && elapsed(timer.count(), start) > expected.saturating_mul(200) {
            return None;
        }
    }
}

/// Share of high samples over [`DUTY_PERIODS`] periods, in percent.
fn measure_duty(probe: &Input<'_>, timer: &Timer<'_, TMR2>, period: u32) -> u32 {
    let start = timer.count();
    let mut high = 0u64;
    let mut samples = 0u64;
    while elapsed(timer.count(), start) < period.saturating_mul(DUTY_PERIODS) {
        if probe.is_high() {
            high += 1;
        }
        samples += 1;
    }
    (high * 100 / samples.max(1)) as u32
}

/// Ticks between two counter reads. The counter restarts at `MAX_PERIOD`, not
/// at a 32-bit wrap, so the delta takes its own modulus.
fn elapsed(now: u32, then: u32) -> u32 {
    now.wrapping_sub(then) & MAX_PERIOD
}

fn within(measured: u32, expected: u32) -> bool {
    measured.abs_diff(expected) * 100 <= expected * PERIOD_TOLERANCE_PCT
}
