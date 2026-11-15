//! CH573 PWMX register readback; no wiring required.
//!
//! The CH573 block drives PWM4-PWM11 from byte duty registers with one pin per
//! channel (no `PIN_PWMX` remap). The pins used here are PA12, PA13, PB0, PB4,
//! PB6, PB7 and PB14; PB23 (PWM11) is left alone because it doubles as the
//! external reset input. The pins are driven briefly and may stay unconnected.
//! PB4 also carries the board's KEY button and PB7 the default TXD0, so do not
//! press the button or wire UART0 while this runs.
//!
//! This checks register readback against the CH573 EVT `PWMX` example, not the
//! output waveform.

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use defmt::{error, info};
use defmt_rtt as _;
use embedded_hal::pwm::SetDutyCycle;
use hal::pwm::{Config, Cycle, Polarity, Pwm, StaggerPair};
use panic_halt as _;
use qingke_rt::entry;

#[entry]
fn main() -> ! {
    let mut p = hal::init(hal::rcc::Config::default().into());
    let regs = hal::pac::PWMX;
    let mut passed = 0;

    // Fixed cycles: `PWMX_CycleCfg` in the EVT writes `CYC_MOD` bits 3:2 and
    // `CYCLE_SEL` bit 0, and diverts 3 to the 32/31-clock cycles.
    let cases = [
        (Cycle::Clocks256, 0, false, 255),
        (Cycle::Clocks255, 0, true, 255),
        (Cycle::Clocks128, 1, false, 128),
        (Cycle::Clocks127, 1, true, 127),
        (Cycle::Clocks64, 2, false, 64),
        (Cycle::Clocks63, 2, true, 63),
        (Cycle::Clocks32, 3, false, 32),
        (Cycle::Clocks31, 3, true, 31),
    ];
    for (cycle, mode, short, max) in cases {
        let pwm = Pwm::new(p.PWMX.reborrow(), Config::new(7, cycle)).unwrap();
        let cfg = regs.config().read();
        let mut ok = cfg.cyc_mod() == mode && cfg.cycle_sel() == short && regs.clock_div().read().clock_div() == 7;

        let mut ch = pwm.channel(p.PA12.reborrow(), Polarity::ActiveHigh);
        ok &= regs.out_en().read().pwm4_out_en();
        ok &= !regs.polar().read().pwm4_polar();
        ok &= ch.max_duty_cycle() == max;
        for duty in [0, max / 2, max, max + 1] {
            ch.set_duty(duty);
            ok &= regs.pwm4_data().read().pwm4_data() as u16 == duty.min(max);
        }
        drop(ch);
        ok &= !regs.out_en().read().pwm4_out_en();

        if ok {
            passed += 1;
            info!("{} clocks: PASS", cycle.clocks());
        } else {
            error!(
                "{} clocks: FAIL (mode {}, short {}, divider {})",
                cycle.clocks(),
                cfg.cyc_mod(),
                cfg.cycle_sel(),
                regs.clock_div().read().clock_div()
            );
        }
    }

    // Every channel at once: one byte register each, polarity and enable per
    // channel.
    {
        let pwm = Pwm::new(p.PWMX.reborrow(), Config::new(3, Cycle::Clocks64)).unwrap();
        let mut ch4 = pwm.channel(p.PA12.reborrow(), Polarity::ActiveLow);
        let mut ch5 = pwm.channel(p.PA13.reborrow(), Polarity::ActiveHigh);
        let mut ch6 = pwm.channel(p.PB0.reborrow(), Polarity::ActiveHigh);
        let mut ch7 = pwm.channel(p.PB4.reborrow(), Polarity::ActiveHigh);
        let mut ch8 = pwm.channel(p.PB6.reborrow(), Polarity::ActiveHigh);
        let mut ch9 = pwm.channel(p.PB7.reborrow(), Polarity::ActiveHigh);
        let mut ch10 = pwm.channel(p.PB14.reborrow(), Polarity::ActiveHigh);

        let mut ok = regs.polar().read().pwm4_polar()
            && !regs.polar().read().pwm5_polar()
            && !regs.polar().read().pwm6_polar()
            && !regs.polar().read().pwm7_polar()
            && !regs.polar().read().pwm8_polar()
            && !regs.polar().read().pwm9_polar()
            && !regs.polar().read().pwm10_polar();
        ok &= regs.out_en().read().pwm4_out_en()
            && regs.out_en().read().pwm5_out_en()
            && regs.out_en().read().pwm6_out_en()
            && regs.out_en().read().pwm7_out_en()
            && regs.out_en().read().pwm8_out_en()
            && regs.out_en().read().pwm9_out_en()
            && regs.out_en().read().pwm10_out_en();

        let duties: [u8; 7] = [16, 32, 48, 8, 24, 40, 56];
        for (ch, duty) in [
            (&mut ch4, duties[0]),
            (&mut ch5, duties[1]),
            (&mut ch6, duties[2]),
            (&mut ch7, duties[3]),
            (&mut ch8, duties[4]),
            (&mut ch9, duties[5]),
            (&mut ch10, duties[6]),
        ] {
            ch.set_duty(u16::from(duty));
        }
        ok &= regs.pwm4_data().read().pwm4_data() == duties[0]
            && regs.pwm5_data().read().pwm5_data() == duties[1]
            && regs.pwm6_data().read().pwm6_data() == duties[2]
            && regs.pwm7_data().read().pwm7_data() == duties[3]
            && regs.pwm8_data().read().pwm8_data() == duties[4]
            && regs.pwm9_data().read().pwm9_data() == duties[5]
            && regs.pwm10_data().read().pwm10_data() == duties[6];

        // Stagger is block-wide and readable while channels are live.
        for pair in [
            StaggerPair::Pwm4_5,
            StaggerPair::Pwm6_7,
            StaggerPair::Pwm8_9,
            StaggerPair::Pwm10_11,
        ] {
            pwm.set_stagger(pair, true);
            ok &= read_stagger(pair);
            pwm.set_stagger(pair, false);
            ok &= !read_stagger(pair);
        }
        let _ = pwm.stagger_phase();

        drop(ch4);
        drop(ch5);
        drop(ch6);
        drop(ch7);
        drop(ch8);
        drop(ch9);
        drop(ch10);
        drop(pwm);
        ok &= !regs.out_en().read().pwm4_out_en() && !regs.out_en().read().pwm10_out_en();

        if ok {
            passed += 1;
            info!("7 channels and stagger: PASS");
        } else {
            error!("7 channels and stagger: FAIL");
        }
    }

    if passed == 9 {
        info!("SELFTEST PASS: 9/9 PWM register cases (not waveform tested)");
    } else {
        error!("SELFTEST FAIL: {}/9 PWM register cases", passed);
    }

    loop {
        core::hint::spin_loop();
    }
}

/// Whether a stagger pair is enabled in `CONFIG`.
fn read_stagger(pair: StaggerPair) -> bool {
    let cfg = hal::pac::PWMX.config().read();
    match pair {
        StaggerPair::Pwm4_5 => cfg.pwm4_5_stag_en(),
        StaggerPair::Pwm6_7 => cfg.pwm6_7_stag_en(),
        StaggerPair::Pwm8_9 => cfg.pwm8_9_stag_en(),
        StaggerPair::Pwm10_11 => cfg.pwm10_11_stag_en(),
    }
}
