//! Leave PA12 (PWM4) and, on CH573Q, PB0 (PWM6) unconnected.
//! CH573F has no PB0 pad. This checks PWM6 registers only.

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
    let mut p = hal::init(Default::default());
    let regs = hal::pac::PWMX;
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
    let mut passed = 0;
    for (cycle, mode, short, max) in cases {
        let pwm = Pwm::new(p.PWMX.reborrow(), Config::new(7, cycle)).unwrap();
        pwm.set_stagger(StaggerPair::Pwm4_5, short);
        pwm.set_stagger(StaggerPair::Pwm6_7, !short);
        pwm.set_stagger(StaggerPair::Pwm8_9, short);
        pwm.set_stagger(StaggerPair::Pwm10_11, !short);
        let cfg = regs.config().read();
        let mut ok = cfg.cyc_mod() == mode && cfg.cycle_sel() == short && regs.clock_div().read().clock_div() == 7;
        ok &= cfg.pwm4_5_stag_en() == short && cfg.pwm6_7_stag_en() != short;
        ok &= cfg.pwm8_9_stag_en() == short && cfg.pwm10_11_stag_en() != short;
        {
            let mut a = pwm.channel(p.PA12.reborrow(), Polarity::ActiveHigh);
            let mut b = pwm.channel(p.PB0.reborrow(), Polarity::ActiveLow);
            ok &= regs.out_en().read().pwm4_out_en() && regs.out_en().read().pwm6_out_en();
            ok &= !regs.polar().read().pwm4_polar() && regs.polar().read().pwm6_polar();
            ok &= a.max_duty_cycle() == max && b.max_duty_cycle() == max;
            for duty in [0, max / 2, max, max + 1] {
                a.set_duty(duty);
                b.set_duty(max - duty.min(max));
                ok &= regs.pwm4_data().read().pwm4_data() as u16 == duty.min(max);
                ok &= regs.pwm6_data().read().pwm6_data() as u16 == max - duty.min(max);
            }
        }
        ok &= !regs.out_en().read().pwm4_out_en() && !regs.out_en().read().pwm6_out_en();
        if ok {
            passed += 1;
        } else {
            error!("PWM {} clocks: FAIL", cycle.clocks());
        }
    }
    if passed == 8 {
        info!("SELFTEST PASS: 8/8 PWM register cases");
    } else {
        error!("SELFTEST FAIL: {}/8 PWM register cases", passed);
    }
    loop {
        core::hint::spin_loop();
    }
}
