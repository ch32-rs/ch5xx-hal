//! Embassy integration.
//!
//! One time driver is compiled in, chosen by a feature:
//!
//! | Feature | Driver | Takes |
//! | --- | --- | --- |
//! | `time-driver-systick` | `time_driver_systick.rs` | the core SysTick counter |
//! | `time-driver-systick` (down-counter) | `time_driver_systick_v3a.rs` | the 64-bit down-counter SysTick |
//! | `time-driver-tmr0` … `time-driver-tmr3` | `time_driver_tmr.rs` | that TMR instance |
//!
//! The down-counter SysTick (CH569/CH573) cannot share the up-counter driver.
//! `build.rs` emits `systick_downcounter` from the register metadata and the
//! selection below picks the matching module; a chip cannot silently use the
//! wrong model.
//!
//! `time-driver-systick` is the lowest-latency option and is what the examples
//! use. It reprograms SysTick for its own reload model, which
//! [`crate::delay::Delay`] copes with by reading this driver's timebase rather
//! than the raw counter, so `delay` keeps working either way.
//!
//! Picking a `time-driver-tmr*` feature instead frees SysTick for anything else
//! that wants a free-running counter, and keeps `delay` on it too. TMR0 is the
//! least contended instance.
//!
//! # Ownership
//!
//! A TMR driver's peripheral is removed from [`crate::Peripherals`] by
//! `build.rs`, so [`crate::init`] can never hand the same instance to a second
//! user. SysTick is core-internal and was never in that struct.
//!
//! # Ticks per second
//!
//! [`embassy_time_driver::TICK_HZ`] is fixed at build time by embassy's
//! `tick-*` feature, while the CH585's system clock is measured at runtime.
//! The driver converts between the two using the calibrated rate from
//! [`crate::rcc::clocks`], so any `tick-hz-*` feature works; a rate that does
//! not divide the clock evenly loses sub-tick precision but never runs
//! backwards.

#[cfg(target_arch = "riscv32")]
use crate::pac;

#[cfg(any(target_arch = "riscv32", test))]
pub(crate) mod time_scale;

// TMR and the up-counter SysTick share reload math. Host tests exercise the
// arithmetic even on a chip whose SysTick counts down.
#[cfg(any(
    test,
    all(
        target_arch = "riscv32",
        any(
            all(feature = "time-driver-systick", not(systick_downcounter)),
            feature = "time-driver-tmr0",
            feature = "time-driver-tmr1",
            feature = "time-driver-tmr2",
            feature = "time-driver-tmr3"
        )
    )
))]
mod reload_math;
#[cfg(all(
    target_arch = "riscv32",
    any(
        all(feature = "time-driver-systick", not(systick_downcounter)),
        feature = "time-driver-tmr0",
        feature = "time-driver-tmr1",
        feature = "time-driver-tmr2",
        feature = "time-driver-tmr3"
    )
))]
mod reload_timer;

#[cfg(not(any(
    feature = "time-driver-systick",
    feature = "time-driver-tmr0",
    feature = "time-driver-tmr1",
    feature = "time-driver-tmr2",
    feature = "time-driver-tmr3"
)))]
compile_error!(
    "the `embassy` feature needs exactly one time driver: enable `time-driver-systick` (the default) \
     or one of `time-driver-tmr0` … `time-driver-tmr3`"
);

#[cfg(all(
    feature = "time-driver-systick",
    any(
        feature = "time-driver-tmr0",
        feature = "time-driver-tmr1",
        feature = "time-driver-tmr2",
        feature = "time-driver-tmr3"
    )
))]
compile_error!("enable only one time driver: `time-driver-systick` or a single `time-driver-tmr*`");

// Enumerating the pairs is the only stable way to say "at most one of these
// four"; `cfg` has no counting.
#[cfg(any(
    all(feature = "time-driver-tmr0", feature = "time-driver-tmr1"),
    all(feature = "time-driver-tmr0", feature = "time-driver-tmr2"),
    all(feature = "time-driver-tmr0", feature = "time-driver-tmr3"),
    all(feature = "time-driver-tmr1", feature = "time-driver-tmr2"),
    all(feature = "time-driver-tmr1", feature = "time-driver-tmr3"),
    all(feature = "time-driver-tmr2", feature = "time-driver-tmr3"),
))]
compile_error!("enable only one `time-driver-tmr*` feature");

// `build.rs` emits one cfg per TMR the die has; naming a missing one would
// otherwise fail with a bare `cannot find value TMRn`.
#[cfg(all(feature = "time-driver-tmr1", not(tmr1)))]
compile_error!("time-driver-tmr1: this chip has no TMR1");
#[cfg(all(feature = "time-driver-tmr2", not(tmr2)))]
compile_error!("time-driver-tmr2: this chip has no TMR2");
#[cfg(all(feature = "time-driver-tmr3", not(tmr3)))]
compile_error!("time-driver-tmr3: this chip has no TMR3");

// The V3A SysTick counts down, so the shared up-counter driver is wrong there.
// Select the down-counter implementation from the capability cfg.
#[cfg(all(target_arch = "riscv32", feature = "time-driver-systick", systick_downcounter))]
#[path = "time_driver_systick_v3a.rs"]
pub mod time_driver_impl;

#[cfg(all(target_arch = "riscv32", feature = "time-driver-systick", not(systick_downcounter)))]
#[path = "time_driver_systick.rs"]
pub mod time_driver_impl;

// `not(time-driver-systick)` only suppresses a duplicate `time_driver_impl` when
// both kinds are enabled — that case is already reported by the `compile_error!`
// above, and letting this module through too would bury it under `E0428`.
#[cfg(all(
    target_arch = "riscv32",
    not(feature = "time-driver-systick"),
    any(
        feature = "time-driver-tmr0",
        all(feature = "time-driver-tmr1", tmr1),
        all(feature = "time-driver-tmr2", tmr2),
        all(feature = "time-driver-tmr3", tmr3)
    )
))]
#[path = "time_driver_tmr.rs"]
pub mod time_driver_impl;

/// Priority given to the time driver's interrupt.
///
/// **On V3C only bits `[7:5]` of `PFIC_IPRIORx` are implemented**, and the
/// *QingKeV3 Processor Manual* states that the lower the value, the higher the
/// priority. So there are eight usable levels, 0…7, and `P8 = 0x80` is level 4:
/// mid-range, able to preempt ordinary work rather than the least urgent.
///
/// `qingke::interrupt::Priority` names 16 steps of `0x10`, but on this core each
/// pair (P0/P1, P2/P3, …) maps to the same hardware level. Do not read a 16-step
/// ordering into it; only the top three bits survive.
///
/// Preemption additionally requires nesting to be enabled: `PFIC_CFGR.NESTCTRL`
/// controls it and `CSR 0xBC1.NEST_LVL` bounds the depth. qingke-rt's V3C
/// startup sets `NEST_LVL = 1`, i.e. one level.
#[cfg(target_arch = "riscv32")]
pub(crate) const TIME_DRIVER_PRIORITY: qingke::interrupt::Priority = qingke::interrupt::Priority::P8;

/// Enable global interrupts and make them wake the core from `wfi`.
///
/// On V3C the authoritative register is `gintenr` (CSR 0x800), which `corecfgr`'s
/// `IE_REMAP_EN` maps onto `mstatus.MIE`/`MPIE`. qingke-rt's V3C startup leaves
/// it clear, so an interrupt handler never runs until this is written. WCH's own
/// `startup_CH585.S` does the equivalent with `mstatus = 0x88`.
///
/// `SEVONPEND` (bit 4) matters just as much: QingKe executes `wfi` as `wfe`
/// whenever `PFIC_SCTLR.WFITOWFE` is set, and `qingke-rt` sets that. A `wfe`
/// wakes on an *event*, not on a pending interrupt, so an alarm raised while the
/// executor sleeps inside a critical section (`mstatus.MIE` clear) posts nothing
/// and the core stays asleep until some unrelated wake-up. Measured cost: 8–25 ms
/// per alarm, i.e. a 500 ms `Timer` completing in 510–627 ms. With `SEVONPEND`
/// the same timer is 501.9 ms.
///
/// Shared by both drivers; called from their `init`.
#[cfg(target_arch = "riscv32")]
pub(crate) fn enable_interrupts() {
    // `PFIC.sctlr()` also carries `SETEVENT` (bit 5), which the PAC marks as
    // write-only. A `modify()` would read that bit back and write it, so the
    // field is set directly instead: read, OR in just this bit, write.
    let sctlr = pac::PFIC.sctlr().read();
    let mut new = sctlr;
    new.set_sevonpend(true);
    pac::PFIC.sctlr().write_value(new);

    // QingKe V3A has no GINTENR CSR; its global interrupt bit is
    // `mstatus.MIE`. V3C, V4A, and V4C use CSR 0x800.
    #[cfg(any(ch569, ch572, ch573))]
    unsafe {
        core::arch::asm!("csrs mstatus, {}", const 0x8);
    }
    #[cfg(not(any(ch569, ch572, ch573)))]
    unsafe {
        qingke::register::gintenr::write(0x08)
    };
}
