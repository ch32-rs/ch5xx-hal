// TODO: replace with embassy-hal-internal

pub mod drop;

/// Read the free-running 64-bit cycle counter on an RV32 core.
#[cfg(target_arch = "riscv32")]
pub(crate) fn cycles() -> u64 {
    let high: u32;
    let low: u32;
    unsafe {
        core::arch::asm!(
            "1:",
            "csrr {high}, 0xC80",
            "csrr {low}, 0xC00",
            "csrr {check}, 0xC80",
            "bne {high}, {check}, 1b",
            high = out(reg) high,
            low = out(reg) low,
            check = out(reg) _,
        );
    }
    (u64::from(high) << 32) | u64::from(low)
}

#[cfg(not(target_arch = "riscv32"))]
pub(crate) fn cycles() -> u64 {
    panic!("the cycle counter requires a CH5xx target");
}
