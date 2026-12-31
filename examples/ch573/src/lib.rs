#![no_std]

/// The RTC resets its sub-day count at midnight.
pub fn rtc_elapsed(start: u32, end: u32) -> u32 {
    const DAY: u32 = 86_400 * 32_768;
    if end < start {
        (DAY - start) + end
    } else {
        end - start
    }
}
