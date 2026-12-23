const RTC_HZ: u32 = 32_768;

pub(super) fn calibration_sample(ticks: u32, rtc_delta: u16) -> u32 {
    let rtc_delta = u32::from(rtc_delta);
    // Preserve the truncation of the wide calculation if a sample spans an RTC wrap.
    let whole = (ticks / rtc_delta).wrapping_mul(RTC_HZ);
    let fraction = ticks % rtc_delta * RTC_HZ / rtc_delta;
    whole.wrapping_add(fraction)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_wide_calculation_including_wrapped_samples() {
        for rtc_delta in 4096..=u16::MAX {
            for ticks in [0, 666_666, 9_750_000, 633_750_000, u32::MAX] {
                let reference = u64::from(ticks) * u64::from(RTC_HZ) / u64::from(rtc_delta);
                assert_eq!(calibration_sample(ticks, rtc_delta), reference as u32);
            }
        }
    }
}
