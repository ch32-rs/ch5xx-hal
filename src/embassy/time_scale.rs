// Exact counter-tick <-> embassy-tick conversion without 64-bit division.
//
// RV32 has no 64-bit divide, so `u64` `/` and `%` call a large, slow compiler-builtins routine, and
// `now()` converts on every call. The divisions run once in `TimeScale::new`; each conversion
// afterwards is a few 32x32 multiplications. Same approach as ch32-hal's `systick_time_scale`.

/// `counts` counter ticks per `ticks` embassy ticks, in lowest terms.
#[derive(Clone, Copy)]
pub(crate) struct TimeScale {
    /// Counter to embassy ticks: x * ticks / counts, rounded down.
    to_ticks: Ratio,
    /// Embassy to counter ticks: x * counts / ticks, rounded up.
    to_counter: Ratio,
}

impl TimeScale {
    pub(crate) const fn new(clock_hz: u32, tick_hz: u64) -> Self {
        assert!(clock_hz != 0 && tick_hz != 0);
        let common = gcd(clock_hz as u64, tick_hz);
        // `counts` divides `clock_hz`, so it fits in 32 bits; `ticks` can be any width.
        let counts = long_div(0, clock_hz as u64, common).0;
        let ticks = long_div(0, tick_hz, common).0;
        Self {
            to_ticks: Ratio::new(ticks, counts),
            to_counter: Ratio::new(counts, ticks),
        }
    }

    /// Counter ticks to embassy ticks, rounded down so `now()` never runs ahead.
    pub(crate) fn ticks_from_counter(&self, count: u64) -> u64 {
        self.to_ticks.apply(count, false)
    }

    /// Counter ticks to embassy ticks, rounded up so a wait never comes back short.
    #[cfg(all(feature = "time-driver-systick", not(systick_downcounter)))]
    pub(crate) fn ticks_from_counter_ceil(&self, count: u64) -> u64 {
        self.to_ticks.apply(count, true)
    }

    /// Embassy ticks to counter ticks, rounded up so an alarm never fires early.
    pub(crate) fn counter_from_ticks(&self, ticks: u64) -> u64 {
        // `u64::MAX` is embassy's "never"; keep it as "never".
        if ticks == u64::MAX {
            return u64::MAX;
        }
        self.to_counter.apply(ticks, true)
    }
}

/// Multiplication by `numerator / denominator`, saturating at `u64::MAX`.
///
/// With `numerator = whole * denominator + part`, `x * numerator / denominator` is `x * whole`
/// plus `x * part / denominator`, which is below `x`. The latter comes from
/// `reciprocal = floor(2^64 * part / denominator)`: the high half of `x * reciprocal` is the
/// quotient or one less, and the exact remainder tells which.
#[derive(Clone, Copy)]
struct Ratio {
    whole: u64,
    /// Below `denominator` and at most the counter rate, so 32 bits are enough.
    part: u32,
    denominator: u64,
    reciprocal: u64,
}

impl Ratio {
    const fn new(numerator: u64, denominator: u64) -> Self {
        let (whole, part) = long_div(0, numerator, denominator);
        Self {
            whole,
            part: part as u32,
            denominator,
            reciprocal: if part == 0 { 0 } else { long_div(part, 0, denominator).0 },
        }
    }

    fn apply(&self, x: u64, round_up: bool) -> u64 {
        let fraction = self.fraction(x, round_up);
        if self.whole == 0 {
            return fraction;
        }
        match mul_wide(x, self.whole) {
            (0, low) => low.saturating_add(fraction),
            _ => u64::MAX,
        }
    }

    fn fraction(&self, x: u64, round_up: bool) -> u64 {
        // Integer ratios and small products need no reciprocal multiplication.
        if self.part == 0 || x == 0 {
            return 0;
        }
        if let (Ok(x), Ok(denominator)) = (u32::try_from(x), u32::try_from(self.denominator)) {
            if let Some(product) = x.checked_mul(self.part) {
                return u64::from(if round_up {
                    product.div_ceil(denominator)
                } else {
                    product / denominator
                });
            }
            if x % denominator == 0 {
                // part < denominator, so this product fits in u32.
                return u64::from(x / denominator * self.part);
            }
        }
        let mut fraction = mul_wide(x, self.reciprocal).0;
        // `x * part - fraction * denominator` is the remainder, or the remainder plus one
        // denominator: below 2^65, so its high word is 0 or 1.
        let (part_high, part_low) = mul_wide(x, u64::from(self.part));
        let (used_high, used_low) = mul_wide(fraction, self.denominator);
        let mut remainder = part_low.wrapping_sub(used_low);
        let high = part_high
            .wrapping_sub(used_high)
            .wrapping_sub(u64::from(part_low < used_low));
        if high != 0 || remainder >= self.denominator {
            fraction += 1;
            remainder = remainder.wrapping_sub(self.denominator);
        }
        if round_up && remainder != 0 {
            fraction += 1;
        }
        fraction
    }
}

/// The 128-bit product as (high, low) words, from 32x32-bit products.
fn mul_wide(a: u64, b: u64) -> (u64, u64) {
    let (a1, a0) = (a >> 32, a & 0xffff_ffff);
    let (b1, b0) = (b >> 32, b & 0xffff_ffff);
    let (low, cross_a, cross_b, high) = (a0 * b0, a1 * b0, a0 * b1, a1 * b1);
    let middle = (low >> 32) + (cross_a & 0xffff_ffff) + (cross_b & 0xffff_ffff);
    (
        high + (cross_a >> 32) + (cross_b >> 32) + (middle >> 32),
        (middle << 32) | (low & 0xffff_ffff),
    )
}

/// `(high * 2^64 + low) / divisor` and the remainder, one bit at a time. Needs `high < divisor`.
/// Out of line so the several init-time uses share one copy.
#[inline(never)]
const fn long_div(high: u64, low: u64, divisor: u64) -> (u64, u64) {
    if high == 0 && low <= u32::MAX as u64 && divisor <= u32::MAX as u64 {
        let (low, divisor) = (low as u32, divisor as u32);
        return ((low / divisor) as u64, (low % divisor) as u64);
    }
    let (mut quotient, mut remainder) = (0u64, high);
    let mut bit = 64;
    while bit > 0 {
        bit -= 1;
        // The shifted remainder needs 65 bits when the divisor is above 2^63.
        let carry = remainder >> 63;
        remainder = remainder << 1 | (low >> bit) & 1;
        quotient <<= 1;
        if carry != 0 || remainder >= divisor {
            remainder = remainder.wrapping_sub(divisor);
            quotient |= 1;
        }
    }
    (quotient, remainder)
}

/// Binary GCD: shifts and subtractions only.
const fn gcd(mut a: u64, mut b: u64) -> u64 {
    if a == 0 || b == 0 {
        return a | b;
    }
    let shift = (a | b).trailing_zeros();
    a >>= a.trailing_zeros();
    while b != 0 {
        b >>= b.trailing_zeros();
        if a > b {
            (a, b) = (b, a);
        }
        b -= a;
    }
    a << shift
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reference(x: u64, num: u64, den: u64, round_up: bool) -> u64 {
        let product = x as u128 * num as u128;
        let q = if round_up {
            product.div_ceil(den as u128)
        } else {
            product / den as u128
        };
        q.min(u64::MAX as u128) as u64
    }

    #[test]
    fn matches_wide_division() {
        // Counter rates the CH5xx can run at, against common and extreme tick rates.
        let clocks = [
            1,
            32_768,
            1_000_000,
            5_333_333,
            6_400_000,
            16_000_000,
            60_000_000,
            78_000_000,
            120_000_000,
        ];
        let tick_rates = [1, 1_000, 32_768, 1_000_000, 16_000_000, 1_000_000_000, 5_242_880_000];
        let mut seed = 0x1234_5678_9abc_def0u64;
        for &hz in &clocks {
            for &tick_hz in &tick_rates {
                let scale = TimeScale::new(hz, tick_hz);
                let edge_cases = [0, 1, 2, hz as u64, tick_hz, u32::MAX as u64, u64::MAX - 1, u64::MAX];
                let random_values = (0..200).map(|_| {
                    seed ^= seed << 13;
                    seed ^= seed >> 7;
                    seed ^= seed << 17;
                    seed >> (seed % 64)
                });
                for x in edge_cases.into_iter().chain(random_values) {
                    assert_eq!(
                        scale.ticks_from_counter(x),
                        reference(x, tick_hz, hz as u64, false),
                        "to ticks: x={x} hz={hz} tick_hz={tick_hz}"
                    );
                    assert_eq!(
                        scale.to_ticks.apply(x, true),
                        reference(x, tick_hz, hz as u64, true),
                        "to ticks, rounded up: x={x} hz={hz} tick_hz={tick_hz}"
                    );
                    if x != u64::MAX {
                        assert_eq!(
                            scale.counter_from_ticks(x),
                            reference(x, hz as u64, tick_hz, true),
                            "to counter: x={x} hz={hz} tick_hz={tick_hz}"
                        );
                    }
                }
                assert_eq!(scale.counter_from_ticks(u64::MAX), u64::MAX);
            }
        }
    }

    #[test]
    fn gcd_matches_euclid() {
        fn euclid(a: u64, b: u64) -> u64 {
            if b == 0 {
                a
            } else {
                euclid(b, a % b)
            }
        }
        for (a, b) in [
            (0, 5),
            (5, 0),
            (12, 18),
            (1, 1),
            (6_400_000, 1_000_000),
            (1 << 40, 3 << 20),
            (u64::MAX, 1 << 63),
        ] {
            assert_eq!(gcd(a, b), euclid(a, b));
        }
    }

    #[test]
    fn round_trip_never_runs_early() {
        let scale = TimeScale::new(5_333_333, 1_000_000);
        for t in [0u64, 1, 999, 1_000_000, 123_456_789_012] {
            // Rounding up to the counter and back down must not land before `t`.
            assert!(scale.ticks_from_counter(scale.counter_from_ticks(t)) >= t);
        }
    }
}
