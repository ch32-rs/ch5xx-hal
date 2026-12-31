#[cfg(ch573)]
#[test]
fn ch573_has_no_alternate_pwm_pins() {
    use crate::peripherals::{PA6, PA7, PB1, PB2, PB3, PWMX};
    use crate::pwm::PwmPin;

    // Any accidental PwmPin impl makes the corresponding pair of impls overlap.
    #[allow(dead_code)]
    trait Check {}
    impl<T: PwmPin<PWMX>> Check for T {}
    impl Check for PA6 {}
    impl Check for PA7 {}
    impl Check for PB1 {}
    impl Check for PB2 {}
    impl Check for PB3 {}
}
