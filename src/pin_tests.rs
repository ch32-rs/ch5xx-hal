#[cfg(ch573)]
#[test]
fn ch573_spi0_remap() {
    use crate::peripherals::{PB13, PB14, PB15, SPI0};
    use crate::spi::{MisoPin, MosiPin, SckPin};

    fn check<S: SckPin<SPI0, 1>, O: MosiPin<SPI0, 1>, I: MisoPin<SPI0, 1>>() {}
    check::<PB13, PB14, PB15>();
}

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

#[cfg(any(ch581, ch582, ch583, ch584, ch585, ch592, ch595))]
#[test]
fn alternate_pwm_channels() {
    use crate::peripherals::{PA6, PA7, PB1, PB2, PB3, PWMX};
    use crate::pwm::PwmPin;

    fn check<P: PwmPin<PWMX>>(index: u8) {
        assert_eq!(P::INDEX, index);
        assert_eq!(P::REMAP, Some(true));
    }
    check::<PA6>(0);
    check::<PA7>(1);
    check::<PB1>(3);
    check::<PB2>(4);
    check::<PB3>(5);
}
