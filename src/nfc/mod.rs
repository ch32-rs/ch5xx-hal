//! NFC-A (ISO/IEC 14443-3A) peripheral support for CH585 / CH584.
//!
//! The CH585/CH584 NFC block at `0x4000_E000` combines:
//! - An analog front-end (13.56 MHz carrier, RX gain/threshold, PICC load modulation)
//! - A hardware PCD (reader) TX/RX FIFO engine (`NFC_IRQn`)
//! - A 1-cycle combinational Crypto1 LFSR/keystream evaluator (`+0x18..+0x20`)
//!
//! In **PCD (reader)** mode ([`pcd`]) the block runs the whole ISO/IEC
//! 14443-3A exchange in hardware from `NFC_IRQn`, and [`ndef`] decodes the tag
//! contents.
//!
//! In **PICC (card emulation)** mode (`picc`, enabled when neither
//! `time-driver-tmr0` nor `time-driver-tmr3` is active), the `0x4000_E000`
//! block acts as the analog front-end while `TMR0` (13.56 MHz capture +
//! circular DMA) and `TMR3` (13.56 MHz PWM + DMA) drive the Modified Miller RX
//! and Manchester TX baseband.

pub mod iso14443_4;
pub mod iso14443a;
pub mod ndef;
pub mod pcd;
pub(crate) mod pcd_frame;
#[cfg(all(not(feature = "time-driver-tmr0"), not(feature = "time-driver-tmr3"), tmr3))]
pub mod picc;
pub mod t2t;
pub mod t4t;

use crate::pac;

/// Info flash word that tells whether the die has an NFC block.
const NFC_CAPABILITY_WORD_ADDR: usize = 0x0007_F024;

/// Receiver gain in `NFC.ANACTRL.REC_GAIN`.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxGain {
    Db12 = 0,
    Db18 = 1,
    Db24 = 2,
    Db30 = 3,
}

/// Receiver threshold in `NFC.ANACTRL.REC_THRESHOLD`.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxThreshold {
    Mv100 = 0,
    Mv150 = 1,
    Mv200 = 2,
    Mv250 = 3,
}

/// Low-power antenna detector threshold in `NFC.ANACTRL.LP_CTRL`.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LpThreshold {
    Vdd05 = 0,
    Vdd06 = 1,
    Vdd07 = 2,
    Vdd08 = 3,
}

/// PCD transmitter drive level in `NFC.ANACTRL.OUT_DRV`.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TxDrive {
    Level0 = 0,
    Level1 = 1,
    Level2 = 2,
    Level3 = 3,
}

/// Errors returned by the NFC drivers.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The silicon SKU does not have an enabled NFC block (`0x0007_F024`).
    UnsupportedSilicon,
    /// `sysclk` is below 42 MHz, required for the 13.56 MHz timer clock mode.
    ClockTooSlow,
    /// DMA buffer failed alignment or SRAM-window validation.
    InvalidDmaBuffer(crate::dma::Error),
    /// A PICC session is already active.
    AlreadyRunning,
}

/// Check the factory capability word at `0x0007_F024`: a low nibble of `6` or
/// `7` means the die has no NFC block.
#[inline]
pub fn is_available() -> bool {
    let raw = unsafe { core::ptr::read_volatile(NFC_CAPABILITY_WORD_ADDR as *const u32) };
    let sku = (raw & 0x0f) as u8;
    sku != 6 && sku != 7
}

/// Enable the NFC peripheral main clock (`SYS.SAFE_CLK_CTRL.CLK_OFF_NFC = 0`).
#[allow(dead_code)]
#[inline]
pub(crate) fn enable_clock() {
    crate::rcc::with_safe_access(|| {
        pac::SYS.safe_clk_ctrl().modify(|w| w.set_clk_off_nfc(false));
    });
}

/// Configure a GPIO pad as floating analog input with its digital input buffer
/// disconnected (required on `PB8/PB9/PB16/PB17`, and `PA9` on QFN32 dies).
#[allow(dead_code)]
#[inline]
pub(crate) fn configure_analog_pad(port: u8, pin: u8) {
    let g = pac::GPIO;
    let idx = usize::from(pin);
    critical_section::with(|_| {
        if port == 0 {
            g.pa_dir().modify(|w| w.set_pa_dir(idx, false));
            g.pa_pu().modify(|w| w.set_pa_pu(idx, false));
            g.pa_pd_drv().modify(|w| w.set_pa_pd_drv(idx, false));
            pac::SYS.pin_in_dis().modify(|w| w.set_pa_in_dis(idx, true));
        } else {
            g.pb_dir().modify(|w| w.set_pb_dir(idx, false));
            g.pb_pu().modify(|w| w.set_pb_pu(idx, false));
            g.pb_pd_drv().modify(|w| w.set_pb_pd_drv(idx, false));
            if idx < 16 {
                pac::SYS.pin_in_dis().modify(|w| w.set_pbl_in_dis(idx, true));
            } else {
                pac::SYS.pin_config().modify(|w| w.set_pbh_in_dis(idx - 16, true));
            }
        }
    });
}

/// Undo [`configure_analog_pad`]: reconnect the pad's digital input buffer. Its
/// direction and pulls are already those of reset (floating input).
#[allow(dead_code)]
#[inline]
pub(crate) fn reconnect_pad(port: u8, pin: u8) {
    let idx = usize::from(pin);
    critical_section::with(|_| {
        if port == 0 {
            pac::SYS.pin_in_dis().modify(|w| w.set_pa_in_dis(idx, false));
        } else if idx < 16 {
            pac::SYS.pin_in_dis().modify(|w| w.set_pbl_in_dis(idx, false));
        } else {
            pac::SYS.pin_config().modify(|w| w.set_pbh_in_dis(idx - 16, false));
        }
    });
}
