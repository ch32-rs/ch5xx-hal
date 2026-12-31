//! CH585/CH584 hardware NFC-A reader (PCD) driver.
//!
//! The `NFC` block at `0x4000_E000` contains a complete ISO/IEC 14443-A reader:
//! 13.56 MHz carrier, Modified Miller TX and Manchester RX engines, an 8-word
//! FIFO and a hardware RX timeout, all driven from `NFC_IRQn`.
//!
//! `Pcd::transceive` and `Pcd::transceive_raw` (feature `embassy`) wait for
//! the answer asynchronously; their `blocking_` versions busy-wait. The
//! card operations built on them ([`Pcd::activate`], [`Pcd::t2t_read`],
//! [`Pcd::rats`] and the ISO-DEP session) are blocking.
//!
//! # Wiring & interrupts
//!
//! The antenna is driven differentially on `PB17` (`NFC+`) / `PB16` (`NFC-`);
//! `PB9` (`NFCI`) is the receive input and `PB8` (`NFCM`) the bias node. Bind
//! `NFC` to [`InterruptHandler`]:
//!
//! ```ignore
//! ch5xx_hal::bind_interrupts!(struct Irqs {
//!     NFC => ch5xx_hal::nfc::pcd::InterruptHandler;
//! });
//! ```
//!
//! The interrupt drains the 8-word FIFO while an answer comes in (five words,
//! about 0.75 ms at 106 kbit/s, per interrupt), so enable the HAL `highcode`
//! feature (the handler then runs from SRAM) and avoid masking interrupts for
//! long stretches while the field is on. When more than eight words of an
//! answer are still to be drained at its end, the rest was lost and the
//! transfer ends with [`Error::FifoOverrun`]. Held off for about 1 ms from
//! the start of a frame, the interrupt sets `RX_EN` during the answer: with
//! an NTAG215 `READ`, that gave a parity error instead. A debugger that halts
//! the core to read memory (RTT logging through probe-rs, for one) delays the
//! interrupt the same way. Run the core from the HSE PLL, as WCH's examples
//! do.
//!
//! NFC operation needs global interrupts. `hal::init` enables them when an
//! Embassy time driver is selected; otherwise, if startup leaves them
//! disabled, enable them after constructing the driver and before the first
//! exchange: `unsafe { qingke::register::gintenr::set_enable() }`.
//!
//! # Cancellation
//!
//! Dropping a `Pcd::transceive_raw` future leaves its exchange running: on the
//! CH585, cutting a frame being sent silences the transmitter until the chip
//! resets, and cutting a reception spoils the next one. Starting another
//! exchange, [`Pcd::field_on`], [`Pcd::field_off`] and dropping the [`Pcd`]
//! first serve an exchange still in progress with a budget of 60 ms of
//! busy-wait delays, then stop the engine if it is still active.
//!
//! On WCH EVT boards `PA7` (`NFC_CTR`) switches a divider on the receive input:
//! hand it over with [`Pcd::attach_nfc_ctr`] and call [`Pcd::auto_nfc_ctr`]
//! after turning the field on.
//!
//! # Anticollision
//!
//! [`Pcd::select`] runs the cascade (4-, 7- and 10-byte UIDs) for **one** card
//! in the field, like WCH's EVT examples. Several cards answering at once show
//! up as [`Error::Parity`] / [`Error::Bcc`]; bit-oriented anticollision can be
//! built on [`Pcd::blocking_transceive_raw`] with [`RxMode::Collision`].

use core::cell::UnsafeCell;

use crate::atomic::{AtomicBool, AtomicU16, AtomicU8, Ordering};
use crate::interrupt::typelevel::{Binding, Handler, Interrupt};
use crate::nfc::iso14443_4::{fsdi_for, sfgt_us, Apdu, Ats, IsoDepLink, SessionState, ACTIVATION_FWT_US, CMD_RATS};
use crate::nfc::iso14443a::{append_crc_a, calc_odd_parity, check_odd_parity, crc_a, CMD_HLTA, CMD_REQA, CMD_WUPA};
use crate::nfc::pcd_frame::{pack_tx, rx_words, select_cascade, timeout_ticks_8fc, unpack_rx, FIFO_CHUNK, FIFO_DEPTH};
use crate::nfc::{
    configure_analog_pad, enable_clock, is_available, reconnect_pad, LpThreshold, RxGain, RxThreshold, TxDrive,
};
use crate::pac::nfc::regs;
use crate::{interrupt, pac, peripherals, Peri};

// CTRL (+0x00) bits.
const CTRL_TX_START: u8 = 0x01;
const CTRL_RESET: u8 = 0x02;
const CTRL_ANTENNA_ON: u8 = 0x04;
const CTRL_RX_WAIT: u8 = 0x08;
const CTRL_RX_EN: u8 = 0x10;
const CTRL_PCD_ENGINE: u8 = 0x20;

// INTEN (+0x01) / INTFLAG (+0x04) bits.
const IRQ_TX_DONE: u8 = 0x01;
const IRQ_RX_DONE: u8 = 0x02;
const IRQ_RX_FIFO_TH: u8 = 0x04;
const IRQ_TX_FIFO_TH: u8 = 0x08;
const IRQ_COLLISION: u8 = 0x10;
const IRQ_RX_TIMEOUT: u8 = 0x20;
const IRQ_ALL: u8 = 0x3f;

const INTEN_TX: u8 = IRQ_TX_DONE | IRQ_TX_FIFO_TH;
const INTEN_RX: u8 = IRQ_RX_DONE | IRQ_RX_FIFO_TH | IRQ_RX_TIMEOUT;

/// Shared TX/RX word buffer: 64 words = 1024 stream bits (113 bytes with parity).
const WORDS: usize = 64;

/// Maximum frame size (bytes, including 2-byte CRC_A) handled by [`Pcd`].
pub const MAX_FRAME_BYTES: usize = 64;

/// Longest RX wait the engine supports: `RX_TIMEOUT` counts `8 / fc` ticks
/// (~0.59 us, measured on a CH585M), so `0xFFFF` is 38.66 ms, the frame
/// waiting time at `FWI = 7`.
///
/// The counter starts when transmission ends and its expiry stops the
/// receiver even with the timeout interrupt masked; reloading it or re-arming
/// `RX_EN` afterwards does not resume reception (bench-verified with a 4 ms
/// NTAG `WRITE` acknowledge). One frame therefore gets one window of at most
/// this length.
pub const MAX_HW_TIMEOUT_US: u32 = 38_663;

// Transfer states (`SHARED.state`).
const ST_IDLE: u8 = 0;
const ST_SENDING: u8 = 1;
const ST_RECEIVING: u8 = 2;
const ST_DONE: u8 = 3;
const ST_COLLISION: u8 = 4;
const ST_TIMEOUT: u8 = 5;
const ST_OVERFLOW: u8 = 6;
const ST_FIFO_OVERRUN: u8 = 7;

/// Reader transfer errors.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// No answer before the hardware RX timeout.
    Timeout,
    /// The engine flagged a bit collision after `bits` received bits
    /// ([`RxMode::Collision`] only).
    Collision { bits: u16 },
    /// A received byte failed its odd-parity check.
    Parity,
    /// CRC_A mismatch.
    Crc,
    /// UID check byte (BCC) mismatch.
    Bcc,
    /// The card answered with a 4-bit NAK (value in the low nibble).
    Nak(u8),
    /// The answer has an unexpected length for the command.
    Length { bits: u16 },
    /// A frame or buffer exceeds the driver limits.
    BufferTooSmall,
    /// The answer exceeded the driver's 64-word receive buffer.
    Overflow,
    /// Part of the answer was lost: the interrupt came too late to drain the
    /// 8-word receive FIFO.
    FifoOverrun,
    /// The RF field is off; call [`Pcd::field_on`] first.
    FieldOff,
    /// The engine never completed the transfer (no `NFC` interrupt, or the
    /// interrupt is not bound/enabled).
    Stalled,
    /// The card broke the ISO/IEC 14443-4 block protocol (unexpected block,
    /// bad block number, malformed `ATS` or `WTX`).
    Protocol,
    /// The requested RX timeout exceeds [`MAX_HW_TIMEOUT_US`].
    UnsupportedTiming,
    /// The [`IsoDep`] session was invalidated after an earlier error or short
    /// response buffer; reactivate the card before exchanging more APDUs.
    SessionInvalid,
}

/// How the engine treats the answer to a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxMode {
    /// Transmit only (no answer expected), e.g. a raw `HLTA`.
    None,
    /// Receive the answer; collisions are not reported separately.
    Normal,
    /// Receive the answer and stop at the first collision ([`Error::Collision`]).
    Collision,
}

/// Received frame descriptor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    /// Bytes written to the receive buffer.
    pub bytes: usize,
    /// Received bits as counted by the engine (data + parity).
    pub bits: u16,
}

/// Reader configuration (analog front-end).
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    /// Receiver gain (`ANACTRL.REC_GAIN`, WCH default 18 dB).
    pub rx_gain: RxGain,
    /// Receiver threshold (`ANACTRL.REC_THRESHOLD`, WCH default 150 mV).
    pub rx_threshold: RxThreshold,
    /// Transmitter drive (`ANACTRL.OUT_DRV`). WCH's application note maps VDD to
    /// level: 2.4–2.6 V → 3, 2.6–3.0 V → 2, 3.0–3.4 V → 1, 3.4–3.6 V → 0.
    pub tx_drive: TxDrive,
    /// Antenna low-level detector threshold (`ANACTRL.LP_CTRL`), read back by
    /// [`Pcd::lp_status`]. The EVT BSP uses 0.5 VDD with `NFC_CTR`.
    pub lp_threshold: LpThreshold,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            rx_gain: RxGain::Db18,
            rx_threshold: RxThreshold::Mv150,
            tx_drive: TxDrive::Level1,
            lp_threshold: LpThreshold::Vdd05,
        }
    }
}

/// Identity of a selected ISO/IEC 14443-A card.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Card {
    /// Answer to request (`ATQA`, little-endian as received).
    pub atqa: [u8; 2],
    /// Raw UID storage (`uid[..uid_len]`, invariant: `uid_len` is 4, 7, or 10).
    uid: [u8; 10],
    uid_len: u8,
    /// Final select acknowledge (`SAK`): `0x00` = Type 2 Tag, `0x08` = MIFARE
    /// Classic 1K, `0x20` = ISO-DEP.
    pub sak: u8,
}

impl Card {
    /// UID bytes (4, 7, or 10 bytes).
    #[inline]
    pub fn uid_bytes(&self) -> &[u8] {
        &self.uid[..usize::from(self.uid_len)]
    }

    /// UID length in bytes (4, 7, or 10).
    #[inline]
    pub const fn uid_len(&self) -> usize {
        self.uid_len as usize
    }
}

/// State shared between the thread-mode driver and `NFC_IRQHandler`.
struct Shared {
    state: AtomicU8,
    expect_rx: AtomicBool,
    collision_irq: AtomicBool,
    tx_idx: AtomicU16,
    tx_total: AtomicU16,
    rx_idx: AtomicU16,
    rx_bits: AtomicU16,
    words: UnsafeCell<[u16; WORDS]>,
    #[cfg(feature = "embassy")]
    waker: embassy_sync::waitqueue::AtomicWaker,
}

// SAFETY: `words` is accessed by thread mode only while `state` is IDLE or a
// terminal state (`>= ST_DONE`) and `NFC` IRQ is quiesced/ignoring `words`, and
// by `on_irq` only inside `critical_section` while `state` is SENDING/RECEIVING.
unsafe impl Sync for Shared {}

static SHARED: Shared = Shared {
    state: AtomicU8::new(ST_IDLE),
    expect_rx: AtomicBool::new(false),
    collision_irq: AtomicBool::new(false),
    tx_idx: AtomicU16::new(0),
    tx_total: AtomicU16::new(0),
    rx_idx: AtomicU16::new(0),
    rx_bits: AtomicU16::new(0),
    words: UnsafeCell::new([0; WORDS]),
    #[cfg(feature = "embassy")]
    waker: embassy_sync::waitqueue::AtomicWaker::new(),
};

#[inline(always)]
fn nop() {
    #[cfg(target_arch = "riscv32")]
    unsafe {
        core::arch::asm!("nop", options(nomem, nostack, preserves_flags));
    }
}

#[inline(always)]
fn write_ctrl(v: u8) {
    pac::NFC.ctrl().write_value(regs::Ctrl(v));
}

#[inline(always)]
fn read_ctrl() -> u8 {
    pac::NFC.ctrl().read().0
}

#[inline(always)]
fn write_inten(v: u8) {
    pac::NFC.inten().write_value(regs::Inten(v));
}

/// Interrupt handler to bind to `NFC`.
pub struct InterruptHandler {
    _private: (),
}

impl Handler<interrupt::typelevel::NFC> for InterruptHandler {
    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    unsafe fn on_interrupt() {
        on_irq();
    }
}

#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline(always)]
unsafe fn on_irq() {
    critical_section::with(|_| {
        let nfc = pac::NFC;
        let raw = nfc.intflag().read().0;
        // W1C everything that was read (bit 8 is read-only).
        nfc.intflag().write_value(regs::Intflag(raw & u16::from(IRQ_ALL)));
        let flags = raw as u8;
        let s = &SHARED;

        match s.state.load(Ordering::Acquire) {
            ST_SENDING => {
                // After the end of the frame the FIFO holds what is received,
                // so words left to send (a late interrupt) are not written.
                if flags & IRQ_TX_FIFO_TH != 0 && flags & IRQ_TX_DONE == 0 {
                    // SAFETY: `state == ST_SENDING` grants exclusive access to `words`
                    // while this critical section prevents preemption or concurrent abort.
                    let words = &*s.words.get();
                    let total = s.tx_total.load(Ordering::Relaxed);
                    let mut idx = s.tx_idx.load(Ordering::Relaxed);
                    let mut n = 0;
                    while n < FIFO_CHUNK && idx < total {
                        nfc.fifo_data().write_value(words[usize::from(idx)]);
                        idx += 1;
                        n += 1;
                    }
                    s.tx_idx.store(idx, Ordering::Relaxed);
                }
                if flags & IRQ_TX_DONE != 0 {
                    let ctrl = read_ctrl() & !CTRL_TX_START;
                    if s.expect_rx.load(Ordering::Relaxed) {
                        s.rx_idx.store(0, Ordering::Relaxed);
                        s.rx_bits.store(0, Ordering::Relaxed);
                        let coll = if s.collision_irq.load(Ordering::Relaxed) {
                            IRQ_COLLISION
                        } else {
                            0
                        };
                        // With `RX_WAIT` set the engine receives on its own, so a
                        // late interrupt can find the reception already over. Its
                        // flags were cleared above with the others: end the
                        // transfer now, without turning the receiver on, or it
                        // would wait for an answer that has come and gone.
                        if flags & (IRQ_RX_DONE | IRQ_RX_TIMEOUT | coll) != 0 {
                            s.state.store(ST_RECEIVING, Ordering::Release);
                            on_rx(flags);
                        } else {
                            // INTEN before CTRL.
                            write_inten(INTEN_RX | coll);
                            s.state.store(ST_RECEIVING, Ordering::Release);
                            write_ctrl(ctrl | CTRL_RX_WAIT | CTRL_RX_EN);
                            // Late during the answer: drain what has come in.
                            on_rx(flags);
                        }
                    } else {
                        write_ctrl(ctrl);
                        finish(ST_DONE);
                    }
                }
            }
            ST_RECEIVING => on_rx(flags),
            _ => {
                // Stray flag outside a transfer: keep the source masked and never
                // touch `words`.
                write_inten(0);
            }
        }
    });
}

/// Handle the reception flags read by [`on_irq`]: drain the FIFO, and end the
/// transfer on its end, a collision (when asked for) or the receive timeout.
///
/// # Safety
///
/// Called from [`on_irq`]'s critical section with `state == ST_RECEIVING`,
/// which grants exclusive mutable access to `words`.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline(always)]
unsafe fn on_rx(flags: u8) {
    let s = &SHARED;
    let words = &mut *s.words.get();
    let done = flags & IRQ_RX_DONE != 0;
    // A collision ends the reception only when asked for (`RxMode::Collision`);
    // otherwise the reception goes on to its end.
    let collision = flags & IRQ_COLLISION != 0 && s.collision_irq.load(Ordering::Relaxed);
    let threshold = if flags & IRQ_RX_FIFO_TH != 0 { FIFO_CHUNK } else { 0 };

    if done || collision {
        let bits = pac::NFC.bit_cnt().read();
        s.rx_bits.store(bits, Ordering::Relaxed);
        let popped = usize::from(s.rx_idx.load(Ordering::Relaxed));
        let due = rx_words(usize::from(bits)).saturating_sub(popped);
        // The FIFO keeps `FIFO_DEPTH` words: more due at the end means the
        // interrupt came too late to drain it and part of the answer is lost.
        // Empty it, as the next frame is loaded into it.
        if done && due > FIFO_DEPTH {
            pop_words(words, FIFO_DEPTH);
            finish(ST_FIFO_OVERRUN);
            return;
        }
        pop_words(words, if done { due } else { due.max(threshold) });
        // A collision asked for is reported even when the frame ended with it
        // (both flags seen by a late interrupt).
        finish(if usize::from(s.rx_idx.load(Ordering::Relaxed)) > WORDS {
            ST_OVERFLOW
        } else if collision {
            ST_COLLISION
        } else {
            ST_DONE
        });
    } else {
        if threshold != 0 {
            pop_words(words, threshold);
        }
        if flags & IRQ_RX_TIMEOUT != 0 {
            finish(ST_TIMEOUT);
        }
    }
}

/// Longest exchange: a 64-byte frame sent (~5.5 ms at 106 kbit/s), the
/// longest receive timeout ([`MAX_HW_TIMEOUT_US`]), and a reception filling the
/// driver's 1024-bit buffer (~9.7 ms).
const EXCHANGE_END_WAIT_US: u32 = 60_000;

/// Never cut an exchange in progress. On the CH585, cutting a frame while it
/// is being sent leaves the transmitter unable to send until the chip resets,
/// and cutting a reception corrupts the next one. So an exchange is left to
/// run to its end (the answer, or the hardware receive timeout), as WCH's C
/// HAL does by always waiting for it. This wait also serves the exchange
/// itself, as the interrupt would, so it ends even with the interrupt masked.
/// It counts its delays up to `EXCHANGE_END_WAIT_US`; the caller then stops
/// the engine if the exchange is still active.
fn wait_exchange_end() {
    let mut delay = crate::delay::Delay;
    let mut waited = 0;
    while matches!(SHARED.state.load(Ordering::Acquire), ST_SENDING | ST_RECEIVING) && waited < EXCHANGE_END_WAIT_US {
        // SAFETY: `on_irq` runs in its own critical section and only handles
        // flags that are set, so running it from here is the same as the interrupt.
        unsafe { on_irq() };
        delay.delay_us(10);
        waited += 10;
    }
}

/// Mask `NFC_IRQn`, clear the engine's control bits, latched flags and PFIC
/// pending state, and return `SHARED.state` to `ST_IDLE`. Inside a critical
/// section.
fn stop_engine_locked() {
    interrupt::typelevel::NFC::disable();
    write_inten(0);
    write_ctrl(read_ctrl() & !(CTRL_TX_START | CTRL_RX_WAIT | CTRL_RX_EN));
    pac::NFC.intflag().write_value(regs::Intflag(u16::from(IRQ_ALL)));
    interrupt::typelevel::NFC::unpend();
    SHARED.state.store(ST_IDLE, Ordering::Release);
}

/// Let an exchange in progress end ([`wait_exchange_end`]), then stop the
/// engine ([`stop_engine_locked`]).
fn quiesce_transfer() {
    wait_exchange_end();
    critical_section::with(|_| stop_engine_locked());
}

/// Pop `n` FIFO words; words past the buffer are read and dropped, and counted
/// so the transfer ends as an overflow.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline(always)]
fn pop_words(words: &mut [u16; WORDS], n: usize) {
    let s = &SHARED;
    let nfc = pac::NFC;
    let mut idx = usize::from(s.rx_idx.load(Ordering::Relaxed));
    for _ in 0..n {
        let w = nfc.fifo_data().read();
        if idx < WORDS {
            words[idx] = w;
        }
        idx = (idx + 1).min(usize::from(u16::MAX));
    }
    s.rx_idx.store(idx as u16, Ordering::Relaxed);
}

/// End a transfer: mask the engine, stop the receiver and publish `state`.
///
/// The receiver is stopped here so a late flag cannot turn a finished transfer
/// into an error.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline(always)]
fn finish(state: u8) {
    write_inten(0);
    write_ctrl(read_ctrl() & !(CTRL_TX_START | CTRL_RX_WAIT | CTRL_RX_EN));
    SHARED.state.store(state, Ordering::Release);
    #[cfg(feature = "embassy")]
    SHARED.waker.wake();
}

/// Hardware RX timeout ticks (`8 / fc` each) for `us` microseconds, rounded
/// up and clamped to `1..=0xFFFF` (`0` expires immediately).
#[inline]
const fn timeout_ticks(us: u32) -> u16 {
    timeout_ticks_8fc(us)
}

/// Hardware NFC-A reader.
pub struct Pcd<'d> {
    _nfc: Peri<'d, peripherals::NFC>,
    _pb8: Peri<'d, peripherals::PB8>,
    _pb9: Peri<'d, peripherals::PB9>,
    _pb16: Peri<'d, peripherals::PB16>,
    _pb17: Peri<'d, peripherals::PB17>,
    nfc_ctr: Option<Peri<'d, peripherals::PA7>>,
    pa9: Option<Peri<'d, peripherals::PA9>>,
    field_on: bool,
}

impl<'d> Pcd<'d> {
    /// Claim the NFC block and its pads, enable its clock and program the
    /// analog front-end. The field stays off until [`Self::field_on`].
    ///
    /// On **CH585F / CH584F (QFN32)** packages, `PA9` is internally shorted to
    /// `PB9`; call [`Self::disconnect_qfn32_pa9`] after construction so `PA9`'s
    /// digital buffer does not load the antenna.
    pub fn new(
        nfc: Peri<'d, peripherals::NFC>,
        pb8: Peri<'d, peripherals::PB8>,
        pb9: Peri<'d, peripherals::PB9>,
        pb16: Peri<'d, peripherals::PB16>,
        pb17: Peri<'d, peripherals::PB17>,
        _irq: impl Binding<interrupt::typelevel::NFC, InterruptHandler> + 'd,
        config: Config,
    ) -> Result<Self, crate::nfc::Error> {
        if !is_available() {
            return Err(crate::nfc::Error::UnsupportedSilicon);
        }
        enable_clock();

        configure_analog_pad(1, 8); // PB8 = NFCM
        configure_analog_pad(1, 9); // PB9 = NFCI
        configure_analog_pad(1, 16); // PB16 = NFC-
        configure_analog_pad(1, 17); // PB17 = NFC+

        interrupt::typelevel::NFC::disable();
        write_inten(0);
        write_ctrl(CTRL_RESET);
        nop();
        write_ctrl(0);
        SHARED.state.store(ST_IDLE, Ordering::Release);

        let mut this = Self {
            _nfc: nfc,
            _pb8: pb8,
            _pb9: pb9,
            _pb16: pb16,
            _pb17: pb17,
            nfc_ctr: None,
            pa9: None,
            field_on: false,
        };
        this.set_config(config);
        Ok(this)
    }

    /// Reprogram the analog front-end. Also turns off the PICC load-modulation
    /// resistor a previous card-emulation session may have left enabled.
    pub fn set_config(&mut self, config: Config) {
        pac::NFC.anactrl().modify(|w| {
            w.set_rec_threshold(config.rx_threshold as u8);
            w.set_rec_gain(config.rx_gain as u8);
            w.set_picc_rsp_rs(0);
            w.set_lp_ctrl(config.lp_threshold as u8);
            w.set_out_drv(config.tx_drive as u8);
        });
    }

    /// Evaluate one step of the hardware Crypto1 combinational block at
    /// `0x4000_E018..0x4000_E020`.
    ///
    /// The write/write/read sequence is executed inside a critical section so a
    /// preempting interrupt cannot overwrite the shared LFSR registers mid-step.
    ///
    /// Returns `(lfsr_feedback, keystream_bit)`.
    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    #[inline]
    pub fn crypto1_step(&mut self, lfsr_lo: u32, lfsr_hi: u16) -> (bool, bool) {
        critical_section::with(|_| {
            let nfc = pac::NFC;
            nfc.crypto1_lfsr_l().write_value(lfsr_lo);
            nfc.crypto1_lfsr_h().write_value(lfsr_hi);
            #[cfg(target_arch = "riscv32")]
            unsafe {
                core::arch::asm!("nop", options(nomem, nostack, preserves_flags));
            }
            let out = nfc.crypto1_out().read();
            (out.feedback(), out.keystream())
        })
    }

    /// Disconnect `PA9`'s digital input buffer. Required on **CH585F / CH584F
    /// (QFN32)** packages where `PA9` and `PB9` are shorted internally.
    pub fn disconnect_qfn32_pa9(&mut self, pa9: Peri<'d, peripherals::PA9>) {
        configure_analog_pad(0, 9);
        self.pa9 = Some(pa9);
    }

    /// Hand over `PA7` (`NFC_CTR` on WCH EVT boards). It is driven low (never
    /// high) to attenuate the receive input through the board's divider.
    pub fn attach_nfc_ctr(&mut self, pa7: Peri<'d, peripherals::PA7>) {
        let g = pac::GPIO;
        critical_section::with(|_| {
            g.pa_pu().modify(|w| w.set_pa_pu(7, false));
            g.pa_pd_drv().modify(|w| w.set_pa_pd_drv(7, true));
            g.pa_clr().write(|w| w.set_pa_clr(7, true));
            g.pa_dir().modify(|w| w.set_pa_dir(7, true));
            pac::SYS.pin_in_dis().modify(|w| w.set_pa_in_dis(7, true));
        });
        self.nfc_ctr = Some(pa7);
    }

    /// Enable (`true`, `PA7` output low) or bypass (`false`, `PA7` input) the
    /// `NFC_CTR` receive attenuator. No effect without [`Self::attach_nfc_ctr`].
    pub fn set_nfc_ctr_attenuation(&mut self, attenuate: bool) {
        if self.nfc_ctr.is_none() {
            return;
        }
        let g = pac::GPIO;
        critical_section::with(|_| {
            if attenuate {
                g.pa_clr().write(|w| w.set_pa_clr(7, true));
            }
            g.pa_dir().modify(|w| w.set_pa_dir(7, attenuate));
        });
    }

    /// Apply the EVT BSP policy: bypass the attenuator when the antenna level
    /// is below the low-power threshold ([`Self::lp_status`]), enable it
    /// otherwise. Call a few milliseconds after [`Self::field_on`].
    pub fn auto_nfc_ctr(&mut self) {
        let low = self.lp_status();
        self.set_nfc_ctr_attenuation(!low);
    }

    /// Turn the 13.56 MHz carrier on (`CTRL = RESET`, `nop`, `CTRL = 0x24`).
    /// Cards need ~1 ms of field (phones up to ~5 ms) before the first command.
    pub fn field_on(&mut self) {
        quiesce_transfer();
        if self.nfc_ctr.is_some() {
            self.set_nfc_ctr_attenuation(true);
        }
        critical_section::with(|_| {
            write_ctrl(CTRL_RESET);
            nop();
            write_ctrl(CTRL_PCD_ENGINE | CTRL_ANTENNA_ON);
            pac::NFC.intflag().write_value(regs::Intflag(u16::from(IRQ_ALL)));
            interrupt::typelevel::NFC::unpend();
            SHARED.state.store(ST_IDLE, Ordering::Release);
        });
        self.field_on = true;
    }

    /// Turn the carrier off and reset the engine.
    pub fn field_off(&mut self) {
        quiesce_transfer();
        critical_section::with(|_| {
            write_ctrl(CTRL_RESET);
            nop();
            write_ctrl(0);
            pac::NFC.intflag().write_value(regs::Intflag(u16::from(IRQ_ALL)));
            interrupt::typelevel::NFC::unpend();
        });
        self.field_on = false;
    }

    /// `true` while the carrier is on.
    pub fn is_field_on(&self) -> bool {
        self.field_on
    }

    /// Raw receiver noise measurement (`REC_NOISE`).
    pub fn rec_noise(&self) -> u16 {
        pac::NFC.rec_noise().read()
    }

    /// `true` when the antenna peak is below the `lp_threshold` level
    /// (`INTFLAG.LP_STATUS`).
    pub fn lp_status(&self) -> bool {
        pac::NFC.intflag().read().lp_status()
    }

    /// Program and start one transfer. `tx_parity` holds one parity bit per
    /// full byte of `tx`.
    fn start(
        &mut self,
        tx: &[u8],
        tx_parity: &[u8],
        tx_bits: usize,
        mode: RxMode,
        timeout_us: u32,
    ) -> Result<(), Error> {
        if !self.field_on {
            return Err(Error::FieldOff);
        }
        if mode != RxMode::None && timeout_us > MAX_HW_TIMEOUT_US {
            return Err(Error::UnsupportedTiming);
        }
        // Quiesce `NFC_IRQn` and any prior transfer before touching `SHARED.words`.
        quiesce_transfer();
        let s = &SHARED;
        // SAFETY: `NFC_IRQn` is masked and `state == ST_IDLE`, so `on_irq` cannot
        // access `words`.
        let words = unsafe { &mut *s.words.get() };
        let (count, on_air) = pack_tx(tx, tx_parity, tx_bits, words).ok_or(Error::BufferTooSmall)?;

        let prefill = count.min(FIFO_DEPTH);
        // `RX_WAIT` only when an answer is expected: left set from an earlier
        // exchange, it makes the engine wait for an answer after a frame that
        // expects none, and raise `RX_TIMEOUT`.
        let go = if mode == RxMode::None {
            CTRL_TX_START
        } else {
            CTRL_TX_START | CTRL_RX_WAIT
        };

        critical_section::with(|_| {
            let nfc = pac::NFC;
            nfc.rx_timeout().write_value(timeout_ticks(timeout_us));
            nfc.bit_cnt().write_value(on_air);
            for &w in &words[..prefill] {
                nfc.fifo_data().write_value(w);
            }
            s.tx_idx.store(prefill as u16, Ordering::Relaxed);
            s.tx_total.store(count as u16, Ordering::Relaxed);
            s.rx_idx.store(0, Ordering::Relaxed);
            s.rx_bits.store(0, Ordering::Relaxed);
            s.expect_rx.store(mode != RxMode::None, Ordering::Relaxed);
            s.collision_irq.store(mode == RxMode::Collision, Ordering::Relaxed);
            s.state.store(ST_SENDING, Ordering::Release);
            nfc.intflag().write_value(regs::Intflag(u16::from(IRQ_ALL)));
            interrupt::typelevel::NFC::unpend();
            write_inten(INTEN_TX);
            write_ctrl((read_ctrl() & !(CTRL_TX_START | CTRL_RX_WAIT | CTRL_RX_EN)) | go);
            unsafe { interrupt::typelevel::NFC::enable() };
        });
        Ok(())
    }

    /// Turn a final state into a result, unpacking the answer into `rx`.
    fn collect(
        &mut self,
        state: u8,
        first_bit_offset: u8,
        rx: &mut [u8],
        rx_parity: &mut [u8],
    ) -> Result<Frame, Error> {
        let s = &SHARED;
        // Quiesce `NFC_IRQn` and move back to `ST_IDLE` before reading `words`
        // so a stray software-pended IRQ cannot race with `unpack_rx`.
        let (expect_rx, bits) = critical_section::with(|_| {
            interrupt::typelevel::NFC::disable();
            write_inten(0);
            pac::NFC.intflag().write_value(regs::Intflag(u16::from(IRQ_ALL)));
            interrupt::typelevel::NFC::unpend();
            let expect_rx = s.expect_rx.load(Ordering::Relaxed);
            let bits = if expect_rx {
                s.rx_bits.load(Ordering::Relaxed)
            } else {
                0
            };
            s.state.store(ST_IDLE, Ordering::Release);
            (expect_rx, bits)
        });
        match state {
            ST_DONE | ST_COLLISION => {
                if !expect_rx {
                    return Ok(Frame { bytes: 0, bits: 0 });
                }
                // SAFETY: `NFC_IRQn` is masked and `state == ST_IDLE`, so the
                // interrupt will not touch `words`.
                let words = unsafe { &*s.words.get() };
                let bytes = unpack_rx(words, bits, first_bit_offset, rx, rx_parity).ok_or(Error::BufferTooSmall)?;
                if state == ST_COLLISION {
                    Err(Error::Collision { bits })
                } else {
                    Ok(Frame { bytes, bits })
                }
            }
            ST_TIMEOUT => Err(Error::Timeout),
            ST_OVERFLOW => Err(Error::Overflow),
            ST_FIFO_OVERRUN => Err(Error::FifoOverrun),
            _ => Err(Error::Stalled),
        }
    }

    /// Exchange one frame with explicit parity bits (e.g. Crypto1-encrypted
    /// traffic) and receive mode. Blocks until the answer, the hardware RX
    /// timeout (`timeout_us`) or a software watchdog.
    #[allow(clippy::too_many_arguments)]
    pub fn blocking_transceive_raw(
        &mut self,
        tx: &[u8],
        tx_parity: &[u8],
        tx_bits: usize,
        mode: RxMode,
        first_bit_offset: u8,
        rx: &mut [u8],
        rx_parity: &mut [u8],
        timeout_us: u32,
    ) -> Result<Frame, Error> {
        self.start(tx, tx_parity, tx_bits, mode, timeout_us)?;
        // Watchdog: TX time (~9.5 us/bit) + RX timeout + longest answer + margin.
        let budget_us = timeout_us.min(40_000) + (tx_bits as u32) * 10 + 15_000;
        let mut delay = crate::delay::Delay;
        let mut waited = 0u32;
        loop {
            let st = SHARED.state.load(Ordering::Acquire);
            if st >= ST_DONE {
                return self.collect(st, first_bit_offset, rx, rx_parity);
            }
            if waited >= budget_us {
                // The exchange may still end while it is served here (see
                // `wait_exchange_end`). Then one decision: its result if it
                // ended, else it is stopped.
                wait_exchange_end();
                let st = critical_section::with(|_| {
                    let st = SHARED.state.load(Ordering::Acquire);
                    if st < ST_DONE {
                        stop_engine_locked();
                    }
                    st
                });
                if st >= ST_DONE {
                    return self.collect(st, first_bit_offset, rx, rx_parity);
                }
                return Err(Error::Stalled);
            }
            delay.delay_us(10);
            waited += 10;
        }
    }

    /// Async version of [`Self::blocking_transceive_raw`], woken by `NFC_IRQn`.
    ///
    /// Dropping the future leaves the exchange running and its answer is
    /// discarded, since on the CH585 cutting a frame being sent silences the
    /// transmitter until the chip resets, and cutting a reception spoils the
    /// next one. Before reuse, the driver serves it with a 60 ms delay budget,
    /// then stops the engine if the exchange is still active.
    ///
    /// The hardware timeout covers RX after TX completes; wrap this future with an
    /// external timer (e.g. `embassy_time::with_timeout`) if you also want a
    /// deadline in case TX completion is never signaled.
    #[cfg(feature = "embassy")]
    #[allow(clippy::too_many_arguments)]
    pub async fn transceive_raw(
        &mut self,
        tx: &[u8],
        tx_parity: &[u8],
        tx_bits: usize,
        mode: RxMode,
        first_bit_offset: u8,
        rx: &mut [u8],
        rx_parity: &mut [u8],
        timeout_us: u32,
    ) -> Result<Frame, Error> {
        self.start(tx, tx_parity, tx_bits, mode, timeout_us)?;
        let st = core::future::poll_fn(|cx| {
            SHARED.waker.register(cx.waker());
            let st = SHARED.state.load(Ordering::Acquire);
            if st >= ST_DONE {
                core::task::Poll::Ready(st)
            } else {
                core::task::Poll::Pending
            }
        })
        .await;
        self.collect(st, first_bit_offset, rx, rx_parity)
    }

    /// Exchange one frame: odd parity is computed for every full byte of `tx`
    /// (`tx_bits` data bits), and the answer is unpacked into `rx` /
    /// `rx_parity` (parity is not checked here).
    pub fn blocking_transceive(
        &mut self,
        tx: &[u8],
        tx_bits: usize,
        rx: &mut [u8],
        rx_parity: &mut [u8],
        timeout_us: u32,
    ) -> Result<Frame, Error> {
        let mut par = [0u8; MAX_FRAME_BYTES];
        let full = tx_bits / 8;
        if full > MAX_FRAME_BYTES || tx.len() < full {
            return Err(Error::BufferTooSmall);
        }
        calc_odd_parity(&tx[..full], &mut par[..full]);
        self.blocking_transceive_raw(tx, &par[..full], tx_bits, RxMode::Normal, 0, rx, rx_parity, timeout_us)
    }

    /// Async version of [`Self::blocking_transceive`].
    #[cfg(feature = "embassy")]
    pub async fn transceive(
        &mut self,
        tx: &[u8],
        tx_bits: usize,
        rx: &mut [u8],
        rx_parity: &mut [u8],
        timeout_us: u32,
    ) -> Result<Frame, Error> {
        let mut par = [0u8; MAX_FRAME_BYTES];
        let full = tx_bits / 8;
        if full > MAX_FRAME_BYTES || tx.len() < full {
            return Err(Error::BufferTooSmall);
        }
        calc_odd_parity(&tx[..full], &mut par[..full]);
        self.transceive_raw(tx, &par[..full], tx_bits, RxMode::Normal, 0, rx, rx_parity, timeout_us)
            .await
    }

    /// Transceive and require exactly `expect_bytes` parity-checked bytes
    /// (`9 * expect_bytes` bits). A 4-bit answer is reported as [`Error::Nak`].
    fn exchange(&mut self, tx: &[u8], rx: &mut [u8], expect_bytes: usize, timeout_us: u32) -> Result<(), Error> {
        let mut par = [0u8; MAX_FRAME_BYTES];
        let f = self.blocking_transceive(tx, tx.len() * 8, rx, &mut par, timeout_us)?;
        if f.bits == 4 {
            return Err(Error::Nak(rx[0] & 0x0f));
        }
        if usize::from(f.bits) != expect_bytes * 9 {
            return Err(Error::Length { bits: f.bits });
        }
        if !check_odd_parity(&rx[..expect_bytes], &par[..expect_bytes]) {
            return Err(Error::Parity);
        }
        Ok(())
    }

    fn short_frame(&mut self, cmd: u8) -> Result<[u8; 2], Error> {
        let mut rx = [0u8; 4];
        let mut par = [0u8; 4];
        // 200 us, as in WCH's BSP.
        let f = self.blocking_transceive_raw(&[cmd], &[], 7, RxMode::Normal, 0, &mut rx, &mut par, 200)?;
        if f.bits != 18 {
            return Err(Error::Length { bits: f.bits });
        }
        if !check_odd_parity(&rx[..2], &par[..2]) {
            return Err(Error::Parity);
        }
        Ok([rx[0], rx[1]])
    }

    /// Send `REQA` (idle cards only) and return the `ATQA`.
    pub fn reqa(&mut self) -> Result<[u8; 2], Error> {
        self.short_frame(CMD_REQA)
    }

    /// Send `WUPA` (idle and halted cards) and return the `ATQA`.
    pub fn wupa(&mut self) -> Result<[u8; 2], Error> {
        self.short_frame(CMD_WUPA)
    }

    /// Run anticollision + select over all cascade levels for the single card
    /// in the field. Call after [`Self::reqa`] / [`Self::wupa`]; the returned
    /// card carries `atqa = [0, 0]` (see [`Self::activate`]).
    pub fn select(&mut self) -> Result<Card, Error> {
        // 10 ms per exchange, as in WCH's BSP.
        let sel = select_cascade(
            |tx, rx, expect| self.exchange(tx, rx, expect, 10_000),
            || Error::Bcc,
            || Error::Crc,
            || Error::Protocol,
        )?;
        Ok(Card {
            atqa: [0; 2],
            uid: sel.uid,
            uid_len: sel.uid_len,
            sak: sel.sak,
        })
    }

    /// `WUPA` (if `wakeup`) or `REQA`, then [`Self::select`].
    pub fn activate(&mut self, wakeup: bool) -> Result<Card, Error> {
        let atqa = if wakeup { self.wupa()? } else { self.reqa()? };
        let mut card = self.select()?;
        card.atqa = atqa;
        Ok(card)
    }

    /// Send `HLTA`. A halted card does not answer, so a timeout is success.
    pub fn hlta(&mut self) -> Result<(), Error> {
        let mut cmd = [CMD_HLTA, 0x00, 0, 0];
        append_crc_a(&mut cmd, 2);
        let mut rx = [0u8; 4];
        let mut par = [0u8; 4];
        match self.blocking_transceive(&cmd, 32, &mut rx, &mut par, 1_000) {
            Err(Error::Timeout) => Ok(()),
            Err(e) => Err(e),
            Ok(f) => Err(Error::Length { bits: f.bits }),
        }
    }

    /// Type 2 Tag `READ`: 16 bytes (pages `page..page + 4`, wrapping).
    pub fn t2t_read(&mut self, page: u8) -> Result<[u8; 16], Error> {
        let mut cmd = [0x30, page, 0, 0];
        append_crc_a(&mut cmd, 2);
        let mut rx = [0u8; 20];
        self.exchange(&cmd, &mut rx, 18, 5_000)?;
        if crc_a(&rx[..18]) != 0 {
            return Err(Error::Crc);
        }
        let mut out = [0u8; 16];
        out.copy_from_slice(&rx[..16]);
        Ok(out)
    }

    /// Type 2 Tag `WRITE` of one 4-byte page; succeeds on the 4-bit ACK.
    pub fn t2t_write(&mut self, page: u8, data: [u8; 4]) -> Result<(), Error> {
        let mut cmd = [0xA2, page, data[0], data[1], data[2], data[3], 0, 0];
        append_crc_a(&mut cmd, 6);
        let mut rx = [0u8; 4];
        let mut par = [0u8; 4];
        // NTAG21x program time is ~4 ms.
        let f = self.blocking_transceive(&cmd, 64, &mut rx, &mut par, 10_000)?;
        match (f.bits, rx[0] & 0x0f) {
            (4, 0x0A) => Ok(()),
            (4, nak) => Err(Error::Nak(nak)),
            (bits, _) => Err(Error::Length { bits }),
        }
    }
}

impl<'d> Pcd<'d> {
    /// Frame size the reader accepts from ISO-DEP cards (`FSD`, including CRC).
    pub const FSD: usize = MAX_FRAME_BYTES;

    /// Send `RATS` to a selected card whose `SAK` has bit 5 set (ISO/IEC
    /// 14443-4 compliant) and open an ISO-DEP session (CID 0, no NAD).
    pub fn rats(&mut self) -> Result<IsoDep<'_, 'd>, Error> {
        let mut cmd = [CMD_RATS, fsdi_for(Self::FSD) << 4, 0, 0];
        append_crc_a(&mut cmd, 2);
        let mut rx = [0u8; MAX_FRAME_BYTES];
        let n = self.transceive_block(&cmd, &mut rx, ACTIVATION_FWT_US + 1_000)?;
        let state = SessionState::from_ats_bytes(&rx[..n]).ok_or(Error::Protocol)?;

        let sfgt = sfgt_us(state.ats.sfgi);
        if sfgt != 0 {
            crate::delay::Delay.delay_us(sfgt);
        }
        Ok(IsoDep { pcd: self, state })
    }
}

impl IsoDepLink for Pcd<'_> {
    type Error = Error;

    fn transceive_block(
        &mut self,
        tx_with_crc: &[u8],
        rx: &mut [u8; MAX_FRAME_BYTES],
        timeout_us: u32,
    ) -> Result<usize, Error> {
        let mut par = [0u8; MAX_FRAME_BYTES];
        let f = self.blocking_transceive(tx_with_crc, tx_with_crc.len() * 8, rx, &mut par, timeout_us)?;
        check_frame(f, rx, &par)
    }

    fn is_recoverable(err: &Error) -> bool {
        matches!(
            err,
            Error::Timeout | Error::Parity | Error::Crc | Error::Length { .. } | Error::FifoOverrun
        )
    }

    fn err_protocol() -> Error {
        Error::Protocol
    }

    fn err_timeout() -> Error {
        Error::Timeout
    }

    fn err_buffer_too_small() -> Error {
        Error::BufferTooSmall
    }

    fn err_session_invalid() -> Error {
        Error::SessionInvalid
    }
}

/// Validate a received ISO-DEP frame: fits within `FSD` (including CRC), whole
/// bytes, odd parity and CRC_A. Returns the frame length without the CRC.
fn check_frame(f: Frame, rx: &[u8], par: &[u8]) -> Result<usize, Error> {
    if f.bytes < 3 || f.bytes > MAX_FRAME_BYTES || usize::from(f.bits) != f.bytes * 9 {
        return Err(Error::Length { bits: f.bits });
    }
    if !check_odd_parity(&rx[..f.bytes], &par[..f.bytes]) {
        return Err(Error::Parity);
    }
    if crc_a(&rx[..f.bytes]) != 0 {
        return Err(Error::Crc);
    }
    Ok(f.bytes - 2)
}

/// ISO/IEC 14443-4 (ISO-DEP) session opened by [`Pcd::rats`].
///
/// [`IsoDep::exchange`] carries one APDU, handling I-block numbering, chaining
/// in both directions (frames are limited to `min(FSC, FSD)` bytes including
/// CRC), `S(WTX)` waiting time extensions, and ISO/IEC 14443-4 §7.6.5.2 block
/// recovery (`R(NAK)` for I-blocks, repeated `R(ACK)` during PICC chaining,
/// repeated `S(DESELECT)` on deselection).
///
/// Each frame gets a single hardware RX window of at most
/// [`MAX_HW_TIMEOUT_US`] (38.66 ms, the `FWT` at `FWI = 7`), which cannot be
/// extended. Up to `FWI = 7` the full `FWT` is honoured (`ΔFWT` is dropped where
/// it would exceed the window). Longer waits, from `FWI >= 8` or from an
/// `S(WTX)` whose `FWT × WTXM` is beyond the window, are served best effort:
/// the `WTX` is acknowledged and the card must answer, or request another
/// `WTX`, within the window; otherwise the exchange ends in the usual timeout
/// recovery.
pub struct IsoDep<'p, 'd> {
    pcd: &'p mut Pcd<'d>,
    state: SessionState,
}

impl<'p, 'd> IsoDep<'p, 'd> {
    /// Parsed `ATS`.
    pub fn ats(&self) -> &Ats {
        &self.state.ats
    }

    /// Raw `ATS` bytes (without CRC).
    pub fn ats_bytes(&self) -> &[u8] {
        self.state.ats_bytes()
    }

    /// Historical bytes of the `ATS`.
    pub fn historical_bytes(&self) -> &[u8] {
        self.state.historical_bytes()
    }

    /// Configure the maximum number of `S(WTX)` extensions accepted during a
    /// single [`Self::exchange`] (default: 16).
    pub fn set_max_wtx(&mut self, max_wtx: u16) {
        self.state.max_wtx = max_wtx;
    }

    /// Exchange one command APDU and write the response APDU (data + `SW1 SW2`)
    /// into `rapdu`. Returns the response length.
    ///
    /// If the exchange fails mid-flight (including [`Error::BufferTooSmall`]),
    /// the session is marked invalid so subsequent calls return
    /// [`Error::SessionInvalid`] rather than running out of sync with the card.
    pub fn exchange(&mut self, capdu: &[u8], rapdu: &mut [u8]) -> Result<usize, Error> {
        self.state.exchange(self.pcd, capdu, rapdu)
    }

    /// End the session with `S(DESELECT)`; the card returns to HALT.
    pub fn deselect(mut self) -> Result<(), Error> {
        self.state.deselect(self.pcd)
    }
}

impl Apdu for IsoDep<'_, '_> {
    type Error = Error;

    fn exchange(&mut self, capdu: &[u8], rapdu: &mut [u8]) -> Result<usize, Error> {
        IsoDep::exchange(self, capdu, rapdu)
    }
}

impl Drop for Pcd<'_> {
    fn drop(&mut self) {
        self.field_off();
        // Give the pads back as digital pins.
        for pin in [8, 9, 16, 17] {
            reconnect_pad(1, pin);
        }
        if self.pa9.is_some() {
            reconnect_pad(0, 9);
        }
        if self.nfc_ctr.is_some() {
            let g = pac::GPIO;
            critical_section::with(|_| {
                g.pa_pd_drv().modify(|w| w.set_pa_pd_drv(7, false));
                g.pa_dir().modify(|w| w.set_pa_dir(7, false));
            });
            reconnect_pad(0, 7);
        }
    }
}
