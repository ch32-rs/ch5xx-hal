//! CH585/CH584 NFC-A PICC (card emulation) driver.
//!
//! Uses `NFC` (`0x4000_E000`) as the 13.56 MHz analog front-end, `TMR0` in
//! 13.56 MHz capture + circular DMA mode for Modified Miller RX and exact
//! ISO/IEC 14443-3A Frame Delay Time (FDT) scheduling, and `TMR3` in 13.56 MHz
//! `PWM_Times_4` + one-shot DMA mode for 848 kHz Manchester TX.
//!
//! # Wiring & interrupts
//!
//! `TMR0` and `TMR3` stay reserved for PICC for the whole program, not only
//! during a session. Bind their interrupts to [`RxInterruptHandler`] and
//! [`TxInterruptHandler`] using [`crate::bind_interrupts!`], with no other
//! handler on them, such as the timer driver's: PICC's handlers acknowledge
//! the timers' flags, and PICC sets `TMR3`'s interrupt enables.
//!
//! ```ignore
//! ch5xx_hal::bind_interrupts!(struct Irqs {
//!     TMR0 => ch5xx_hal::nfc::picc::RxInterruptHandler;
//!     TMR3 => ch5xx_hal::nfc::picc::TxInterruptHandler;
//! });
//! ```
//!
//! Since both timers are PICC's, choose `time-driver-systick` (or
//! `time-driver-tmr1` / `time-driver-tmr2`) when using Embassy.
//!
//! For reliable smartphone compatibility, enable the HAL `highcode` feature so
//! the RX/TX interrupt paths execute from SRAM without flash wait states, and
//! avoid masking interrupts for more than ~80 us.
//!
//! Card emulation needs global interrupts. `hal::init` enables them when an
//! Embassy time driver is selected; otherwise, if startup leaves them
//! disabled, enable them after constructing the driver and before starting a
//! session: `unsafe { qingke::register::gintenr::set_enable() }`.

use core::cell::UnsafeCell;
use core::marker::PhantomData;

use crate::atomic::{AtomicPtr, AtomicU8, AtomicUsize, Ordering};
use crate::interrupt::typelevel::{Binding, Handler, Interrupt};
use crate::nfc::iso14443a::{
    encode_manchester_dma, expand_manchester_raw_to_dma, MillerDecoder, MillerStep, TMR0_CONSUMED_SENTINEL,
    TMR0_IDLE_BIT, TMR0_PICC_CNT_END, TMR3_PICC_CNT_END,
};
pub use crate::nfc::t2t::{PiccHandler, PiccResponse, SyncPiccHandler};
use crate::nfc::{configure_analog_pad, enable_clock, is_available, reconnect_pad, Error, RxGain};
use crate::{interrupt, pac, peripherals, Peri};

/// Default circular capture / TX DMA buffer size in `u32` words.
pub const DEFAULT_SIGNAL_WORDS: usize = 512;
/// Default max frame size in bytes, with margin for an 18-byte T2T `READ` answer.
pub const DEFAULT_DATA_BYTES: usize = 24;

/// Target FDT countdown in 13.56 MHz cycles when the last received bit was `1`
/// (`0x4DE` = 1246 cycles ≈ 91.9 us).
const FDT_TARGET_LAST_ONE: u32 = 0x4DE;
/// Clamp threshold for already-elapsed FDT cycles (`0x4C9` = 1225 cycles).
const FDT_MAX_ELAPSED: u32 = 0x4C9;
/// Minimum remaining FDT countdown ticks when already near deadline (`0x14` = 20 cycles).
const FDT_MIN_REMAINING: u32 = 0x14;
/// FDT difference (0.5 etu = 64 cycles) subtracted when the last received bit was `0`.
const FDT_LAST_ZERO_DELTA: u32 = 0x40;
/// Upper bound on spin iterations while waiting for DMA capture or FDT match (~2 ms at 78 MHz).
const MAX_WAIT_SPINS: u32 = 16_384;

// Explicit ownership phases for the active PICC session.
const PHASE_IDLE: u8 = 0;
const PHASE_STARTING: u8 = 1;
const PHASE_RX_ARMED: u8 = 2;
const PHASE_RX_ACTIVE: u8 = 3;
const PHASE_TX_ARMED: u8 = 4;
const PHASE_TX_ACTIVE: u8 = 5;
const PHASE_STOPPING: u8 = 6;

/// Configuration for [`Picc`].
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub struct Config {
    /// Receiver analog front-end gain (WCH default: [`RxGain::Db24`]).
    pub rx_gain: RxGain,
    /// Enable the internal PICC load-modulation resistor (`ANACTRL.PICC_RSP_RS`).
    /// Must be `true` for card emulation; set `false` only for passive sniffing.
    pub load_modulation: bool,
    /// Invert `TMR3` PWM output polarity (normally `false`).
    pub invert_tx_polarity: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            rx_gain: RxGain::Db24,
            load_modulation: true,
            invert_tx_polarity: false,
        }
    }
}

/// 4-byte-aligned SRAM buffers owned by an active PICC session.
///
/// `signal_buf` is time-multiplexed between `TMR0` circular RX capture and
/// `TMR3` one-shot TX PWM DMA (they never run concurrently).
#[repr(C, align(4))]
pub struct PiccBuffers<const SIGNAL_WORDS: usize = DEFAULT_SIGNAL_WORDS, const DATA_BYTES: usize = DEFAULT_DATA_BYTES> {
    pub(crate) signal_buf: [u32; SIGNAL_WORDS],
    pub(crate) rx_data: [u8; DATA_BYTES],
    pub(crate) rx_parity: [u8; DATA_BYTES],
    pub(crate) tx_data: [u8; DATA_BYTES],
    pub(crate) tx_parity: [u8; DATA_BYTES],
}

impl<const SIGNAL_WORDS: usize, const DATA_BYTES: usize> PiccBuffers<SIGNAL_WORDS, DATA_BYTES> {
    /// Allocate zero-initialized PICC buffers (place in a `static` or stack frame
    /// that outlives the active PICC session).
    pub const fn new() -> Self {
        Self {
            signal_buf: [TMR0_CONSUMED_SENTINEL; SIGNAL_WORDS],
            rx_data: [0; DATA_BYTES],
            rx_parity: [0; DATA_BYTES],
            tx_data: [0; DATA_BYTES],
            tx_parity: [0; DATA_BYTES],
        }
    }
}

impl<const SIGNAL_WORDS: usize, const DATA_BYTES: usize> Default for PiccBuffers<SIGNAL_WORDS, DATA_BYTES> {
    fn default() -> Self {
        Self::new()
    }
}

type DispatchFn = unsafe fn(*mut (), &[u8], &[u8], u16, &mut [u8], &mut [u8], &mut [u32]) -> Option<usize>;

/// Type-erased runtime context of the active PICC session. It does not change
/// while the session runs: each ISR works on its own copy, so a stop that
/// clears the shared one never pulls it from under a running ISR.
#[derive(Clone, Copy)]
struct ActiveContext {
    signal_ptr: *mut u32,
    signal_len: usize,
    dma_beg: u32,
    dma_end: u32,
    rx_data_ptr: *mut u8,
    rx_parity_ptr: *mut u8,
    tx_data_ptr: *mut u8,
    tx_parity_ptr: *mut u8,
    data_len: usize,
    handler_ptr: *mut (),
    dispatch_fn: DispatchFn,
    reset_fn: unsafe fn(*mut ()),
    tmr3_ctrl_mod: u8,
}

struct StaticCtxSlot(UnsafeCell<Option<ActiveContext>>);
// SAFETY: Accessed only inside `critical_section::with` while transitioning
// `PHASE` out of `PHASE_IDLE` (write) and back to `PHASE_IDLE` (clear).
unsafe impl Sync for StaticCtxSlot {}

static STATIC_CTX: StaticCtxSlot = StaticCtxSlot(UnsafeCell::new(None));
static ACTIVE_CTX: AtomicPtr<ActiveContext> = AtomicPtr::new(core::ptr::null_mut());
static PHASE: AtomicU8 = AtomicU8::new(PHASE_IDLE);
/// Words of the last reply, cleared from the capture buffer once it is sent.
static LAST_TX_WORDS: AtomicUsize = AtomicUsize::new(0);

/// Reserve the session before any start callback: a session stopped from its
/// own callback finishes stopping only when that interrupt returns, and its
/// handler is in use until then.
fn reserve_session() -> Result<(), Error> {
    PHASE
        .compare_exchange(PHASE_IDLE, PHASE_STARTING, Ordering::AcqRel, Ordering::Acquire)
        .map(|_| ())
        .map_err(|_| Error::AlreadyRunning)
}

/// Read and clear `int_flag` and take the phase in one go: a higher-priority
/// interrupt that stopped this session and started another in between would
/// otherwise hand this flag to the new session. Returns the flags to handle, or
/// 0 if the phase was not `armed`.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline(always)]
fn acquire_phase(tmr: pac::tmr::TmrFull, armed: u8, active: u8) -> u8 {
    critical_section::with(|_| {
        let flags = tmr.int_flag().read().0 & 0x1f;
        if flags == 0 {
            return 0;
        }
        if PHASE
            .compare_exchange(armed, active, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            tmr.int_flag().write(|w| w.0 = flags);
            return 0;
        }
        flags
    })
}

/// Interrupt handler to bind to `TMR0` for PICC RX / FDT handling.
///
/// It must be `TMR0`'s only handler: it acknowledges `TMR0`'s flags.
pub struct RxInterruptHandler {
    _private: (),
}

/// Interrupt handler to bind to `TMR3` for PICC TX DMA completion handling.
///
/// It must be `TMR3`'s only handler: it acknowledges `TMR3`'s flags, and PICC
/// sets `TMR3`'s interrupt enables.
pub struct TxInterruptHandler {
    _private: (),
}

impl Handler<interrupt::typelevel::TMR0> for RxInterruptHandler {
    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    unsafe fn on_interrupt() {
        let flags = acquire_phase(pac::TMR0, PHASE_RX_ARMED, PHASE_RX_ACTIVE);
        if flags == 0 {
            return;
        }
        // While the phase is active a stop only defers, so the context is there to copy.
        let ptr = ACTIVE_CTX.load(Ordering::Acquire);
        if !ptr.is_null() {
            let ctx = ptr.read();
            handle_rx_irq(&ctx, flags);
        } else {
            pac::TMR0.int_flag().write(|w| w.0 = flags);
            PHASE.store(PHASE_IDLE, Ordering::Release);
        }
    }
}

impl Handler<interrupt::typelevel::TMR3> for TxInterruptHandler {
    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    unsafe fn on_interrupt() {
        let flags = acquire_phase(pac::TMR3, PHASE_TX_ARMED, PHASE_TX_ACTIVE);
        if flags == 0 {
            return;
        }
        let ptr = ACTIVE_CTX.load(Ordering::Acquire);
        if !ptr.is_null() {
            let ctx = ptr.read();
            handle_tx_irq(&ctx, flags);
        } else {
            pac::TMR3.int_flag().write(|w| w.0 = flags);
            PHASE.store(PHASE_IDLE, Ordering::Release);
        }
    }
}

/// Hardware PICC (ISO/IEC 14443-3A card emulation) driver.
pub struct Picc<'d> {
    _nfc: Peri<'d, peripherals::NFC>,
    _tmr0: Peri<'d, peripherals::TMR0>,
    _tmr3: Peri<'d, peripherals::TMR3>,
    _pb8: Peri<'d, peripherals::PB8>,
    _pb9: Peri<'d, peripherals::PB9>,
    _pb16: Peri<'d, peripherals::PB16>,
    _pb17: Peri<'d, peripherals::PB17>,
    pa9: Option<Peri<'d, peripherals::PA9>>,
    pa7: Option<Peri<'d, peripherals::PA7>>,
    config: Config,
}

impl<'d> Picc<'d> {
    /// Initialize the NFC analog pads (`PB8/PB9/PB16/PB17`), enable the NFC clock,
    /// and verify `sysclk >= 42 MHz` and silicon NFC capability.
    ///
    /// On **CH585F / CH584F (QFN32)** packages, `PA9` is internally shorted to
    /// `PB9`; call [`Self::disconnect_qfn32_pa9`] after construction so `PA9`'s
    /// digital buffer does not load the antenna.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        nfc: Peri<'d, peripherals::NFC>,
        tmr0: Peri<'d, peripherals::TMR0>,
        tmr3: Peri<'d, peripherals::TMR3>,
        pb8: Peri<'d, peripherals::PB8>,
        pb9: Peri<'d, peripherals::PB9>,
        pb16: Peri<'d, peripherals::PB16>,
        pb17: Peri<'d, peripherals::PB17>,
        _irq: impl Binding<interrupt::typelevel::TMR0, RxInterruptHandler>
            + Binding<interrupt::typelevel::TMR3, TxInterruptHandler>
            + 'd,
        config: Config,
    ) -> Result<Self, Error> {
        if !is_available() {
            return Err(Error::UnsupportedSilicon);
        }
        if crate::rcc::clocks().sysclk.0 < 42_000_000 {
            return Err(Error::ClockTooSlow);
        }
        if PHASE.load(Ordering::Acquire) != PHASE_IDLE {
            return Err(Error::AlreadyRunning);
        }

        enable_clock();

        // Float all four NFC pads and disconnect their digital input buffers.
        configure_analog_pad(1, 8); // PB8 = NFCM
        configure_analog_pad(1, 9); // PB9 = NFCI
        configure_analog_pad(1, 16); // PB16 = NFC-
        configure_analog_pad(1, 17); // PB17 = NFC+

        Ok(Self {
            _nfc: nfc,
            _tmr0: tmr0,
            _tmr3: tmr3,
            _pb8: pb8,
            _pb9: pb9,
            _pb16: pb16,
            _pb17: pb17,
            pa9: None,
            pa7: None,
            config,
        })
    }

    /// Disconnect `PA9`'s digital input buffer. Required on **CH585F / CH584F (QFN32)**
    /// packages where `PA9` and `PB9` are shorted internally.
    pub fn disconnect_qfn32_pa9(&mut self, pa9: Peri<'d, peripherals::PA9>) {
        configure_analog_pad(0, 9);
        self.pa9 = Some(pa9);
    }

    /// Disconnect `PA7`'s digital input buffer (recommended on WCH EVT boards
    /// where `PA7` is routed to the `NFC_CTR` divider).
    pub fn disconnect_nfc_ctr_pa7(&mut self, pa7: Peri<'d, peripherals::PA7>) {
        configure_analog_pad(0, 7);
        self.pa7 = Some(pa7);
    }

    /// Run a scoped PICC emulation session.
    ///
    /// While `body` executes, `TMR0` and `TMR3` interrupts automatically decode
    /// incoming ISO 14443-3A frames and transmit replies via `handler`. When
    /// `body` returns (or on drop), the AFE, timers, and DMA are stopped cleanly.
    pub fn run<H, R, const SIGNAL_WORDS: usize, const DATA_BYTES: usize>(
        &mut self,
        handler: &mut H,
        buffers: &mut PiccBuffers<SIGNAL_WORDS, DATA_BYTES>,
        body: impl FnOnce() -> R,
    ) -> Result<R, Error>
    where
        H: PiccHandler + Send,
    {
        let desc = crate::dma::Descriptor::new(buffers.signal_buf.as_ptr() as usize, SIGNAL_WORDS)
            .map_err(Error::InvalidDmaBuffer)?;

        reserve_session()?;
        buffers.signal_buf.fill(TMR0_CONSUMED_SENTINEL);
        handler.on_reset();

        let tmr3_ctrl_mod = (((!self.config.invert_tx_polarity) as u8) << 4)
            | (1 << 6) // PWM_Times_4
            | (1 << 5) // FREQ_13_56
            | (1 << 2); // COUNT_EN

        let mut ctx = ActiveContext {
            signal_ptr: buffers.signal_buf.as_mut_ptr(),
            signal_len: SIGNAL_WORDS,
            dma_beg: desc.start,
            dma_end: desc.end,
            rx_data_ptr: buffers.rx_data.as_mut_ptr(),
            rx_parity_ptr: buffers.rx_parity.as_mut_ptr(),
            tx_data_ptr: buffers.tx_data.as_mut_ptr(),
            tx_parity_ptr: buffers.tx_parity.as_mut_ptr(),
            data_len: DATA_BYTES,
            handler_ptr: (handler as *mut H).cast(),
            dispatch_fn: dispatch_handler::<H>,
            reset_fn: reset_handler::<H>,
            tmr3_ctrl_mod,
        };

        critical_section::with(|_| {
            LAST_TX_WORDS.store(0, Ordering::Relaxed);
            ACTIVE_CTX.store(&mut ctx as *mut ActiveContext, Ordering::Release);
            start_hardware(&self.config, &ctx);
            PHASE.store(PHASE_RX_ARMED, Ordering::Release);
        });

        let _guard = SessionGuard { _marker: PhantomData };

        let result = body();
        Ok(result)
    }
}

impl Picc<'static> {
    /// Start a PICC emulation session backed by `'static` handler & buffers.
    ///
    /// Consumes `self` (which must own `'static` peripherals) and returns a
    /// [`PiccSession`] RAII handle that keeps PICC running across Embassy
    /// `.await` points and stops all hardware cleanly when dropped or stopped
    /// via [`PiccSession::stop`]. The handler and the buffers stay borrowed for
    /// `'static`: `stop` returns only the driver.
    pub fn start_static<H, const SIGNAL_WORDS: usize, const DATA_BYTES: usize>(
        self,
        handler: &'static mut H,
        buffers: &'static mut PiccBuffers<SIGNAL_WORDS, DATA_BYTES>,
    ) -> Result<PiccSession, Error>
    where
        H: PiccHandler + Send,
    {
        let desc = crate::dma::Descriptor::new(buffers.signal_buf.as_ptr() as usize, SIGNAL_WORDS)
            .map_err(Error::InvalidDmaBuffer)?;

        reserve_session()?;
        buffers.signal_buf.fill(TMR0_CONSUMED_SENTINEL);
        handler.on_reset();

        let tmr3_ctrl_mod = (((!self.config.invert_tx_polarity) as u8) << 4)
            | (1 << 6) // PWM_Times_4
            | (1 << 5) // FREQ_13_56
            | (1 << 2); // COUNT_EN

        let ctx = ActiveContext {
            signal_ptr: buffers.signal_buf.as_mut_ptr(),
            signal_len: SIGNAL_WORDS,
            dma_beg: desc.start,
            dma_end: desc.end,
            rx_data_ptr: buffers.rx_data.as_mut_ptr(),
            rx_parity_ptr: buffers.rx_parity.as_mut_ptr(),
            tx_data_ptr: buffers.tx_data.as_mut_ptr(),
            tx_parity_ptr: buffers.tx_parity.as_mut_ptr(),
            data_len: DATA_BYTES,
            handler_ptr: (handler as *mut H).cast(),
            dispatch_fn: dispatch_handler::<H>,
            reset_fn: reset_handler::<H>,
            tmr3_ctrl_mod,
        };

        critical_section::with(|_| {
            LAST_TX_WORDS.store(0, Ordering::Relaxed);
            unsafe {
                let slot = &mut *STATIC_CTX.0.get();
                *slot = Some(ctx);
                let p = slot.as_mut().unwrap() as *mut ActiveContext;
                ACTIVE_CTX.store(p, Ordering::Release);
                start_hardware(&self.config, &*p);
            }
            PHASE.store(PHASE_RX_ARMED, Ordering::Release);
        });

        Ok(PiccSession { picc: Some(self) })
    }

    /// Start a PICC emulation session backed by a shared (`Sync`) `'static`
    /// handler such as [`crate::nfc::t2t::Type2Tag`].
    ///
    /// This allows Embassy tasks to safely hold `&'static Type2Tag` and read or
    /// update NDEF content concurrently while PICC runs in `TMR0`/`TMR3` ISRs.
    /// The buffers stay borrowed for `'static`: `stop` returns only the driver,
    /// and the handler stays usable through its shared reference.
    pub fn start_shared<H, const SIGNAL_WORDS: usize, const DATA_BYTES: usize>(
        self,
        handler: &'static H,
        buffers: &'static mut PiccBuffers<SIGNAL_WORDS, DATA_BYTES>,
    ) -> Result<PiccSession, Error>
    where
        H: SyncPiccHandler,
    {
        let desc = crate::dma::Descriptor::new(buffers.signal_buf.as_ptr() as usize, SIGNAL_WORDS)
            .map_err(Error::InvalidDmaBuffer)?;

        reserve_session()?;
        buffers.signal_buf.fill(TMR0_CONSUMED_SENTINEL);
        handler.on_reset_sync();

        let tmr3_ctrl_mod = (((!self.config.invert_tx_polarity) as u8) << 4)
            | (1 << 6) // PWM_Times_4
            | (1 << 5) // FREQ_13_56
            | (1 << 2); // COUNT_EN

        let ctx = ActiveContext {
            signal_ptr: buffers.signal_buf.as_mut_ptr(),
            signal_len: SIGNAL_WORDS,
            dma_beg: desc.start,
            dma_end: desc.end,
            rx_data_ptr: buffers.rx_data.as_mut_ptr(),
            rx_parity_ptr: buffers.rx_parity.as_mut_ptr(),
            tx_data_ptr: buffers.tx_data.as_mut_ptr(),
            tx_parity_ptr: buffers.tx_parity.as_mut_ptr(),
            data_len: DATA_BYTES,
            handler_ptr: (handler as *const H as *mut H).cast(),
            dispatch_fn: dispatch_sync_handler::<H>,
            reset_fn: reset_sync_handler::<H>,
            tmr3_ctrl_mod,
        };

        critical_section::with(|_| {
            LAST_TX_WORDS.store(0, Ordering::Relaxed);
            unsafe {
                let slot = &mut *STATIC_CTX.0.get();
                *slot = Some(ctx);
                let p = slot.as_mut().unwrap() as *mut ActiveContext;
                ACTIVE_CTX.store(p, Ordering::Release);
                start_hardware(&self.config, &*p);
            }
            PHASE.store(PHASE_RX_ARMED, Ordering::Release);
        });

        Ok(PiccSession { picc: Some(self) })
    }
}

/// Give the pads back as digital pins. A session is never running here: `run`
/// ends its own, and a [`PiccSession`] stops before it drops its `Picc`.
impl Drop for Picc<'_> {
    fn drop(&mut self) {
        for pin in [8, 9, 16, 17] {
            reconnect_pad(1, pin);
        }
        if self.pa9.is_some() {
            reconnect_pad(0, 9);
        }
        if self.pa7.is_some() {
            reconnect_pad(0, 7);
        }
    }
}

/// Active RAII handle returned by [`Picc::start_static`] or [`Picc::start_shared`].
/// Dropping (or calling [`Self::stop`]) stops PICC interrupts, timers, DMA, and
/// the NFC analog front-end.
#[must_use = "dropping the session stops card emulation"]
pub struct PiccSession {
    picc: Option<Picc<'static>>,
}

impl PiccSession {
    /// Stop the active PICC session and return the owned [`Picc`] driver.
    pub fn stop(mut self) -> Picc<'static> {
        stop_hardware_and_clear_ctx();
        self.picc.take().unwrap()
    }
}

impl Drop for PiccSession {
    fn drop(&mut self) {
        if self.picc.is_some() {
            stop_hardware_and_clear_ctx();
        }
    }
}

struct SessionGuard<'a> {
    _marker: PhantomData<&'a mut ActiveContext>,
}

impl Drop for SessionGuard<'_> {
    fn drop(&mut self) {
        stop_hardware_and_clear_ctx();
    }
}

#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
unsafe fn dispatch_handler<H: PiccHandler>(
    handler: *mut (),
    rx_data: &[u8],
    rx_parity: &[u8],
    rx_bits: u16,
    tx_data: &mut [u8],
    tx_parity: &mut [u8],
    dma_out: &mut [u32],
) -> Option<usize> {
    let h = &mut *(handler as *mut H);
    match h.on_frame(rx_data, rx_parity, rx_bits, tx_data, tx_parity) {
        PiccResponse::None => None,
        PiccResponse::Bits(bits) => encode_manchester_dma(tx_data, tx_parity, bits as usize, dma_out),
        PiccResponse::PreEncoded(raw) => expand_manchester_raw_to_dma(raw, dma_out),
    }
}

unsafe fn reset_handler<H: PiccHandler>(handler: *mut ()) {
    (*(handler as *mut H)).on_reset();
}

#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
unsafe fn dispatch_sync_handler<H: SyncPiccHandler>(
    handler: *mut (),
    rx_data: &[u8],
    rx_parity: &[u8],
    rx_bits: u16,
    tx_data: &mut [u8],
    tx_parity: &mut [u8],
    dma_out: &mut [u32],
) -> Option<usize> {
    let h = &*(handler as *const H);
    match h.on_frame_isr(rx_data, rx_parity, rx_bits, tx_data, tx_parity) {
        PiccResponse::None => None,
        PiccResponse::Bits(bits) => encode_manchester_dma(tx_data, tx_parity, bits as usize, dma_out),
        PiccResponse::PreEncoded(raw) => expand_manchester_raw_to_dma(raw, dma_out),
    }
}

unsafe fn reset_sync_handler<H: SyncPiccHandler>(handler: *mut ()) {
    (*(handler as *const H)).on_reset_sync();
}

fn start_hardware(config: &Config, ctx: &ActiveContext) {
    let nfc = pac::NFC;
    let tmr0 = pac::TMR0;
    let tmr3 = pac::TMR3;

    // 1. Configure NFC AFE in PICC mode.
    nfc.ctrl().write(|w| w.set_reset(true));
    #[cfg(target_arch = "riscv32")]
    unsafe {
        core::arch::asm!("nop", options(nomem, nostack, preserves_flags));
    }
    nfc.ctrl().write(|w| {
        w.set_picc_mode(true);
        w.set_rx_wait(true);
    });
    nfc.anactrl().modify(|w| {
        w.set_rec_gain(config.rx_gain as u8);
        w.set_picc_rsp_rs(if config.load_modulation { 0x03 } else { 0x00 });
    });

    // 2. Configure TMR3 for 13.56 MHz PWM_Times_4 + DMA TX (idle until FDT trigger).
    tmr3.ctrl_dma().write(|w| w.0 = 0);
    tmr3.ctrl_mod().write(|w| w.set_all_clear(true));
    tmr3.ctrl_mod().write(|w| w.0 = ctx.tmr3_ctrl_mod & !0x04);
    tmr3.cnt_end().write(|w| w.set_cnt_end(TMR3_PICC_CNT_END));
    tmr3.fifo().write(|w| w.set_fifo(0));
    let now3 = tmr3.dma_now().read().0;
    tmr3.dma_end().write(|w| w.0 = now3.wrapping_add(0x100));
    tmr3.int_flag().write(|w| w.0 = 0x1f);
    tmr3.inter_en().write(|w| w.set_ie_dma_end(true));
    tmr3.ctrl_mod().write(|w| w.0 = ctx.tmr3_ctrl_mod);

    // 3. Configure TMR0 for 13.56 MHz Rise-to-Rise capture + circular DMA RX.
    arm_tmr0_capture(tmr0, ctx);

    // 4. Enable PFIC interrupts for TMR3 and TMR0.
    interrupt::typelevel::TMR3::unpend();
    interrupt::typelevel::TMR0::unpend();
    unsafe {
        interrupt::typelevel::TMR3::enable();
        interrupt::typelevel::TMR0::enable();
    }
}

/// Disable `TMR0` capture DMA, read back the disable write, and order SRAM
/// accesses before touching the shared ring buffer (`timer/low_level.rs`).
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
fn quiesce_tmr0_dma(tmr0: pac::tmr::TmrFull) {
    tmr0.inter_en().write(|w| w.0 = 0);
    tmr0.ctrl_dma().write(|w| w.0 = 0);
    crate::dma::fence();
    let _ = tmr0.ctrl_dma().read();
    crate::dma::fence();
    tmr0.ctrl_mod().write(|w| w.set_all_clear(true));
}

/// Disable `TMR3` TX DMA, read back the disable write, and order SRAM accesses.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
fn quiesce_tmr3_dma(tmr3: pac::tmr::TmrFull) {
    tmr3.ctrl_dma().write(|w| w.0 = 0);
    crate::dma::fence();
    let _ = tmr3.ctrl_dma().read();
    crate::dma::fence();
}

#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
fn quiesce_all_hardware() {
    interrupt::typelevel::TMR0::disable();
    interrupt::typelevel::TMR3::disable();

    let tmr0 = pac::TMR0;
    let tmr3 = pac::TMR3;
    quiesce_tmr0_dma(tmr0);
    tmr0.int_flag().write(|w| w.0 = 0x1f);

    tmr3.inter_en().write(|w| w.0 = 0);
    quiesce_tmr3_dma(tmr3);
    tmr3.ctrl_mod().write(|w| w.set_all_clear(true));
    tmr3.int_flag().write(|w| w.0 = 0x1f);

    // Put NFC AFE back in reset.
    pac::NFC.ctrl().write(|w| w.set_reset(true));

    interrupt::typelevel::TMR0::unpend();
    interrupt::typelevel::TMR3::unpend();
}

/// Complete teardown inside an already-held `critical_section` once no ISR
/// callback holds a borrow of the handler.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
unsafe fn finish_teardown_locked() {
    quiesce_all_hardware();
    let prev = ACTIVE_CTX.swap(core::ptr::null_mut(), Ordering::AcqRel);
    let reset = if !prev.is_null() {
        Some(((*prev).reset_fn, (*prev).handler_ptr))
    } else {
        None
    };
    *STATIC_CTX.0.get() = None;
    if let Some((reset_fn, handler_ptr)) = reset {
        reset_fn(handler_ptr);
    }
    PHASE.store(PHASE_IDLE, Ordering::Release);
}

fn stop_hardware_and_clear_ctx() {
    critical_section::with(|_| {
        quiesce_all_hardware();
        match PHASE.load(Ordering::Acquire) {
            PHASE_IDLE | PHASE_STOPPING => {}
            PHASE_RX_ACTIVE | PHASE_TX_ACTIVE => {
                // Dropped from inside a callback or a preempting higher-priority
                // ISR: defer `reset_fn` and slot release until the active ISR
                // exits so `&mut H` is never aliased.
                PHASE.store(PHASE_STOPPING, Ordering::Release);
            }
            _ => {
                PHASE.store(PHASE_STOPPING, Ordering::Release);
                unsafe {
                    finish_teardown_locked();
                }
            }
        }
    });
}

/// Arm `TMR0` in 13.56 MHz rising-to-rising capture mode with circular DMA.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
fn arm_tmr0_capture(tmr0: pac::tmr::TmrFull, ctx: &ActiveContext) {
    quiesce_tmr0_dma(tmr0);
    tmr0.ctrl_mod().write(|w| w.0 = 0xE1); // MODE_IN | RiseToRise (3<<6) | FREQ_13_56
    tmr0.cnt_end().write(|w| w.set_cnt_end(TMR0_PICC_CNT_END));

    let now0 = tmr0.dma_now().read().0;
    tmr0.dma_end().write(|w| w.0 = now0.wrapping_add(0x100));
    tmr0.int_flag().write(|w| w.0 = 0x1f);

    tmr0.dma_beg().write(|w| w.0 = ctx.dma_beg);
    tmr0.dma_end().write(|w| w.0 = ctx.dma_end);
    crate::dma::fence();

    tmr0.ctrl_dma().write(|w| w.0 = 0x05); // DMA_LOOP | DMA_ENABLE
    tmr0.inter_en().write(|w| w.set_ie_data_act(true));
    tmr0.ctrl_mod().write(|w| w.0 = 0xE5); // + COUNT_EN
}

/// Read the current `TMR0` circular DMA write index (`0..ctx.signal_len`).
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
fn tmr0_dma_write_index(tmr0: pac::tmr::TmrFull, ctx: &ActiveContext) -> usize {
    let now = tmr0.dma_now().read().0 & 0x1_fffc;
    let beg = ctx.dma_beg & 0x1_fffc;
    if now >= beg {
        let idx = ((now - beg) >> 2) as usize;
        if idx < ctx.signal_len {
            return idx;
        }
    }
    0
}

#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
fn prev_idx(idx: usize, len: usize) -> usize {
    if idx == 0 {
        len - 1
    } else {
        idx - 1
    }
}

#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
fn next_idx(idx: usize, len: usize) -> usize {
    let n = idx + 1;
    if n == len {
        0
    } else {
        n
    }
}

/// Search backwards in the circular buffer starting at `start_inclusive` (up to
/// `len` steps) for either an idle word (`find_idle == true`, `>= TMR0_IDLE_BIT`)
/// or a signal word (`find_idle == false`, `< TMR0_IDLE_BIT`).
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
unsafe fn find_backwards(ctx: &ActiveContext, start_inclusive: usize, find_idle: bool) -> Option<usize> {
    let mut idx = start_inclusive;
    let mut steps = 0;
    while steps < ctx.signal_len {
        let val = core::ptr::read_volatile(ctx.signal_ptr.add(idx));
        let is_idle = val >= TMR0_IDLE_BIT;
        if is_idle == find_idle {
            return Some(idx);
        }
        idx = prev_idx(idx, ctx.signal_len);
        steps += 1;
    }
    None
}

/// Core `TMR0` RX ISR: live/offline decode, FDT and TX.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
unsafe fn handle_rx_irq(ctx: &ActiveContext, flags: u8) {
    let tmr0 = pac::TMR0;
    tmr0.int_flag().write(|w| w.0 = flags);

    let write_idx = tmr0_dma_write_index(tmr0, ctx);
    let last_idx = prev_idx(write_idx, ctx.signal_len);
    let last_word = core::ptr::read_volatile(ctx.signal_ptr.add(last_idx));

    let rx_data = core::slice::from_raw_parts_mut(ctx.rx_data_ptr, ctx.data_len);
    let rx_parity = core::slice::from_raw_parts_mut(ctx.rx_parity_ptr, ctx.data_len);

    let (rx_bits, last_bit_one) = if last_word < TMR0_IDLE_BIT {
        // ---- Path A: frame is still arriving live ----
        // Find the last idle word before SoF.
        let Some(idle_idx) = find_backwards(ctx, last_idx, true) else {
            rearm_or_finish_stop(tmr0, ctx);
            return;
        };
        let sof_idx = next_idx(idle_idx, ctx.signal_len);
        // Mark SoF consumed and wait (bounded) until the first data interval arrives.
        core::ptr::write_volatile(ctx.signal_ptr.add(sof_idx), TMR0_CONSUMED_SENTINEL);
        let mut spins = MAX_WAIT_SPINS;
        loop {
            let cur_last = prev_idx(tmr0_dma_write_index(tmr0, ctx), ctx.signal_len);
            if cur_last != sof_idx {
                break;
            }
            spins -= 1;
            if spins == 0 {
                rearm_or_finish_stop(tmr0, ctx);
                return;
            }
        }

        let mut pos = next_idx(sof_idx, ctx.signal_len);
        let first_val = core::ptr::read_volatile(ctx.signal_ptr.add(pos));
        if first_val >= TMR0_IDLE_BIT {
            rearm_or_finish_stop(tmr0, ctx);
            return;
        }

        let mut dec = MillerDecoder::new();
        let eof_idx;
        let result;
        let max_words = ctx.data_len.saturating_mul(10).saturating_add(16).min(ctx.signal_len);
        let mut words_read = 0usize;
        loop {
            if words_read >= max_words {
                rearm_or_finish_stop(tmr0, ctx);
                return;
            }
            words_read += 1;

            let sample = core::ptr::read_volatile(ctx.signal_ptr.add(pos));
            core::ptr::write_volatile(ctx.signal_ptr.add(pos), TMR0_CONSUMED_SENTINEL);
            match dec.feed(sample, rx_data, rx_parity) {
                MillerStep::Continue => {
                    // Wait (bounded) until DMA advances past `pos`.
                    let mut spins = MAX_WAIT_SPINS;
                    loop {
                        let cur_last = prev_idx(tmr0_dma_write_index(tmr0, ctx), ctx.signal_len);
                        if cur_last != pos {
                            break;
                        }
                        spins -= 1;
                        if spins == 0 {
                            rearm_or_finish_stop(tmr0, ctx);
                            return;
                        }
                    }
                    pos = next_idx(pos, ctx.signal_len);
                }
                MillerStep::Done { bits, last_bit_one } => {
                    eof_idx = pos;
                    result = (bits, last_bit_one);
                    break;
                }
                MillerStep::Error => {
                    rearm_or_finish_stop(tmr0, ctx);
                    return;
                }
            }
        }

        // Compute elapsed 13.56 MHz cycles since the last pulse (1 + extra timeout words),
        // quiesce TMR0 RX DMA completely, and switch TMR0 into exact FDT countdown mode.
        let cur_last = prev_idx(tmr0_dma_write_index(tmr0, ctx), ctx.signal_len);
        let extra_timeouts = if cur_last >= eof_idx {
            (cur_last - eof_idx) as u32
        } else {
            (ctx.signal_len - eof_idx + cur_last) as u32
        };
        let cur_count = tmr0.count().read().count();
        quiesce_tmr0_dma(tmr0);

        let elapsed = (extra_timeouts + 1) * TMR0_PICC_CNT_END + cur_count;
        let remaining = if elapsed > FDT_MAX_ELAPSED {
            FDT_MIN_REMAINING
        } else {
            FDT_TARGET_LAST_ONE - elapsed
        };
        tmr0.int_flag().write(|w| w.0 = 0x1f);
        tmr0.cnt_end().write(|w| w.set_cnt_end(remaining));
        tmr0.ctrl_mod().write(|w| w.0 = 0x24); // FREQ_13_56 | COUNT_EN

        result
    } else {
        // ---- Path B: frame already finished before ISR entry ----
        let Some(end_sig_idx) = find_backwards(ctx, last_idx, false) else {
            rearm_or_finish_stop(tmr0, ctx);
            return;
        };
        let Some(idle_before_sof) = find_backwards(ctx, end_sig_idx, true) else {
            rearm_or_finish_stop(tmr0, ctx);
            return;
        };

        let timeouts = if last_idx >= end_sig_idx {
            (last_idx - end_sig_idx) as u32
        } else {
            (ctx.signal_len - end_sig_idx + last_idx) as u32
        };
        let frame_words = if end_sig_idx >= idle_before_sof {
            end_sig_idx - idle_before_sof
        } else {
            ctx.signal_len - idle_before_sof + end_sig_idx
        };
        // Reject frames whose ISO 14443-3A FDT window already expired (> 4 timeout
        // words ≈ 91 us) before touching the ring as TX storage.
        if frame_words < 2 || timeouts > 4 {
            rearm_or_finish_stop(tmr0, ctx);
            return;
        }

        // Quiesce RX DMA before decoding and arm the FDT countdown immediately.
        let cur_count = tmr0.count().read().count();
        quiesce_tmr0_dma(tmr0);
        let elapsed = timeouts * TMR0_PICC_CNT_END + cur_count;
        let remaining = if elapsed > FDT_MAX_ELAPSED {
            FDT_MIN_REMAINING
        } else {
            FDT_TARGET_LAST_ONE - elapsed
        };
        tmr0.int_flag().write(|w| w.0 = 0x1f);
        tmr0.cnt_end().write(|w| w.set_cnt_end(remaining));
        tmr0.ctrl_mod().write(|w| w.0 = 0x24);

        let sof_idx = next_idx(idle_before_sof, ctx.signal_len);
        core::ptr::write_volatile(ctx.signal_ptr.add(sof_idx), TMR0_CONSUMED_SENTINEL);
        let mut pos = next_idx(sof_idx, ctx.signal_len);
        let mut dec = MillerDecoder::new();
        loop {
            let sample = core::ptr::read_volatile(ctx.signal_ptr.add(pos));
            core::ptr::write_volatile(ctx.signal_ptr.add(pos), TMR0_CONSUMED_SENTINEL);
            match dec.feed(sample, rx_data, rx_parity) {
                MillerStep::Continue => {
                    if pos == end_sig_idx {
                        break;
                    }
                    pos = next_idx(pos, ctx.signal_len);
                }
                MillerStep::Done { .. } => break,
                MillerStep::Error => {
                    rearm_or_finish_stop(tmr0, ctx);
                    return;
                }
            }
        }
        match dec.finish_eof() {
            MillerStep::Done { bits, last_bit_one } => (bits, last_bit_one),
            _ => {
                rearm_or_finish_stop(tmr0, ctx);
                return;
            }
        }
    };

    // Shortest valid ISO/IEC 14443-3A PCD frame is a 7-bit short frame (REQA/WUPA).
    // Ignore shorter glitch/echo bursts without disturbing protocol state.
    if rx_bits < 7 {
        rearm_or_finish_stop(tmr0, ctx);
        return;
    }

    // Both RX paths have quiesced TMR0 DMA (`quiesce_tmr0_dma`) and armed FDT,
    // so `signal_ptr` is exclusively owned by this ISR for TX encoding.
    let tx_data = core::slice::from_raw_parts_mut(ctx.tx_data_ptr, ctx.data_len);
    let tx_parity = core::slice::from_raw_parts_mut(ctx.tx_parity_ptr, ctx.data_len);
    let dma_slice = core::slice::from_raw_parts_mut(ctx.signal_ptr, ctx.signal_len);
    let Some(tx_words) = (ctx.dispatch_fn)(
        ctx.handler_ptr,
        rx_data,
        rx_parity,
        rx_bits,
        tx_data,
        tx_parity,
        dma_slice,
    ) else {
        rearm_or_finish_stop(tmr0, ctx);
        return;
    };

    LAST_TX_WORDS.store(tx_words, Ordering::Relaxed);
    if !fire_tx_on_fdt(ctx, tx_words, last_bit_one) {
        rearm_or_finish_stop(tmr0, ctx);
    }
}

/// Schedule `TMR3` PWM DMA and release it at the exact ISO 14443-3A FDT tick.
///
/// Returns `true` if TX DMA was armed (or deferred teardown completed), or
/// `false` if the bounded FDT wait expired and RX should be re-armed.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
unsafe fn fire_tx_on_fdt(ctx: &ActiveContext, tx_words: usize, last_bit_one: bool) -> bool {
    let tmr0 = pac::TMR0;
    let tmr3 = pac::TMR3;

    // If teardown was requested inside the callback, abort before arming TX.
    if PHASE.load(Ordering::Acquire) == PHASE_STOPPING {
        critical_section::with(|_| finish_teardown_locked());
        return true;
    }

    quiesce_tmr3_dma(tmr3);
    tmr3.dma_beg().write(|w| w.0 = ctx.dma_beg);
    tmr3.dma_end()
        .write(|w| w.0 = ctx.dma_beg.wrapping_add((tx_words as u32) * 4));
    crate::dma::fence();

    let saved_ctrl = tmr3.ctrl_mod().read().0;
    let clear_ctrl = (saved_ctrl & 0xDD) | 0x02;

    if !last_bit_one {
        // Last bit was `0`: ISO 14443-3A FDT is 64 cycles (0.5 etu) earlier.
        if (tmr0.int_flag().read().0 & 1) == 0 {
            let cur = tmr0.count().read().count();
            let end = tmr0.cnt_end().read().cnt_end();
            let adj = if end > FDT_LAST_ZERO_DELTA {
                end - FDT_LAST_ZERO_DELTA
            } else {
                end
            };
            if cur < adj {
                tmr0.cnt_end().write(|w| w.set_cnt_end(adj - cur));
                let mut spins = MAX_WAIT_SPINS;
                while (tmr0.int_flag().read().0 & 1) == 0 {
                    spins -= 1;
                    if spins == 0 {
                        return false;
                    }
                    core::hint::spin_loop();
                }
            }
        }
    } else {
        let mut spins = MAX_WAIT_SPINS;
        while (tmr0.int_flag().read().0 & 1) == 0 {
            spins -= 1;
            if spins == 0 {
                return false;
            }
            core::hint::spin_loop();
        }
    }

    // Atomically hand off ownership from RX_ACTIVE to TX_ARMED while clearing
    // TMR0's interrupt source and launching TMR3 one-shot DMA.
    critical_section::with(|_| {
        if PHASE.load(Ordering::Acquire) == PHASE_STOPPING {
            finish_teardown_locked();
            return;
        }
        // Clear any stale TMR0/TMR3 flags before handoff.
        tmr0.inter_en().write(|w| w.0 = 0);
        tmr0.int_flag().write(|w| w.0 = 0x1f);
        interrupt::typelevel::TMR0::unpend();
        tmr3.int_flag().write(|w| w.0 = 0x1f);
        interrupt::typelevel::TMR3::unpend();

        // Flush/prime sequence (`CNT_END = 2; nop; nop; CNT_END = 18`)
        // so TMR3 emits the first SoF half-bit on the very next cycle without dead time.
        tmr3.ctrl_mod().write(|w| w.0 = clear_ctrl);
        tmr3.cnt_end().write(|w| w.set_cnt_end(2));
        #[cfg(target_arch = "riscv32")]
        core::arch::asm!("nop", "nop", options(nomem, nostack, preserves_flags));
        tmr3.cnt_end().write(|w| w.set_cnt_end(TMR3_PICC_CNT_END));
        tmr3.ctrl_mod().write(|w| w.0 = saved_ctrl);
        PHASE.store(PHASE_TX_ARMED, Ordering::Release);
        tmr3.ctrl_dma().write(|w| w.0 = 1); // DMA_ENABLE (one-shot)

        // Hold TMR0 in reset until TMR3 DMA finishes.
        tmr0.ctrl_mod().write(|w| w.0 = 0x03);
    });

    true
}

#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
unsafe fn rearm_or_finish_stop(tmr0: pac::tmr::TmrFull, ctx: &ActiveContext) {
    critical_section::with(|_| {
        if PHASE.load(Ordering::Acquire) == PHASE_STOPPING {
            finish_teardown_locked();
            return;
        }
        arm_tmr0_capture(tmr0, ctx);
        interrupt::typelevel::TMR0::unpend();
        PHASE.store(PHASE_RX_ARMED, Ordering::Release);
    });
}

/// `TMR3` DMA completion ISR: stops TX DMA and
/// immediately re-arms `TMR0` capture so the next reader frame is caught within 80 us.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
unsafe fn handle_tx_irq(ctx: &ActiveContext, flags: u8) {
    let tmr3 = pac::TMR3;
    quiesce_tmr3_dma(tmr3);
    let now = tmr3.dma_now().read().0;
    tmr3.dma_end().write(|w| w.0 = now.wrapping_add(0x100));
    tmr3.int_flag().write(|w| w.0 = flags);

    // Refill the transmitted slice with idle sentinels so `find_backwards`
    // never confuses old Manchester words (`0` / `8`) with fresh captures.
    let clear_len = LAST_TX_WORDS.swap(0, Ordering::Relaxed).min(ctx.signal_len);
    let mut i = 0;
    while i < clear_len {
        core::ptr::write_volatile(ctx.signal_ptr.add(i), TMR0_CONSUMED_SENTINEL);
        i += 1;
    }

    rearm_or_finish_stop(pac::TMR0, ctx);
}
