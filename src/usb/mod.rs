//! USB full-speed device.
//!
//! CH585's USBFS is the WCH device controller, not the STM32 endpoint-table
//! peripheral. Each endpoint has its own DMA address, length and handshake
//! register, and the controller reads and writes buffers in main SRAM directly.
//! Buffers are 4-byte aligned and supplied by the caller as an exclusive
//! `'static` SRAM arena (`endpoint_memory: &'static mut [u8]`, for example via
//! [`crate::dma::StaticByteBuffer`]), so forgetting [`Bus`] can never leave DMA
//! pointing into reclaimed memory. The DMA register takes the low 17 bits of
//! the address on CH581/CH584/CH585 (128 KiB SRAM) and the low 16 bits on the
//! smaller-SRAM dies.
//!
//! On CH585, CH592, CH572, and CH595, the driver covers endpoints 0 to 7. On
//! CH582 and CH583 (`usb_ch583`), endpoints 0 to 3 are exposed. Every non-zero
//! endpoint supports independent IN and OUT allocation (bidirectional split
//! `[RX 64 B | TX <=64 B]` at `UEPn_DMA` when both directions are allocated).
//! Auto-allocation prefers endpoints with dedicated DMA registers (`1..3`, then
//! `5..7`) before endpoint 4. Endpoint 4 has no DMA address of its own and sits
//! directly after endpoint 0 (`UEP0_DMA + 64`, plus `+128` for TX when
//! bidirectional). All endpoints keep hardware `AUTO_TOG` disabled and advance
//! data toggles in software so the SIE never mutates `UEPn_CTRL` concurrently
//! with CPU updates to the opposite direction of a bidirectional endpoint or
//! re-polled reads.
//!
//! `UC_INT_BUSY` makes the serial engine answer NAK to IN/OUT tokens while
//! `UIF_TRANSFER` is pending, while `SETUP` still writes into the single shared
//! 64-byte EP0 buffer and raises `UIS_SETUP_ACT` (datasheet §17.2.1).
//! `UEP0_DMA` is programmed once and never switched at runtime, matching WCH's
//! EVT drivers, TinyUSB, `ch32-hal`, and [`crate::usbhs`]. Before clearing
//! `UIF_TRANSFER`, the handler snapshots incoming 8-byte `SETUP` packets into
//! software state and NAKs completed endpoints. `ControlPipe::data_in` and
//! `data_out` check `ep0_generation` and `UIS_SETUP_ACT` inside the critical
//! section around the ≤64-byte EP0 copy so a pending `SETUP` aborts the stale
//! control stage cleanly; because WCH USBFS has no hardware SETUP FIFO, an
//! aborting host's `SETUP` DMA colliding with that ~1–2 µs copy remains an
//! irreducible hardware limit. Non-EP0 endpoints copy outside critical sections.
//!
//! [`Driver::new_polled`] supports cooperative polled operation without
//! enabling the USB NVIC interrupt: `INT_EN` remains cleared while
//! `UC_INT_BUSY` holds the bus in NAK until [`poll_hardware`] services
//! `INT_FG`. [`poll_hardware`] checks `INT_FG` before entering a critical
//! section, so idle polls incur zero interrupt masking and avoid preempting
//! timing-critical cooperative stacks such as software BLE Link Layers.
//!
//! Board tests have covered interrupt-driven control and CDC bulk transfers on
//! CH585, and control, CDC bulk and HID interrupt transfers on the CH582 first
//! controller prior to the arena/polled/bidirectional refactor. Polled mode,
//! bidirectional endpoints, CH583, and the CH582 second controller have not
//! been hardware-tested. USBHS is a different peripheral.

mod buffer;
mod control;
mod endpoint;
mod events;
mod regs;

use core::cell::UnsafeCell;
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

pub use buffer::buffer_size;
use buffer::{read_volatile_bytes, Arena, EndpointSpec, Layout, ALLOC_ORDER};
pub use control::ControlPipe;
use control::Ep0State;
use embassy_sync::waitqueue::AtomicWaker;
use embassy_usb_driver as driver;
use embassy_usb_driver::{Direction, EndpointAddress, EndpointAllocError, EndpointInfo, EndpointType, Event};
pub use endpoint::{Endpoint, In, Out};
use events::Event as UsbEvent;
use regs::{
    endpoint_response, nak_and_flip_toggle, program_endpoint_mod_and_dma, set_ep0_dma, set_response, set_toggle,
    Response, Token,
};

use crate::{interrupt, pac, peripherals, rcc, Peri, PeripheralType};

#[cfg(not(usb_ch583))]
const EP_COUNT: usize = 8;
// Only endpoints 1–3 are exposed on CH582/CH583; each supports both IN and OUT.
#[cfg(usb_ch583)]
const EP_COUNT: usize = 4;
const ALL_EP_MASK: u8 = ((1u16 << EP_COUNT) - 1) as u8;
/// Largest packet this driver accepts. The length registers are 7 bits.
const MAX_PACKET: usize = 64;

const EVT_RESET: u8 = 1 << 0;
const EVT_SUSPEND: u8 = 1 << 1;
const EVT_RESUME: u8 = 1 << 2;

#[derive(Clone, Copy, Default)]
struct Wakes {
    bus: bool,
    ep_in: u8,
    ep_out: u8,
}

impl Wakes {
    const fn all() -> Self {
        Self {
            bus: true,
            ep_in: ALL_EP_MASK,
            ep_out: ALL_EP_MASK,
        }
    }

    #[inline]
    fn wake<T: Instance>(self) {
        if !self.bus && self.ep_in == 0 && self.ep_out == 0 {
            return;
        }
        wake_targets::<T>(self);
    }
}

#[inline(never)]
fn wake_targets<T: Instance>(wakes: Wakes) {
    let state = T::state();
    if wakes.bus {
        state.bus_waker.wake();
    }
    for index in 0..EP_COUNT {
        if mask_has(wakes.ep_in, index) {
            state.ep_in_wakers[index].wake();
        }
        if mask_has(wakes.ep_out, index) {
            state.ep_out_wakers[index].wake();
        }
    }
}

/// Driver initialization errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// `endpoint_memory` does not lie in the controller's DMA-addressable SRAM window.
    InvalidMemory,
    /// `endpoint_memory` is too small to hold the minimum EP0 buffer allocation.
    BufferTooSmall,
}

/// Interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let wakes = with_state::<T, _>(|inner| service_interrupt::<T>(inner));
        wakes.wake::<T>();
    }
}

/// Service pending USB hardware flags without requiring the NVIC interrupt.
///
/// Call this periodically (for example from a cooperative idle hook, timer, or
/// main loop) when the driver was created with [`Driver::new_polled`]. With
/// `UC_INT_BUSY` enabled, hardware answers NAK while `UIF_TRANSFER` stays
/// latched, so polling services transfers cleanly without preempting
/// timing-critical software stacks such as a BLE Link Layer.
///
/// `INT_FG` is checked before taking a critical section, so idle polls incur
/// zero interrupt masking and calling this in interrupt mode is also safe.
pub fn poll_hardware<T: Instance>() {
    let flags = T::regs().int_fg().read();
    if !flags.uif_bus_rst__uif_detect() && !flags.uif_suspend() && !flags.uif_fifo_ov() && !flags.uif_transfer() {
        return;
    }
    let wakes = with_state::<T, _>(|inner| service_interrupt::<T>(inner));
    wakes.wake::<T>();
}

#[inline(never)]
fn cs_enter() -> critical_section::RestoreState {
    unsafe { critical_section::acquire() }
}

#[inline(never)]
fn cs_exit(token: critical_section::RestoreState) {
    unsafe { critical_section::release(token) }
}

struct CsGuard(critical_section::RestoreState);

impl Drop for CsGuard {
    #[inline]
    fn drop(&mut self) {
        cs_exit(self.0);
    }
}

#[cfg(test)]
struct ReentryGuard<'a>(&'a crate::atomic::AtomicBool);

#[cfg(test)]
impl Drop for ReentryGuard<'_> {
    fn drop(&mut self) {
        self.0.store(false, crate::atomic::Ordering::Release);
    }
}

/// Access `T::state().inner` exclusively under a single non-inlined critical
/// section. Must never be called recursively for the same controller; callers
/// must defer waker callbacks until after this function returns.
#[inline]
fn with_state<T: Instance, R>(f: impl FnOnce(&mut Inner) -> R) -> R {
    let _guard = CsGuard(cs_enter());
    #[cfg(test)]
    let _reentry = {
        let flag = &T::state().in_cs;
        assert!(
            !flag.swap(true, crate::atomic::Ordering::Acquire),
            "re-entrant with_state call would alias &mut Inner"
        );
        ReentryGuard(flag)
    };
    // SAFETY: `cs_enter` prevents concurrent ISR access on this single-core MCU,
    // and `with_state` never invokes user callbacks (such as wakers) while active.
    let inner = unsafe { &mut *T::state().inner.get() };
    f(inner)
}

/// Run `f` under [`with_state`], servicing pending hardware flags first in
/// polled mode and dispatching any collected wakes after leaving `with_state`.
#[inline]
fn with_state_polled<T: Instance, R>(f: impl FnOnce(&mut Inner) -> R) -> R {
    let (result, wakes) = with_state::<T, _>(|inner| {
        let wakes = if inner.polled {
            service_interrupt::<T>(inner)
        } else {
            Wakes::default()
        };
        (f(inner), wakes)
    });
    wakes.wake::<T>();
    result
}

#[inline]
fn mask_has(mask: u8, index: usize) -> bool {
    (mask & (1u8 << index)) != 0
}

#[inline]
fn mask_set(mask: &mut u8, index: usize, value: bool) {
    let bit = 1u8 << index;
    if value {
        *mask |= bit;
    } else {
        *mask &= !bit;
    }
}

#[inline(never)]
fn service_interrupt<T: Instance>(inner: &mut Inner) -> Wakes {
    let mut wakes = Wakes::default();
    if !inner.powered {
        return wakes;
    }
    let regs = T::regs();
    let flags = regs.int_fg().read();

    if flags.uif_bus_rst__uif_detect() {
        // A reset aborts every transfer and returns the address to zero.
        regs.dev_ad().write(|w| w.set_mask_usb_addr(0));
        inner.ep0_generation = inner.ep0_generation.wrapping_add(1);
        for index in 1..EP_COUNT {
            inner.in_gen[index] = inner.in_gen[index].wrapping_add(1);
            inner.out_gen[index] = inner.out_gen[index].wrapping_add(1);
        }
        inner.ep0_setup = false;
        inner.ep0_state = Ep0State::Idle;
        inner.enabled_in = 0;
        inner.enabled_out = 0;
        inner.stalled_in = 0;
        inner.stalled_out = 0;
        inner.in_done = 0;
        inner.tx_busy = 0;
        inner.out_done = 0;
        inner.rx_busy = 0;

        for index in 1..EP_COUNT {
            set_response::<T>(index, Direction::In, Response::Nak);
            set_response::<T>(index, Direction::Out, Response::Nak);
        }

        // Endpoint 0 enters Idle: answer the next SETUP, NAK IN.
        set_response::<T>(0, Direction::Out, Response::Ack);
        set_response::<T>(0, Direction::In, Response::Nak);
        set_toggle::<T>(0, Direction::In, false);
        set_toggle::<T>(0, Direction::Out, false);
        inner.events |= EVT_RESET;
        regs.int_fg().write(|w| {
            w.set_uif_bus_rst__uif_detect(true);
            w.set_uif_transfer(flags.uif_transfer());
        });
        wakes = Wakes::all();
    }

    if flags.uif_suspend() {
        // The same flag covers suspend and resume; the level says which.
        inner.events |= if regs.mis_st().read().ums_suspend() {
            EVT_SUSPEND
        } else {
            EVT_RESUME
        };
        regs.int_fg().write(|w| w.set_uif_suspend(true));
        wakes.bus = true;
    }

    // A FIFO overflow drops whatever was queued. The endpoint state is
    // intact, so clearing the flag is enough to resume; without clearing it
    // the interrupt would stay asserted.
    if flags.uif_fifo_ov() {
        regs.int_fg().write(|w| w.set_uif_fifo_ov(true));
    }

    if events::handle_transfer(flags.uif_transfer(), flags.uif_bus_rst__uif_detect()) {
        let status = regs.int_st().read();
        let endpoint = status.mask_uis_h_res__mask_uis_endp() as usize;
        let token = Token::from_bits(status.mask_uis_token());
        // SETUP is identified by its own status bit: the datasheet says a
        // SETUP does not update MASK_UIS_TOKEN, so the token field may still
        // hold the previous transaction. It also does not take part in the
        // toggle comparison.
        let setup = status.uis_setup_act();
        // A packet whose data toggle did not match does not belong to this
        // transfer and must be discarded (datasheet §17.2).
        let accepted = flags.u_tog_ok();

        // Capture any SETUP packet from the fixed EP0 DMA buffer BEFORE the
        // first Acknowledge releases `UC_INT_BUSY`.
        let captured_setup = if setup {
            let mut raw = [0u8; 8];
            unsafe { read_volatile_bytes(inner.ep_dma_base[0], &mut raw) };
            Some(raw)
        } else {
            None
        };

        // Datasheet section 17.2.1 requires acknowledging a pending token
        // before a simultaneously reported SETUP, then acknowledging SETUP.
        for event in events::transfer_events(setup, token == Token::Idle)
            .into_iter()
            .flatten()
        {
            match event {
                UsbEvent::Transfer if endpoint < EP_COUNT => match token {
                    Token::In => {
                        // The toggle check applies to received data; an IN
                        // transaction that completes was ACKed by the host.
                        if endpoint == 0 {
                            if mask_has(inner.tx_busy, 0) {
                                set_response::<T>(0, Direction::In, Response::Nak);
                                mask_set(&mut inner.tx_busy, 0, false);
                                mask_set(&mut inner.in_done, 0, true);
                                mask_set(&mut wakes.ep_in, 0, true);
                            }
                        } else if mask_has(inner.enabled_in, endpoint)
                            && !mask_has(inner.stalled_in, endpoint)
                            && mask_has(inner.tx_busy, endpoint)
                        {
                            nak_and_flip_toggle::<T>(endpoint, Direction::In);
                            mask_set(&mut inner.tx_busy, endpoint, false);
                            mask_set(&mut inner.in_done, endpoint, true);
                            mask_set(&mut wakes.ep_in, endpoint, true);
                        } else {
                            let response = if mask_has(inner.stalled_in, endpoint) {
                                Response::Stall
                            } else {
                                Response::Nak
                            };
                            set_response::<T>(endpoint, Direction::In, response);
                        }
                    }
                    Token::Out => {
                        if endpoint == 0 {
                            if inner.ep0_state == Ep0State::DataOut {
                                if accepted {
                                    inner.out_len[0] = regs.rx_len().read().rx_len();
                                    set_response::<T>(0, Direction::Out, Response::Nak);
                                    inner.ep0_state = Ep0State::Setup;
                                    mask_set(&mut inner.out_done, 0, true);
                                    mask_set(&mut wakes.ep_out, 0, true);
                                } else {
                                    set_response::<T>(0, Direction::Out, Response::Ack);
                                }
                            }
                        } else if !mask_has(inner.enabled_out, endpoint)
                            || mask_has(inner.stalled_out, endpoint)
                            || !mask_has(inner.rx_busy, endpoint)
                        {
                            let response = if mask_has(inner.stalled_out, endpoint) {
                                Response::Stall
                            } else {
                                Response::Nak
                            };
                            set_response::<T>(endpoint, Direction::Out, response);
                        } else if accepted {
                            inner.out_len[endpoint] = regs.rx_len().read().rx_len();
                            nak_and_flip_toggle::<T>(endpoint, Direction::Out);
                            mask_set(&mut inner.rx_busy, endpoint, false);
                            mask_set(&mut inner.out_done, endpoint, true);
                            mask_set(&mut wakes.ep_out, endpoint, true);
                        } else {
                            // A retransmitted packet: discard it and keep receiving.
                            set_response::<T>(endpoint, Direction::Out, Response::Ack);
                        }
                    }
                    Token::Idle | Token::Sof => {}
                },
                UsbEvent::Transfer => {}
                UsbEvent::Acknowledge => {
                    // Clearing the flag lets the serial engine leave its busy NAK.
                    regs.int_fg().write(|w| w.set_uif_transfer(true));
                }
                UsbEvent::Setup => {
                    // A SETUP can only target endpoint 0. The endpoint and token
                    // fields of `INT_ST` are not updated by a SETUP, so they may
                    // still hold the previous transaction (or the reset value
                    // 0xF), and `UIS_SETUP_ACT` is the only reliable indicator.
                    if let Some(raw) = captured_setup {
                        inner.ep0_setup_packet = raw;
                    }
                    inner.ep0_generation = inner.ep0_generation.wrapping_add(1);
                    mask_set(&mut inner.in_done, 0, false);
                    mask_set(&mut inner.tx_busy, 0, false);
                    mask_set(&mut inner.out_done, 0, false);
                    inner.ep0_state = Ep0State::Setup;
                    inner.ep0_setup = true;
                    // SETUP is DATA0; data and status stages begin at DATA1.
                    set_toggle::<T>(0, Direction::In, true);
                    set_toggle::<T>(0, Direction::Out, true);
                    set_response::<T>(0, Direction::In, Response::Nak);
                    set_response::<T>(0, Direction::Out, Response::Nak);
                    mask_set(&mut wakes.ep_out, 0, true);
                    mask_set(&mut wakes.ep_in, 0, true);
                }
            }
        }
    }

    wakes
}

struct Inner {
    powered: bool,
    polled: bool,
    alloc_in: u8,
    alloc_out: u8,
    enabled_in: u8,
    enabled_out: u8,
    stalled_in: u8,
    stalled_out: u8,
    in_done: u8,
    tx_busy: u8,
    out_done: u8,
    rx_busy: u8,
    events: u8,
    ep0_state: Ep0State,
    ep0_setup: bool,
    out_len: [u8; EP_COUNT],
    ep_dma_base: [usize; EP_COUNT],
    ep0_setup_packet: [u8; 8],
    ep0_generation: u32,
    in_gen: [u32; EP_COUNT],
    out_gen: [u32; EP_COUNT],
}

impl Inner {
    const fn new() -> Self {
        Self {
            powered: false,
            polled: false,
            alloc_in: 0,
            alloc_out: 0,
            enabled_in: 0,
            enabled_out: 0,
            stalled_in: 0,
            stalled_out: 0,
            in_done: 0,
            tx_busy: 0,
            out_done: 0,
            rx_busy: 0,
            events: 0,
            ep0_state: Ep0State::Idle,
            ep0_setup: false,
            out_len: [0; EP_COUNT],
            ep_dma_base: [0; EP_COUNT],
            ep0_setup_packet: [0; 8],
            ep0_generation: 0,
            in_gen: [0; EP_COUNT],
            out_gen: [0; EP_COUNT],
        }
    }

    #[inline]
    fn ep0_current(&self, generation: u32) -> bool {
        self.powered && !self.ep0_setup && self.ep0_generation == generation
    }

    #[inline]
    fn ep_buffer_addr(&self, index: usize, direction: Direction) -> usize {
        let base = self.ep_dma_base[index];
        if index != 0 && direction == Direction::In && mask_has(self.alloc_out, index) {
            base + MAX_PACKET
        } else {
            base
        }
    }
}

/// Bookkeeping belonging to one controller (no static DMA packet storage).
#[doc(hidden)]
pub struct State {
    inner: UnsafeCell<Inner>,
    #[cfg(test)]
    in_cs: crate::atomic::AtomicBool,
    bus_waker: AtomicWaker,
    ep_in_wakers: [AtomicWaker; EP_COUNT],
    ep_out_wakers: [AtomicWaker; EP_COUNT],
}

// SAFETY: `inner` is only accessed through `with_state`, which holds a critical
// section on this single-core MCU and never invokes user callbacks while active.
unsafe impl Sync for State {}

impl State {
    const fn new() -> Self {
        Self {
            inner: UnsafeCell::new(Inner::new()),
            #[cfg(test)]
            in_cs: crate::atomic::AtomicBool::new(false),
            bus_waker: AtomicWaker::new(),
            ep_in_wakers: [const { AtomicWaker::new() }; EP_COUNT],
            ep_out_wakers: [const { AtomicWaker::new() }; EP_COUNT],
        }
    }
}

static USB_STATE: State = State::new();
#[cfg(usb_ch583)]
static USB2_STATE: State = State::new();

/// USB full-speed device driver.
pub struct Driver<'d, T: Instance> {
    peri: Peri<'d, T>,
    arena: Arena,
    polled: bool,
    specs: [EndpointSpec; EP_COUNT],
    in_types: [Option<EndpointType>; EP_COUNT],
    out_types: [Option<EndpointType>; EP_COUNT],
}

impl<'d, T: Instance> Driver<'d, T> {
    /// Take the peripheral in interrupt-driven mode using a caller-supplied
    /// `'static` SRAM arena for endpoint DMA buffers.
    ///
    /// `endpoint_memory` must be `'static` (for example claimed from
    /// [`crate::dma::StaticByteBuffer`]) so forgetting [`Bus`] can never leave
    /// USB DMA writing into reclaimed memory. Use [`buffer_size`] to compute an
    /// exact size at compile time. [`Bus::enable`] connects the USB pins and
    /// pull-up and enables `T::Interrupt`.
    pub fn new(
        peri: Peri<'d, T>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        endpoint_memory: &'static mut [u8],
    ) -> Result<Self, Error> {
        Self::init(peri, endpoint_memory, false)
    }

    /// Take the peripheral in cooperative polled mode without binding or
    /// enabling the USB NVIC interrupt.
    ///
    /// `endpoint_memory` must be `'static` (for example claimed from
    /// [`crate::dma::StaticByteBuffer`]) so forgetting [`Bus`] can never leave
    /// USB DMA writing into reclaimed memory.
    ///
    /// [`Bus::enable`] leaves `INT_EN` cleared and does not enable
    /// `T::Interrupt`, while keeping `UC_INT_BUSY` enabled so hardware replies
    /// NAK until software clears `UIF_TRANSFER`. Call [`poll_hardware`]
    /// periodically (for example from a cooperative idle hook, timer, or main
    /// loop) to service USB events without preempting timing-critical code such
    /// as a software BLE Link Layer.
    ///
    /// [`Bus::poll`], [`ControlPipe`], [`EndpointIn`](driver::EndpointIn), and
    /// [`EndpointOut`](driver::EndpointOut) also check pending hardware flags
    /// when polled, so already-latched events are consumed immediately without
    /// waiting for the next external poll call.
    pub fn new_polled(peri: Peri<'d, T>, endpoint_memory: &'static mut [u8]) -> Result<Self, Error> {
        Self::init(peri, endpoint_memory, true)
    }

    fn init(peri: Peri<'d, T>, endpoint_memory: &'static mut [u8], polled: bool) -> Result<Self, Error> {
        let arena = Arena::new(endpoint_memory)?;
        // If a previous `Bus` was forgotten while powered, quiesce the
        // controller and clear `powered` immediately so endpoints allocated on
        // this new `Driver` can never observe stale DMA addresses before `start`.
        if with_state::<T, _>(|inner| inner.powered) {
            quiesce_hardware::<T>();
        }
        Ok(Self {
            peri,
            arena,
            polled,
            specs: [EndpointSpec::default(); EP_COUNT],
            in_types: [None; EP_COUNT],
            out_types: [None; EP_COUNT],
        })
    }

    fn pick_index(
        &self,
        direction: Direction,
        ep_type: EndpointType,
        requested: Option<EndpointAddress>,
    ) -> Option<usize> {
        let is_free = |index: usize| match direction {
            Direction::In => !self.specs[index].has_in,
            Direction::Out => !self.specs[index].has_out,
        };
        if let Some(address) = requested {
            if address.direction() != direction {
                return None;
            }
            let index = address.index();
            return (index != 0 && index < EP_COUNT && is_free(index)).then_some(index);
        }

        // Single-pass priority scan:
        // 0 = unused non-EP4 index, 1 = non-EP4 index paired with same type,
        // 2 = any free non-EP4 index, 3 = EP4 (kept last because it has no dedicated DMA register).
        let mut best: Option<(u8, usize)> = None;
        for &index in ALLOC_ORDER {
            if !is_free(index) {
                continue;
            }
            let other_type = match direction {
                Direction::In => self.out_types[index],
                Direction::Out => self.in_types[index],
            };
            let rank = if index == 4 {
                3
            } else if !self.specs[index].has_in && !self.specs[index].has_out {
                0
            } else if other_type == Some(ep_type) {
                1
            } else {
                2
            };
            if best.is_none_or(|(best_rank, _)| rank < best_rank) {
                best = Some((rank, index));
                if rank == 0 {
                    break;
                }
            }
        }
        best.map(|(_, index)| index)
    }

    #[inline(never)]
    fn alloc(
        &mut self,
        direction: Direction,
        ep_type: EndpointType,
        requested: Option<EndpointAddress>,
        max_packet_size: u16,
    ) -> Result<usize, EndpointAllocError> {
        if ep_type == EndpointType::Control || max_packet_size == 0 || usize::from(max_packet_size) > MAX_PACKET {
            return Err(EndpointAllocError);
        }
        let index = self
            .pick_index(direction, ep_type, requested)
            .ok_or(EndpointAllocError)?;
        let prev = self.specs[index];
        match direction {
            Direction::In => {
                self.specs[index].has_in = true;
                self.specs[index].in_mps = max_packet_size;
            }
            Direction::Out => {
                self.specs[index].has_out = true;
            }
        }
        if Layout::required_bytes(&self.specs) > self.arena.capacity() {
            self.specs[index] = prev;
            return Err(EndpointAllocError);
        }
        match direction {
            Direction::In => self.in_types[index] = Some(ep_type),
            Direction::Out => self.out_types[index] = Some(ep_type),
        }
        Ok(index)
    }
}

impl<'d, T: Instance> driver::Driver<'d> for Driver<'d, T> {
    type EndpointOut = Endpoint<'d, T, Out>;
    type EndpointIn = Endpoint<'d, T, In>;
    type ControlPipe = ControlPipe<'d, T>;
    type Bus = Bus<'d, T>;

    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        let index = self.alloc(Direction::Out, ep_type, ep_addr, max_packet_size)?;
        Ok(Endpoint::new(EndpointInfo {
            addr: EndpointAddress::from_parts(index, Direction::Out),
            ep_type,
            max_packet_size,
            interval_ms,
        }))
    }

    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        let index = self.alloc(Direction::In, ep_type, ep_addr, max_packet_size)?;
        Ok(Endpoint::new(EndpointInfo {
            addr: EndpointAddress::from_parts(index, Direction::In),
            ep_type,
            max_packet_size,
            interval_ms,
        }))
    }

    fn start(self, control_max_packet_size: u16) -> (Self::Bus, Self::ControlPipe) {
        assert!(
            control_max_packet_size != 0 && usize::from(control_max_packet_size) <= MAX_PACKET,
            "usb control packet size must be 1..=64 bytes"
        );
        let layout = Layout::compute(self.arena, &self.specs).expect("validated layout fits in arena");

        // Leave the controller clock enabled and the SIE reset, pull-up off,
        // before publishing the new arena layout into `State`.
        T::irq_disable();
        T::enable_clock();
        let regs = T::regs();
        regs.int_en().write(|_| {});
        regs.ctrl().write(|w| {
            w.set_uc_reset_sie(true);
            w.set_uc_clr_all(true);
        });
        regs.ctrl().write(|w| w.set_uc_reset_sie(false));
        T::set_pins(false);
        regs.dev_ad().write(|w| w.set_mask_usb_addr(0));
        regs.int_fg().write(|w| {
            w.set_uif_bus_rst__uif_detect(true);
            w.set_uif_transfer(true);
            w.set_uif_suspend(true);
            w.set_uif_fifo_ov(true);
        });
        T::irq_unpend();

        let generation = with_state::<T, _>(|inner| {
            let mut alloc_in = 0u8;
            let mut alloc_out = 0u8;
            for (index, spec) in self.specs.iter().enumerate() {
                if spec.has_in {
                    alloc_in |= 1u8 << index;
                }
                if spec.has_out {
                    alloc_out |= 1u8 << index;
                }
            }
            let mut in_gen = inner.in_gen;
            let mut out_gen = inner.out_gen;
            for index in 0..EP_COUNT {
                in_gen[index] = in_gen[index].wrapping_add(1);
                out_gen[index] = out_gen[index].wrapping_add(1);
            }
            let generation = inner.ep0_generation.wrapping_add(1);
            *inner = Inner {
                polled: self.polled,
                alloc_in,
                alloc_out,
                ep_dma_base: layout.ep_dma_base,
                ep0_generation: generation,
                in_gen,
                out_gen,
                ..Inner::new()
            };
            generation
        });

        set_ep0_dma::<T>(layout.ep_dma_base[0]);
        regs.uep0_t_len().write(|w| w.set_uep0_t_len(0));
        set_response::<T>(0, Direction::Out, Response::Ack);
        set_response::<T>(0, Direction::In, Response::Nak);

        (
            Bus {
                _peri: self.peri,
                inited: false,
            },
            ControlPipe::new(usize::from(control_max_packet_size), generation),
        )
    }
}

/// Whole-bus control. Owned by the USB device task.
pub struct Bus<'d, T: Instance> {
    _peri: Peri<'d, T>,
    inited: bool,
}

#[inline(never)]
fn quiesce_hardware<T: Instance>() {
    T::irq_disable();
    let regs = T::regs();
    regs.int_en().write(|_| {});
    regs.ctrl().write(|w| {
        w.set_uc_reset_sie(true);
        w.set_uc_clr_all(true);
    });
    regs.ctrl().write(|_| {});
    T::irq_unpend();
    T::set_pins(false);

    with_state::<T, _>(|inner| {
        inner.powered = false;
        inner.ep0_generation = inner.ep0_generation.wrapping_add(1);
        for index in 1..EP_COUNT {
            inner.in_gen[index] = inner.in_gen[index].wrapping_add(1);
            inner.out_gen[index] = inner.out_gen[index].wrapping_add(1);
        }
        inner.ep0_setup = false;
        inner.ep0_state = Ep0State::Idle;
        inner.enabled_in = 0;
        inner.enabled_out = 0;
        inner.stalled_in = 0;
        inner.stalled_out = 0;
        inner.in_done = 0;
        inner.tx_busy = 0;
        inner.out_done = 0;
        inner.rx_busy = 0;
    });

    Wakes::all().wake::<T>();
}

impl<T: Instance> Bus<'_, T> {
    #[inline(never)]
    fn power_off(&mut self) {
        quiesce_hardware::<T>();
    }
}

impl<T: Instance> Drop for Bus<'_, T> {
    fn drop(&mut self) {
        self.power_off();
    }
}

impl<'d, T: Instance> driver::Bus for Bus<'d, T> {
    async fn enable(&mut self) {
        let regs = T::regs();
        let polled = with_state::<T, _>(|inner| {
            regs.dev_ad().write(|w| w.set_mask_usb_addr(0));
            set_ep0_dma::<T>(inner.ep_dma_base[0]);
            inner.ep0_setup = false;
            inner.ep0_state = Ep0State::Idle;
            inner.enabled_in = 0;
            inner.enabled_out = 0;
            inner.stalled_in = 0;
            inner.stalled_out = 0;
            inner.in_done = 0;
            inner.tx_busy = 0;
            inner.out_done = 0;
            inner.rx_busy = 0;
            regs.uep0_t_len().write(|w| w.set_uep0_t_len(0));
            set_toggle::<T>(0, Direction::In, false);
            set_toggle::<T>(0, Direction::Out, false);
            set_response::<T>(0, Direction::Out, Response::Ack);
            set_response::<T>(0, Direction::In, Response::Nak);

            for index in 1..EP_COUNT {
                program_endpoint_mod_and_dma::<T>(inner, index);
                set_toggle::<T>(index, Direction::In, false);
                set_toggle::<T>(index, Direction::Out, false);
                set_response::<T>(index, Direction::In, Response::Nak);
                set_response::<T>(index, Direction::Out, Response::Nak);
            }

            regs.int_fg().write(|w| {
                w.set_uif_bus_rst__uif_detect(true);
                w.set_uif_transfer(true);
                w.set_uif_suspend(true);
                w.set_uif_fifo_ov(true);
            });
            inner.powered = true;
            inner.polled
        });

        // Connect D+/D- and the device pull-up. `UC_INT_BUSY` holds the bus in
        // NAK while a completion flag is set, and DMA moves the packets.
        T::set_pins(true);
        regs.udev_ctrl().write(|w| {
            w.set_ud_port_en(true);
            w.set_ud_pd_dis(true);
        });
        regs.ctrl().write(|w| {
            w.set_uc_dma_en(true);
            w.set_uc_int_busy(true);
            w.set_uc_dev_pu_en(true);
        });

        if polled {
            regs.int_en().write(|_| {});
        } else {
            regs.int_en().write(|w| {
                w.set_uie_bus_rst__uie_detect(true);
                w.set_uie_transfer(true);
                w.set_uie_suspend(true);
                w.set_uie_fifo_ov(true);
            });
            T::irq_unpend();
            T::irq_enable();
        }
    }

    async fn disable(&mut self) {
        self.power_off();
    }

    async fn poll(&mut self) -> Event {
        // This chip has no VBUS-detection input in the USBFS block. Treat the
        // bus-powered device as powered on the first poll: embassy-usb starts
        // in `Unpowered` and only calls `enable` after this event.
        if !self.inited {
            self.inited = true;
            return Event::PowerDetected;
        }

        poll_fn(|cx| {
            T::state().bus_waker.register(cx.waker());
            with_state_polled::<T, _>(|inner| {
                for (flag, event) in [
                    (EVT_RESET, Event::Reset),
                    (EVT_SUSPEND, Event::Suspend),
                    (EVT_RESUME, Event::Resume),
                ] {
                    if inner.events & flag != 0 {
                        inner.events &= !flag;
                        return Poll::Ready(event);
                    }
                }
                Poll::Pending
            })
        })
        .await
    }

    fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        let index = ep_addr.index();
        if index == 0 || index >= EP_COUNT {
            return;
        }
        let direction = ep_addr.direction();
        let wakes = with_state::<T, _>(|inner| {
            let allocated = match direction {
                Direction::In => mask_has(inner.alloc_in, index),
                Direction::Out => mask_has(inner.alloc_out, index),
            };
            if !allocated {
                return Wakes::default();
            }
            if enabled {
                // Restore DMA and allocated RX_EN/TX_EN mask without altering
                // the opposite direction's enable/toggle/handshake state.
                program_endpoint_mod_and_dma::<T>(inner, index);
                set_toggle::<T>(index, direction, false);
            }
            set_response::<T>(index, direction, Response::Nak);
            let mut wakes = Wakes::default();
            match direction {
                Direction::In => {
                    inner.in_gen[index] = inner.in_gen[index].wrapping_add(1);
                    mask_set(&mut inner.enabled_in, index, enabled);
                    mask_set(&mut inner.stalled_in, index, false);
                    mask_set(&mut inner.in_done, index, false);
                    mask_set(&mut inner.tx_busy, index, false);
                    mask_set(&mut wakes.ep_in, index, true);
                }
                Direction::Out => {
                    inner.out_gen[index] = inner.out_gen[index].wrapping_add(1);
                    mask_set(&mut inner.enabled_out, index, enabled);
                    mask_set(&mut inner.stalled_out, index, false);
                    mask_set(&mut inner.out_done, index, false);
                    mask_set(&mut inner.rx_busy, index, false);
                    mask_set(&mut wakes.ep_out, index, true);
                }
            }
            wakes
        });
        wakes.wake::<T>();
    }

    fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        let index = ep_addr.index();
        if index >= EP_COUNT {
            return;
        }
        let direction = ep_addr.direction();
        let wakes = with_state::<T, _>(|inner| {
            if !inner.powered {
                return Wakes::default();
            }
            if index == 0 {
                if stalled {
                    inner.ep0_state = Ep0State::Stalled;
                    set_response::<T>(0, direction, Response::Stall);
                } else if endpoint_response::<T>(0, direction) == Response::Stall {
                    set_toggle::<T>(0, direction, false);
                    let response = match direction {
                        Direction::Out => {
                            mask_set(&mut inner.out_done, 0, false);
                            Response::Ack
                        }
                        Direction::In => {
                            mask_set(&mut inner.in_done, 0, false);
                            mask_set(&mut inner.tx_busy, 0, false);
                            Response::Nak
                        }
                    };
                    set_response::<T>(0, direction, response);
                    let other = match direction {
                        Direction::In => Direction::Out,
                        Direction::Out => Direction::In,
                    };
                    if inner.ep0_state == Ep0State::Stalled && endpoint_response::<T>(0, other) != Response::Stall {
                        inner.ep0_state = Ep0State::Idle;
                    }
                }
                return Wakes::default();
            }

            let allocated = match direction {
                Direction::In => mask_has(inner.alloc_in, index),
                Direction::Out => mask_has(inner.alloc_out, index),
            };
            if !allocated {
                return Wakes::default();
            }

            // Invalidate any in-flight or uncollected transfer on this direction
            // so a waiter cannot hang if CLEAR_FEATURE arrives between hardware
            // completion and the task's next poll.
            let mut wakes = Wakes::default();
            match direction {
                Direction::In => {
                    inner.in_gen[index] = inner.in_gen[index].wrapping_add(1);
                    mask_set(&mut inner.stalled_in, index, stalled);
                    mask_set(&mut inner.in_done, index, false);
                    mask_set(&mut inner.tx_busy, index, false);
                    mask_set(&mut wakes.ep_in, index, true);
                }
                Direction::Out => {
                    inner.out_gen[index] = inner.out_gen[index].wrapping_add(1);
                    mask_set(&mut inner.stalled_out, index, stalled);
                    mask_set(&mut inner.out_done, index, false);
                    mask_set(&mut inner.rx_busy, index, false);
                    mask_set(&mut wakes.ep_out, index, true);
                }
            }
            if stalled {
                set_response::<T>(index, direction, Response::Stall);
            } else {
                // Clearing a halt resets the data toggle to DATA0 and leaves the
                // endpoint NAK until the next read or write re-arms ACK.
                set_toggle::<T>(index, direction, false);
                set_response::<T>(index, direction, Response::Nak);
            }
            wakes
        });
        wakes.wake::<T>();
    }

    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        let index = ep_addr.index();
        if index >= EP_COUNT {
            return false;
        }
        let direction = ep_addr.direction();
        with_state::<T, _>(|inner| {
            if !inner.powered {
                return false;
            }
            if index == 0 {
                endpoint_response::<T>(0, direction) == Response::Stall
            } else {
                match direction {
                    Direction::In => mask_has(inner.stalled_in, index),
                    Direction::Out => mask_has(inner.stalled_out, index),
                }
            }
        })
    }

    async fn remote_wakeup(&mut self) -> Result<(), driver::Unsupported> {
        // There is no device remote-wakeup bit in this register block.
        Err(driver::Unsupported)
    }
}

// --- instance ------------------------------------------------------------------

mod sealed {
    use super::pac;
    use crate::interrupt::typelevel::Interrupt;

    #[cfg(any(usbfs_ch585, usbfs_ch572))]
    pub type Regs = pac::usbfs::Usbfs;
    #[cfg(any(usb_ch592, usb_ch583))]
    pub type Regs = pac::usb::Usb;

    pub trait Instance {
        type Interrupt: crate::interrupt::typelevel::Interrupt;

        fn regs() -> Regs;
        fn state() -> &'static super::State;
        fn set_pins(enabled: bool);

        fn enable_clock() {
            super::rcc::with_safe_access(|| {
                pac::SYS.slp_clk_off1().modify(|w| w.set_slp_clk_usb(false));
            });
        }

        #[inline]
        fn irq_enable() {
            unsafe { Self::Interrupt::enable() };
        }

        #[inline]
        fn irq_disable() {
            Self::Interrupt::disable();
        }

        #[inline]
        fn irq_unpend() {
            Self::Interrupt::unpend();
        }
    }
}

/// A USB full-speed device peripheral.
#[allow(private_bounds)]
pub trait Instance: sealed::Instance + PeripheralType {}

#[cfg(any(usbfs_ch585, usbfs_ch572))]
impl sealed::Instance for peripherals::USBFS {
    type Interrupt = interrupt::typelevel::USB;

    fn regs() -> pac::usbfs::Usbfs {
        pac::USBFS
    }

    fn state() -> &'static State {
        &USB_STATE
    }

    fn set_pins(enabled: bool) {
        critical_section::with(|_| {
            #[cfg(usb_phy_pin_config)]
            pac::SYS.pin_config().modify(|w| {
                w.set_pin_usb_en(enabled);
                w.set_udp_pu_en(enabled);
            });
            #[cfg(usb_phy_pin_analog_ie)]
            pac::SYS.pin_analog_ie().modify(|w| {
                w.set_pin_usb_en(enabled);
                w.set_udp_pu_en(enabled);
            });
            #[cfg(usb_phy_pin_alternate)]
            pac::SYS.pin_alternate().modify(|w| {
                w.set_pin_usb_en(enabled);
                w.set_udp_pu_en(enabled);
            });
        });
    }
}

#[cfg(any(usbfs_ch585, usbfs_ch572))]
impl Instance for peripherals::USBFS {}

// CH592 has one USB block and no high-speed controller. The register block is
// the device-mode part of the CH585 USBFS layout, recorded as kind `usb`.
#[cfg(usb_ch592)]
impl sealed::Instance for peripherals::USB {
    type Interrupt = interrupt::typelevel::USB;

    fn regs() -> pac::usb::Usb {
        pac::USB
    }

    fn state() -> &'static State {
        &USB_STATE
    }

    fn set_pins(enabled: bool) {
        critical_section::with(|_| {
            pac::SYS.pin_analog_ie().modify(|w| {
                w.set_pin_usb_ie(enabled);
                w.set_pin_usb_dp_pu(enabled);
            })
        });
    }
}

#[cfg(usb_ch592)]
impl Instance for peripherals::USB {}

#[cfg(usb_ch583)]
impl sealed::Instance for peripherals::USB {
    type Interrupt = interrupt::typelevel::USB;

    fn regs() -> pac::usb::Usb {
        pac::USB
    }

    fn state() -> &'static State {
        &USB_STATE
    }

    fn set_pins(enabled: bool) {
        critical_section::with(|_| {
            pac::SYS.pin_analog_ie().modify(|w| {
                w.set_pin_usb_ie(enabled);
                w.set_pin_usb_dp_pu(enabled);
            })
        });
    }
}

#[cfg(usb_ch583)]
impl Instance for peripherals::USB {}

#[cfg(usb_ch583)]
impl sealed::Instance for peripherals::USB2 {
    type Interrupt = interrupt::typelevel::USB2;

    fn regs() -> pac::usb::Usb {
        pac::USB2
    }

    fn state() -> &'static State {
        &USB2_STATE
    }

    fn enable_clock() {
        rcc::with_safe_access(|| {
            pac::SYS.slp_clk_off1().modify(|w| w.set_slp_clk_usb2(false));
        });
    }

    fn set_pins(enabled: bool) {
        critical_section::with(|_| {
            pac::SYS.pin_analog_ie().modify(|w| {
                w.set_pin_usb2_ie(enabled);
                w.set_pin_usb2_dp_pu(enabled);
            })
        });
    }
}

#[cfg(usb_ch583)]
impl Instance for peripherals::USB2 {}

#[cfg(test)]
mod tests {
    extern crate std;

    use core::future::Future;
    use core::pin::pin;
    use core::task::{Context, Waker};
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
    use std::sync::Arc;
    use std::task::Wake;

    use driver::{Bus as _, Driver as _, Endpoint as _, EndpointError, EndpointIn as _, EndpointOut as _};

    use super::sealed::Instance as _;
    use super::*;
    use crate::dma::StaticByteBuffer;
    use crate::interrupt::typelevel::Handler as _;

    #[cfg(any(usbfs_ch585, usbfs_ch572))]
    type TestUsb = peripherals::USBFS;
    #[cfg(any(usb_ch592, usb_ch583))]
    type TestUsb = peripherals::USB;

    #[repr(align(4))]
    struct SimRegBlock(UnsafeCell<[u8; 128]>);
    unsafe impl Sync for SimRegBlock {}

    macro_rules! sim_usb {
        ($name:ident) => {
            struct $name {
                _private: (),
            }
            crate::impl_peripheral!($name);

            impl $name {
                unsafe fn steal() -> Peri<'static, Self> {
                    Peri::new_unchecked(Self { _private: () })
                }
            }

            impl sealed::Instance for $name {
                type Interrupt = interrupt::typelevel::USB;

                fn regs() -> sealed::Regs {
                    static REGS: SimRegBlock = SimRegBlock(UnsafeCell::new([0u8; 128]));
                    unsafe { sealed::Regs::from_ptr(REGS.0.get().cast()) }
                }

                fn state() -> &'static State {
                    static STATE: State = State::new();
                    &STATE
                }

                fn set_pins(_enabled: bool) {}
                fn enable_clock() {}
                fn irq_enable() {}
                fn irq_disable() {}
                fn irq_unpend() {}
            }

            impl Instance for $name {}
        };
    }

    struct CountingWaker {
        wakes: AtomicUsize,
    }

    impl CountingWaker {
        fn new() -> Arc<Self> {
            Arc::new(Self {
                wakes: AtomicUsize::new(0),
            })
        }

        fn count(&self) -> usize {
            self.wakes.load(Ordering::SeqCst)
        }
    }

    impl Wake for CountingWaker {
        fn wake(self: Arc<Self>) {
            self.wakes.fetch_add(1, Ordering::SeqCst);
        }

        fn wake_by_ref(self: &Arc<Self>) {
            self.wakes.fetch_add(1, Ordering::SeqCst);
        }
    }

    fn sim_write_int_fg<T: Instance>(raw: u8) {
        let ptr = T::regs().int_fg().as_ptr().cast::<u8>();
        unsafe { ptr.write_volatile(raw) };
    }

    fn sim_write_int_st<T: Instance>(endpoint: usize, token: Token, setup: bool) {
        let raw = (endpoint as u8 & 0x0F) | ((token as u8 & 0x03) << 4) | if setup { 1 << 7 } else { 0 };
        let ptr = T::regs().int_st().as_ptr().cast::<u8>();
        unsafe { ptr.write_volatile(raw) };
    }

    fn sim_write_rx_len<T: Instance>(len: u8) {
        let ptr = T::regs().rx_len().as_ptr().cast::<u8>();
        unsafe { ptr.write_volatile(len) };
    }

    const INT_FG_BUS_RST: u8 = 1 << 0;
    const INT_FG_TRANSFER: u8 = 1 << 1;
    const INT_FG_TOG_OK: u8 = 1 << 6;

    #[cfg(usb_ch583)]
    #[test]
    fn controllers_have_independent_state() {
        let first = <peripherals::USB as sealed::Instance>::state();
        let second = <peripherals::USB2 as sealed::Instance>::state();
        assert!(!core::ptr::eq(first, second));
        assert!(!core::ptr::eq(&first.bus_waker, &second.bus_waker));
        assert!(!core::ptr::eq(&first.ep_in_wakers[0], &second.ep_in_wakers[0]));
        assert!(!core::ptr::eq(&first.ep_out_wakers[0], &second.ep_out_wakers[0]));
    }

    #[test]
    fn controller_events_and_polled_mode_do_not_cross() {
        let mut first = Inner::new();
        let second = Inner::new();
        assert!(!first.polled);
        first.polled = true;
        first.events |= EVT_RESET;
        first.ep0_generation = 1;
        mask_set(&mut first.in_done, 1, true);
        assert!(first.polled);
        assert!(!second.polled);
        assert_eq!(second.events, 0);
        assert_eq!(second.ep0_generation, 0);
        assert!(!mask_has(second.in_done, 1));
    }

    #[test]
    fn allocator_supports_full_bidirectional_capacity_and_bounds_check() {
        const BUF_LEN: usize = buffer_size(&[64; EP_COUNT - 1], EP_COUNT - 1);
        static MEMORY: StaticByteBuffer<BUF_LEN> = StaticByteBuffer::new([0u8; BUF_LEN]);
        let peri = unsafe { TestUsb::steal() };
        let mut driver = Driver::new_polled(peri, MEMORY.take().unwrap()).unwrap();

        // Allocate all non-zero IN endpoints, then all non-zero OUT endpoints.
        for _ in 1..EP_COUNT {
            driver.alloc_endpoint_in(EndpointType::Interrupt, None, 64, 1).unwrap();
        }
        assert!(driver.alloc_endpoint_in(EndpointType::Interrupt, None, 64, 1).is_err());

        for _ in 1..EP_COUNT {
            driver.alloc_endpoint_out(EndpointType::Interrupt, None, 64, 1).unwrap();
        }
        assert!(driver.alloc_endpoint_out(EndpointType::Interrupt, None, 64, 1).is_err());

        // A small buffer rejects an allocation that overflows capacity cleanly.
        const TINY_LEN: usize = buffer_size(&[8], 0);
        static TINY: StaticByteBuffer<TINY_LEN> = StaticByteBuffer::new([0u8; TINY_LEN]);
        let peri2 = unsafe { TestUsb::steal() };
        let mut tiny_driver = Driver::new_polled(peri2, TINY.take().unwrap()).unwrap();
        tiny_driver
            .alloc_endpoint_in(EndpointType::Interrupt, None, 8, 1)
            .unwrap();
        assert!(tiny_driver.alloc_endpoint_out(EndpointType::Bulk, None, 64, 0).is_err());
    }

    #[test]
    fn composite_hid_vial_fits_on_all_chips() {
        // 3 IN (KB 8B, Mouse/Consumer 8B, Vial 32B) + 1 OUT (Vial 32B) = 4 endpoints.
        const BUF_LEN: usize = buffer_size(&[8, 8, 32], 1);
        assert_eq!(BUF_LEN, 3 + 64 + 8 + 8 + 32 + 64);

        static MEMORY: StaticByteBuffer<BUF_LEN> = StaticByteBuffer::new([0u8; BUF_LEN]);
        let peri = unsafe { TestUsb::steal() };
        let mut driver = Driver::new_polled(peri, MEMORY.take().unwrap()).unwrap();
        let kb = driver.alloc_endpoint_in(EndpointType::Interrupt, None, 8, 1).unwrap();
        let mouse = driver.alloc_endpoint_in(EndpointType::Interrupt, None, 8, 1).unwrap();
        let vial_in = driver.alloc_endpoint_in(EndpointType::Interrupt, None, 32, 1).unwrap();
        let vial_out = driver.alloc_endpoint_out(EndpointType::Interrupt, None, 32, 1).unwrap();

        assert_eq!(kb.info().addr.index(), 1);
        assert_eq!(mouse.info().addr.index(), 2);
        assert_eq!(vial_in.info().addr.index(), 3);
        #[cfg(usb_ch583)]
        assert_eq!(vial_out.info().addr.index(), 1);
        #[cfg(not(usb_ch583))]
        assert_eq!(vial_out.info().addr.index(), 5);
    }

    #[test]
    fn clear_feature_between_in_completion_and_poll_invalidates_write() {
        sim_usb!(SimClearFeature);
        const BUF_LEN: usize = buffer_size(&[64], 0);
        static MEMORY: StaticByteBuffer<BUF_LEN> = StaticByteBuffer::new([0u8; BUF_LEN]);

        let counter = CountingWaker::new();
        let waker = Waker::from(counter.clone());
        let mut cx = Context::from_waker(&waker);

        let peri = unsafe { SimClearFeature::steal() };
        let mut driver = Driver::new_polled(peri, MEMORY.take().unwrap()).unwrap();
        let mut ep_in = driver
            .alloc_endpoint_in(
                EndpointType::Bulk,
                Some(EndpointAddress::from_parts(1, Direction::In)),
                64,
                0,
            )
            .unwrap();
        let ep_addr = ep_in.info().addr;
        let (mut bus, _control) = driver.start(64);
        assert_eq!(pin!(bus.enable()).poll(&mut cx), Poll::Ready(()));
        sim_write_int_fg::<SimClearFeature>(0);
        bus.endpoint_set_enabled(ep_addr, true);

        {
            // Arm an IN packet; first poll leaves it in flight.
            let mut write_fut = pin!(ep_in.write(b"ping"));
            assert_eq!(write_fut.as_mut().poll(&mut cx), Poll::Pending);
            let ctrl = SimClearFeature::regs().uep1_ctrl().read();
            assert_eq!(ctrl.mask_uep_t_res(), Response::Ack as u8);
            assert!(!ctrl.uep_auto_tog());
            assert_eq!(SimClearFeature::regs().uep1_t_len().read().uep1_t_len(), 4);

            // Host ACKs the IN packet, setting `in_done` and waking the writer.
            let wakes_before = counter.count();
            sim_write_int_st::<SimClearFeature>(1, Token::In, false);
            sim_write_int_fg::<SimClearFeature>(INT_FG_TRANSFER);
            poll_hardware::<SimClearFeature>();
            sim_write_int_fg::<SimClearFeature>(0);
            assert!(counter.count() > wakes_before);
            let ctrl = SimClearFeature::regs().uep1_ctrl().read();
            assert_eq!(ctrl.mask_uep_t_res(), Response::Nak as u8);
            assert!(ctrl.uep_t_tog());

            // CLEAR_FEATURE(ENDPOINT_HALT) runs before the writer polls again.
            let wakes_before_clear = counter.count();
            bus.endpoint_set_stalled(ep_addr, false);
            assert!(counter.count() > wakes_before_clear);
            let ctrl = SimClearFeature::regs().uep1_ctrl().read();
            assert!(!ctrl.uep_t_tog());
            assert_eq!(ctrl.mask_uep_t_res(), Response::Nak as u8);

            // The writer must observe invalidation instead of hanging in Pending.
            assert_eq!(
                write_fut.as_mut().poll(&mut cx),
                Poll::Ready(Err(EndpointError::Disabled))
            );
        }

        // SET_FEATURE(ENDPOINT_HALT) invalidates an in-flight write, blocks
        // wait_enabled() until cleared, and CLEAR_FEATURE wakes it.
        {
            let mut stalled_write = pin!(ep_in.write(b"halt"));
            assert_eq!(stalled_write.as_mut().poll(&mut cx), Poll::Pending);
            bus.endpoint_set_stalled(ep_addr, true);
            assert!(bus.endpoint_is_stalled(ep_addr));
            assert_eq!(
                SimClearFeature::regs().uep1_ctrl().read().mask_uep_t_res(),
                Response::Stall as u8
            );
            assert_eq!(
                stalled_write.as_mut().poll(&mut cx),
                Poll::Ready(Err(EndpointError::Disabled))
            );
        }
        {
            let mut wait = pin!(ep_in.wait_enabled());
            assert_eq!(wait.as_mut().poll(&mut cx), Poll::Pending);
            bus.endpoint_set_stalled(ep_addr, false);
            assert!(!bus.endpoint_is_stalled(ep_addr));
            assert_eq!(wait.as_mut().poll(&mut cx), Poll::Ready(()));
        }

        // A subsequent write on the cleared endpoint completes normally.
        let mut next_write = pin!(ep_in.write(b"ok"));
        assert_eq!(next_write.as_mut().poll(&mut cx), Poll::Pending);
        sim_write_int_st::<SimClearFeature>(1, Token::In, false);
        sim_write_int_fg::<SimClearFeature>(INT_FG_TRANSFER);
        poll_hardware::<SimClearFeature>();
        sim_write_int_fg::<SimClearFeature>(0);
        assert_eq!(next_write.as_mut().poll(&mut cx), Poll::Ready(Ok(())));
    }

    #[test]
    fn reconfigure_invalidates_pending_in_and_out_transfers() {
        sim_usb!(SimReconfig);
        const BUF_LEN: usize = buffer_size(&[64], 1);
        static MEMORY: StaticByteBuffer<BUF_LEN> = StaticByteBuffer::new([0u8; BUF_LEN]);

        let counter = CountingWaker::new();
        let waker = Waker::from(counter.clone());
        let mut cx = Context::from_waker(&waker);

        let peri = unsafe { SimReconfig::steal() };
        let mut driver = Driver::new_polled(peri, MEMORY.take().unwrap()).unwrap();
        let mut ep_in = driver
            .alloc_endpoint_in(
                EndpointType::Bulk,
                Some(EndpointAddress::from_parts(1, Direction::In)),
                64,
                0,
            )
            .unwrap();
        let mut ep_out = driver
            .alloc_endpoint_out(
                EndpointType::Bulk,
                Some(EndpointAddress::from_parts(1, Direction::Out)),
                64,
                0,
            )
            .unwrap();
        let in_addr = ep_in.info().addr;
        let out_addr = ep_out.info().addr;
        let (mut bus, _control) = driver.start(64);
        assert_eq!(pin!(bus.enable()).poll(&mut cx), Poll::Ready(()));
        sim_write_int_fg::<SimReconfig>(0);
        bus.endpoint_set_enabled(in_addr, true);
        bus.endpoint_set_enabled(out_addr, true);

        let mut buf = [0u8; 64];
        let mut write_fut = pin!(ep_in.write(b"abc"));
        let mut read_fut = pin!(ep_out.read(&mut buf));
        assert_eq!(write_fut.as_mut().poll(&mut cx), Poll::Pending);
        assert_eq!(read_fut.as_mut().poll(&mut cx), Poll::Pending);

        // Disable and re-enable both directions before either task polls again.
        bus.endpoint_set_enabled(in_addr, false);
        bus.endpoint_set_enabled(in_addr, true);
        bus.endpoint_set_enabled(out_addr, false);
        bus.endpoint_set_enabled(out_addr, true);

        assert_eq!(
            write_fut.as_mut().poll(&mut cx),
            Poll::Ready(Err(EndpointError::Disabled))
        );
        assert_eq!(
            read_fut.as_mut().poll(&mut cx),
            Poll::Ready(Err(EndpointError::Disabled))
        );
    }

    #[test]
    fn waker_reentering_poll_hardware_does_not_alias_state() {
        sim_usb!(SimReentrant);
        const BUF_LEN: usize = buffer_size(&[64], 0);
        static MEMORY: StaticByteBuffer<BUF_LEN> = StaticByteBuffer::new([0u8; BUF_LEN]);

        struct ReentrantWaker {
            wakes: AtomicUsize,
            reentered: AtomicBool,
            saw_reset_event: AtomicBool,
        }

        impl Wake for ReentrantWaker {
            fn wake(self: Arc<Self>) {
                self.wakes.fetch_add(1, Ordering::SeqCst);
                if !self.reentered.swap(true, Ordering::SeqCst) {
                    // `inner.events` must already record reset and `with_state`
                    // must already be released when the waker runs.
                    let has_reset = with_state::<SimReentrant, _>(|inner| inner.events & EVT_RESET != 0);
                    self.saw_reset_event.store(has_reset, Ordering::SeqCst);
                    // Simulated RAM does not implement W1C, so `INT_FG` still
                    // has the reset bit set: `poll_hardware` passes its flag
                    // check and genuinely re-enters `with_state`.
                    poll_hardware::<SimReentrant>();
                }
            }

            fn wake_by_ref(self: &Arc<Self>) {
                Arc::clone(self).wake();
            }
        }

        let reentrant = Arc::new(ReentrantWaker {
            wakes: AtomicUsize::new(0),
            reentered: AtomicBool::new(false),
            saw_reset_event: AtomicBool::new(false),
        });
        let waker = Waker::from(reentrant.clone());
        let mut cx = Context::from_waker(&waker);

        let peri = unsafe { SimReentrant::steal() };
        let mut driver = Driver::new_polled(peri, MEMORY.take().unwrap()).unwrap();
        let mut ep_in = driver.alloc_endpoint_in(EndpointType::Bulk, None, 64, 0).unwrap();
        let ep_addr = ep_in.info().addr;
        let (mut bus, _control) = driver.start(64);
        assert_eq!(pin!(bus.enable()).poll(&mut cx), Poll::Ready(()));
        sim_write_int_fg::<SimReentrant>(0);
        bus.endpoint_set_enabled(ep_addr, true);

        // Register the re-entrant waker on the endpoint and trigger bus reset
        // through both `poll_hardware` and `InterruptHandler::on_interrupt`.
        let mut write_fut = pin!(ep_in.write(b"x"));
        assert_eq!(write_fut.as_mut().poll(&mut cx), Poll::Pending);

        sim_write_int_fg::<SimReentrant>(INT_FG_BUS_RST);
        poll_hardware::<SimReentrant>();
        sim_write_int_fg::<SimReentrant>(0);

        assert!(reentrant.reentered.load(Ordering::SeqCst));
        assert!(reentrant.saw_reset_event.load(Ordering::SeqCst));
        assert!(reentrant.wakes.load(Ordering::SeqCst) >= 1);
        assert_eq!(
            write_fut.as_mut().poll(&mut cx),
            Poll::Ready(Err(EndpointError::Disabled))
        );

        // Also cover the interrupt-handler entry point with a re-entrant bus waker.
        reentrant.reentered.store(false, Ordering::SeqCst);
        reentrant.saw_reset_event.store(false, Ordering::SeqCst);
        assert_eq!(pin!(bus.poll()).poll(&mut cx), Poll::Ready(Event::PowerDetected));
        assert_eq!(pin!(bus.poll()).poll(&mut cx), Poll::Ready(Event::Reset));
        {
            let mut bus_poll = pin!(bus.poll());
            assert_eq!(bus_poll.as_mut().poll(&mut cx), Poll::Pending);

            sim_write_int_fg::<SimReentrant>(INT_FG_BUS_RST);
            unsafe { InterruptHandler::<SimReentrant>::on_interrupt() };
            sim_write_int_fg::<SimReentrant>(0);

            assert!(reentrant.reentered.load(Ordering::SeqCst));
            assert!(reentrant.saw_reset_event.load(Ordering::SeqCst));
            assert_eq!(bus_poll.as_mut().poll(&mut cx), Poll::Ready(Event::Reset));
        }

        // Cover `with_state_polled` (polled-mode `Bus::poll`) with a pending
        // reset flag that wakes the re-entrant bus waker.
        reentrant.reentered.store(false, Ordering::SeqCst);
        reentrant.saw_reset_event.store(false, Ordering::SeqCst);
        let mut polled_bus = pin!(bus.poll());
        assert_eq!(polled_bus.as_mut().poll(&mut cx), Poll::Pending);
        sim_write_int_fg::<SimReentrant>(INT_FG_BUS_RST);
        assert_eq!(polled_bus.as_mut().poll(&mut cx), Poll::Ready(Event::Reset));
        sim_write_int_fg::<SimReentrant>(0);
        assert!(reentrant.reentered.load(Ordering::SeqCst));
    }

    #[test]
    fn bidirectional_endpoint_preserves_opposite_toggle_in_software() {
        sim_usb!(SimBidir);
        const BUF_LEN: usize = buffer_size(&[64], 1);
        static MEMORY: StaticByteBuffer<BUF_LEN> = StaticByteBuffer::new([0u8; BUF_LEN]);

        let counter = CountingWaker::new();
        let waker = Waker::from(counter.clone());
        let mut cx = Context::from_waker(&waker);

        let peri = unsafe { SimBidir::steal() };
        let mut driver = Driver::new_polled(peri, MEMORY.take().unwrap()).unwrap();
        let mut ep_in = driver
            .alloc_endpoint_in(
                EndpointType::Bulk,
                Some(EndpointAddress::from_parts(1, Direction::In)),
                64,
                0,
            )
            .unwrap();
        let mut ep_out = driver
            .alloc_endpoint_out(
                EndpointType::Bulk,
                Some(EndpointAddress::from_parts(1, Direction::Out)),
                64,
                0,
            )
            .unwrap();
        let in_addr = ep_in.info().addr;
        let out_addr = ep_out.info().addr;
        let (mut bus, _control) = driver.start(64);
        assert_eq!(pin!(bus.enable()).poll(&mut cx), Poll::Ready(()));
        sim_write_int_fg::<SimBidir>(0);
        bus.endpoint_set_enabled(in_addr, true);
        bus.endpoint_set_enabled(out_addr, true);

        // AUTO_TOG must stay disabled so hardware never mutates UEP1_CTRL.
        let ctrl = SimBidir::regs().uep1_ctrl().read();
        assert!(!ctrl.uep_auto_tog());
        assert!(!ctrl.uep_t_tog());
        assert!(!ctrl.uep_r_tog());

        // Arm OUT and IN concurrently on the same endpoint index.
        let mut rx_buf = [0u8; 64];
        {
            let mut read_fut = pin!(ep_out.read(&mut rx_buf));
            {
                let mut write_fut = pin!(ep_in.write(b"tx"));
                assert_eq!(read_fut.as_mut().poll(&mut cx), Poll::Pending);
                assert_eq!(write_fut.as_mut().poll(&mut cx), Poll::Pending);

                let ctrl = SimBidir::regs().uep1_ctrl().read();
                assert_eq!(ctrl.mask_uep_r_res(), Response::Ack as u8);
                assert_eq!(ctrl.mask_uep_t_res(), Response::Ack as u8);

                // Complete IN: only TX toggle flips and TX becomes NAK; RX stays ACK/DATA0.
                sim_write_int_st::<SimBidir>(1, Token::In, false);
                sim_write_int_fg::<SimBidir>(INT_FG_TRANSFER);
                poll_hardware::<SimBidir>();
                sim_write_int_fg::<SimBidir>(0);

                let ctrl = SimBidir::regs().uep1_ctrl().read();
                assert!(ctrl.uep_t_tog());
                assert_eq!(ctrl.mask_uep_t_res(), Response::Nak as u8);
                assert!(!ctrl.uep_r_tog());
                assert_eq!(ctrl.mask_uep_r_res(), Response::Ack as u8);
                assert_eq!(write_fut.as_mut().poll(&mut cx), Poll::Ready(Ok(())));
            }

            // Mismatched OUT toggle: packet discarded, RX toggle stays DATA0 and RX stays ACK.
            sim_write_rx_len::<SimBidir>(3);
            sim_write_int_st::<SimBidir>(1, Token::Out, false);
            sim_write_int_fg::<SimBidir>(INT_FG_TRANSFER);
            poll_hardware::<SimBidir>();
            sim_write_int_fg::<SimBidir>(0);

            let ctrl = SimBidir::regs().uep1_ctrl().read();
            assert!(!ctrl.uep_r_tog());
            assert_eq!(ctrl.mask_uep_r_res(), Response::Ack as u8);
            assert!(ctrl.uep_t_tog());

            // Accepted OUT packet: write payload into EP1 OUT DMA buffer, complete OUT.
            let out_dma = with_state::<SimBidir, _>(|inner| inner.ep_buffer_addr(1, Direction::Out));
            unsafe { buffer::write_volatile_bytes(out_dma, b"xyz") };
            sim_write_rx_len::<SimBidir>(3);
            sim_write_int_st::<SimBidir>(1, Token::Out, false);
            sim_write_int_fg::<SimBidir>(INT_FG_TRANSFER | INT_FG_TOG_OK);
            poll_hardware::<SimBidir>();
            sim_write_int_fg::<SimBidir>(0);

            let ctrl = SimBidir::regs().uep1_ctrl().read();
            assert!(ctrl.uep_r_tog());
            assert_eq!(ctrl.mask_uep_r_res(), Response::Nak as u8);
            assert!(ctrl.uep_t_tog());
            assert_eq!(read_fut.as_mut().poll(&mut cx), Poll::Ready(Ok(3)));
        }
        assert_eq!(&rx_buf[..3], b"xyz");
    }

    #[test]
    fn forgotten_bus_is_quiesced_when_reinitializing_driver() {
        sim_usb!(SimForget);
        const SMALL_LEN: usize = buffer_size(&[8], 0);
        const BIG_LEN: usize = buffer_size(&[64], 0);
        static SMALL_MEM: StaticByteBuffer<SMALL_LEN> = StaticByteBuffer::new([0u8; SMALL_LEN]);
        static BIG_MEM: StaticByteBuffer<BIG_LEN> = StaticByteBuffer::new([0u8; BIG_LEN]);

        let counter = CountingWaker::new();
        let waker = Waker::from(counter);
        let mut cx = Context::from_waker(&waker);

        let mut peri = unsafe { SimForget::steal() };
        let ep_addr = EndpointAddress::from_parts(1, Direction::In);
        {
            let mut driver = Driver::new_polled(peri.reborrow(), SMALL_MEM.take().unwrap()).unwrap();
            let ep_small = driver
                .alloc_endpoint_in(EndpointType::Interrupt, Some(ep_addr), 8, 1)
                .unwrap();
            let (mut bus, control) = driver.start(64);
            assert_eq!(pin!(bus.enable()).poll(&mut cx), Poll::Ready(()));
            bus.endpoint_set_enabled(ep_addr, true);
            drop(ep_small);
            drop(control);
            core::mem::forget(bus);
        }

        // Reinitializing the controller must quiesce hardware and clear
        // `powered` before `start()`, so a newly allocated larger endpoint
        // cannot write into the forgotten driver's smaller arena.
        let mut driver2 = Driver::new_polled(peri, BIG_MEM.take().unwrap()).unwrap();
        let mut ep_big = driver2
            .alloc_endpoint_in(EndpointType::Bulk, Some(ep_addr), 64, 0)
            .unwrap();
        assert!(!with_state::<SimForget, _>(|inner| inner.powered));
        assert_eq!(
            pin!(ep_big.write(&[0xAA; 64])).poll(&mut cx),
            Poll::Ready(Err(EndpointError::Disabled))
        );
    }

    #[test]
    fn stale_latched_out_after_clear_feature_preserves_data0_toggle() {
        sim_usb!(SimClearOut);
        const BUF_LEN: usize = buffer_size(&[], 1);
        static MEMORY: StaticByteBuffer<BUF_LEN> = StaticByteBuffer::new([0u8; BUF_LEN]);

        let counter = CountingWaker::new();
        let waker = Waker::from(counter);
        let mut cx = Context::from_waker(&waker);

        let peri = unsafe { SimClearOut::steal() };
        let mut driver = Driver::new_polled(peri, MEMORY.take().unwrap()).unwrap();
        let mut ep_out = driver
            .alloc_endpoint_out(
                EndpointType::Bulk,
                Some(EndpointAddress::from_parts(1, Direction::Out)),
                64,
                0,
            )
            .unwrap();
        let ep_addr = ep_out.info().addr;
        let (mut bus, _control) = driver.start(64);
        assert_eq!(pin!(bus.enable()).poll(&mut cx), Poll::Ready(()));
        sim_write_int_fg::<SimClearOut>(0);
        bus.endpoint_set_enabled(ep_addr, true);

        let mut buf = [0u8; 64];
        {
            let mut read_fut = pin!(ep_out.read(&mut buf));
            assert_eq!(read_fut.as_mut().poll(&mut cx), Poll::Pending);

            // Latch an OUT transfer in hardware, then run CLEAR_FEATURE before
            // the interrupt handler services it.
            let out_dma = with_state::<SimClearOut, _>(|inner| inner.ep_buffer_addr(1, Direction::Out));
            unsafe { buffer::write_volatile_bytes(out_dma, b"old") };
            sim_write_rx_len::<SimClearOut>(3);
            sim_write_int_st::<SimClearOut>(1, Token::Out, false);
            sim_write_int_fg::<SimClearOut>(INT_FG_TRANSFER | INT_FG_TOG_OK);

            bus.endpoint_set_stalled(ep_addr, false);
            poll_hardware::<SimClearOut>();
            sim_write_int_fg::<SimClearOut>(0);

            // The stale completion must not flip RX toggle away from DATA0 or
            // mark `out_done`.
            let ctrl = SimClearOut::regs().uep1_ctrl().read();
            assert!(!ctrl.uep_r_tog());
            assert_eq!(ctrl.mask_uep_r_res(), Response::Nak as u8);
            assert_eq!(
                read_fut.as_mut().poll(&mut cx),
                Poll::Ready(Err(EndpointError::Disabled))
            );
        }

        // A fresh read arms ACK and receives the post-CLEAR_FEATURE packet.
        {
            let mut next_read = pin!(ep_out.read(&mut buf));
            assert_eq!(next_read.as_mut().poll(&mut cx), Poll::Pending);
            let out_dma = with_state::<SimClearOut, _>(|inner| inner.ep_buffer_addr(1, Direction::Out));
            unsafe { buffer::write_volatile_bytes(out_dma, b"new!") };
            sim_write_rx_len::<SimClearOut>(4);
            sim_write_int_st::<SimClearOut>(1, Token::Out, false);
            sim_write_int_fg::<SimClearOut>(INT_FG_TRANSFER | INT_FG_TOG_OK);
            poll_hardware::<SimClearOut>();
            sim_write_int_fg::<SimClearOut>(0);
            assert_eq!(next_read.as_mut().poll(&mut cx), Poll::Ready(Ok(4)));
        }
        assert_eq!(&buf[..4], b"new!");
    }

    #[test]
    fn ep0_clear_feature_preserves_status_data1_toggle() {
        use driver::ControlPipe as _;

        sim_usb!(SimEp0Clear);
        const BUF_LEN: usize = buffer_size(&[], 0);
        static MEMORY: StaticByteBuffer<BUF_LEN> = StaticByteBuffer::new([0u8; BUF_LEN]);

        let counter = CountingWaker::new();
        let waker = Waker::from(counter);
        let mut cx = Context::from_waker(&waker);

        let peri = unsafe { SimEp0Clear::steal() };
        let driver = Driver::new_polled(peri, MEMORY.take().unwrap()).unwrap();
        let (mut bus, mut control) = driver.start(64);
        assert_eq!(pin!(bus.enable()).poll(&mut cx), Poll::Ready(()));
        sim_write_int_fg::<SimEp0Clear>(0);

        // Deliver a SETUP packet for CLEAR_FEATURE(ENDPOINT_HALT) on EP0 IN.
        let ep0_dma = with_state::<SimEp0Clear, _>(|inner| inner.ep_dma_base[0]);
        let setup_bytes = [0x02, 0x01, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00];
        unsafe { buffer::write_volatile_bytes(ep0_dma, &setup_bytes) };
        sim_write_int_st::<SimEp0Clear>(0, Token::Idle, true);
        sim_write_int_fg::<SimEp0Clear>(INT_FG_TRANSFER);
        poll_hardware::<SimEp0Clear>();
        sim_write_int_fg::<SimEp0Clear>(0);

        assert_eq!(pin!(control.setup()).poll(&mut cx), Poll::Ready(setup_bytes));
        bus.endpoint_set_stalled(EndpointAddress::from_parts(0, Direction::In), false);
        bus.endpoint_set_stalled(EndpointAddress::from_parts(0, Direction::Out), false);

        // Status IN must still be armed with DATA1.
        let mut accept_fut = pin!(control.accept());
        assert_eq!(accept_fut.as_mut().poll(&mut cx), Poll::Pending);
        let ctrl = SimEp0Clear::regs().uep0_ctrl().read();
        assert!(ctrl.uep_t_tog());
        assert_eq!(ctrl.mask_uep_t_res(), Response::Ack as u8);

        sim_write_int_st::<SimEp0Clear>(0, Token::In, false);
        sim_write_int_fg::<SimEp0Clear>(INT_FG_TRANSFER);
        poll_hardware::<SimEp0Clear>();
        sim_write_int_fg::<SimEp0Clear>(0);
        assert_eq!(accept_fut.as_mut().poll(&mut cx), Poll::Ready(()));
    }
}
