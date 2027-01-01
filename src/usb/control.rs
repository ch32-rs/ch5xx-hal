//! Endpoint 0 control pipe with explicit state machine and fixed 64-byte DMA buffer.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_usb_driver as driver;
use embassy_usb_driver::{Direction, EndpointError};

use super::buffer::{read_volatile_bytes, write_volatile_bytes};
use super::regs::{flip_toggle, hardware_setup_pending, set_response, set_toggle, Response};
use super::{mask_has, mask_set, with_state_polled, Instance};
use crate::atomic::{compiler_fence, Ordering};

/// Explicit EP0 control-transfer state machine.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Ep0State {
    /// Waiting for the next SETUP (`OUT = ACK`, `IN = NAK`).
    Idle,
    /// Active control transfer between stages (`OUT = NAK`, `IN = NAK`).
    Setup,
    /// Waiting for an EP0 OUT data or status packet (`OUT = ACK`).
    DataOut,
    /// Rejected request (`OUT = STALL`, `IN = STALL`) until next SETUP or reset.
    Stalled,
}

/// Endpoint 0, both directions.
pub struct ControlPipe<'d, T: Instance> {
    max_packet_size: usize,
    generation: u32,
    _phantom: PhantomData<&'d mut T>,
}

impl<T: Instance> ControlPipe<'_, T> {
    pub(super) fn new(max_packet_size: usize, generation: u32) -> Self {
        Self {
            max_packet_size,
            generation,
            _phantom: PhantomData,
        }
    }

    fn accept_status(&mut self) -> Result<(), EndpointError> {
        with_state_polled::<T, _>(|inner| {
            if !inner.ep0_current(self.generation) || hardware_setup_pending::<T>() {
                return Err(EndpointError::Disabled);
            }
            mask_set(&mut inner.in_done, 0, false);
            mask_set(&mut inner.tx_busy, 0, true);
            T::regs().uep0_t_len().write(|w| w.set_uep0_t_len(0));
            set_toggle::<T>(0, Direction::In, true);
            set_response::<T>(0, Direction::In, Response::Ack);
            Ok(())
        })
    }

    async fn accept_status_wait(&mut self) -> Result<(), EndpointError> {
        self.accept_status()?;
        wait_ep0::<T>(Direction::In, self.generation).await
    }

    fn enter_idle_if_current(&self) {
        with_state_polled::<T, _>(|inner| {
            if inner.ep0_current(self.generation) && !hardware_setup_pending::<T>() {
                inner.ep0_state = Ep0State::Idle;
                set_response::<T>(0, Direction::Out, Response::Ack);
            }
        });
    }
}

/// Wait for one endpoint 0 completion. A new SETUP or reset abandons the stage.
async fn wait_ep0<T: Instance>(direction: Direction, generation: u32) -> Result<(), EndpointError> {
    poll_fn(|cx| {
        match direction {
            Direction::In => T::state().ep_in_wakers[0].register(cx.waker()),
            Direction::Out => T::state().ep_out_wakers[0].register(cx.waker()),
        }
        with_state_polled::<T, _>(|inner| {
            if !inner.ep0_current(generation) {
                return Poll::Ready(Err(EndpointError::Disabled));
            }
            let mask = match direction {
                Direction::In => &mut inner.in_done,
                Direction::Out => &mut inner.out_done,
            };
            if mask_has(*mask, 0) {
                mask_set(mask, 0, false);
                Poll::Ready(Ok(()))
            } else {
                Poll::Pending
            }
        })
    })
    .await
}

impl<'d, T: Instance> driver::ControlPipe for ControlPipe<'d, T> {
    fn max_packet_size(&self) -> usize {
        self.max_packet_size
    }

    async fn setup(&mut self) -> [u8; 8] {
        let (packet, generation) = poll_fn(|cx| {
            T::state().ep_out_wakers[0].register(cx.waker());
            with_state_polled::<T, _>(|inner| {
                if inner.ep0_setup {
                    inner.ep0_setup = false;
                    Poll::Ready((inner.ep0_setup_packet, inner.ep0_generation))
                } else {
                    // Only re-arm Idle OUT=ACK when in `Ep0State::Idle`; leave
                    // `Ep0State::Stalled` (set by `reject()`) intact until the
                    // next SETUP arrives.
                    if inner.powered && inner.ep0_state == Ep0State::Idle {
                        set_response::<T>(0, Direction::Out, Response::Ack);
                    }
                    Poll::Pending
                }
            })
        })
        .await;
        self.generation = generation;
        packet
    }

    async fn data_out(&mut self, buf: &mut [u8], _first: bool, _last: bool) -> Result<usize, EndpointError> {
        poll_fn(|cx| {
            T::state().ep_out_wakers[0].register(cx.waker());
            with_state_polled::<T, _>(|inner| {
                if !inner.ep0_current(self.generation) || hardware_setup_pending::<T>() {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if !mask_has(inner.out_done, 0) {
                    inner.ep0_state = Ep0State::DataOut;
                    set_response::<T>(0, Direction::Out, Response::Ack);
                    return Poll::Pending;
                }
                mask_set(&mut inner.out_done, 0, false);
                let len = inner.out_len[0] as usize;
                if len > buf.len() || len > self.max_packet_size {
                    return Poll::Ready(Err(EndpointError::BufferOverflow));
                }
                unsafe { read_volatile_bytes(inner.ep_dma_base[0], &mut buf[..len]) };
                compiler_fence(Ordering::SeqCst);
                if hardware_setup_pending::<T>() {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                flip_toggle::<T>(0, Direction::Out);
                Poll::Ready(Ok(len))
            })
        })
        .await
    }

    async fn data_in(&mut self, data: &[u8], _first: bool, last: bool) -> Result<(), EndpointError> {
        if data.len() > self.max_packet_size {
            return Err(EndpointError::BufferOverflow);
        }

        with_state_polled::<T, _>(|inner| {
            if !inner.ep0_current(self.generation) || hardware_setup_pending::<T>() {
                return Err(EndpointError::Disabled);
            }
            if !data.is_empty() {
                unsafe { write_volatile_bytes(inner.ep_dma_base[0], data) };
                compiler_fence(Ordering::SeqCst);
                if hardware_setup_pending::<T>() {
                    return Err(EndpointError::Disabled);
                }
            }
            mask_set(&mut inner.in_done, 0, false);
            mask_set(&mut inner.tx_busy, 0, true);
            T::regs().uep0_t_len().write(|w| w.set_uep0_t_len(data.len() as u8));
            set_response::<T>(0, Direction::In, Response::Ack);
            Ok(())
        })?;

        wait_ep0::<T>(Direction::In, self.generation).await?;

        with_state_polled::<T, _>(|inner| {
            if !inner.ep0_current(self.generation) || hardware_setup_pending::<T>() {
                return Err(EndpointError::Disabled);
            }
            flip_toggle::<T>(0, Direction::In);
            if last {
                // The status stage of a control read is an empty OUT, still DATA1.
                inner.ep0_state = Ep0State::DataOut;
                set_response::<T>(0, Direction::Out, Response::Ack);
            }
            Ok(())
        })?;

        if last {
            wait_ep0::<T>(Direction::Out, self.generation).await?;
            self.enter_idle_if_current();
        }
        Ok(())
    }

    async fn accept(&mut self) {
        // The status stage of a control write is an empty IN.
        if self.accept_status_wait().await.is_ok() {
            self.enter_idle_if_current();
        }
    }

    async fn reject(&mut self) {
        with_state_polled::<T, _>(|inner| {
            if inner.ep0_current(self.generation) && !hardware_setup_pending::<T>() {
                inner.ep0_state = Ep0State::Stalled;
                set_response::<T>(0, Direction::In, Response::Stall);
                set_response::<T>(0, Direction::Out, Response::Stall);
            }
        });
    }

    async fn accept_set_address(&mut self, addr: u8) {
        if self.accept_status_wait().await.is_ok() {
            with_state_polled::<T, _>(|inner| {
                if inner.ep0_current(self.generation) && !hardware_setup_pending::<T>() {
                    T::regs().dev_ad().write(|w| w.set_mask_usb_addr(addr));
                    inner.ep0_state = Ep0State::Idle;
                    set_response::<T>(0, Direction::Out, Response::Ack);
                }
            });
        }
    }
}
