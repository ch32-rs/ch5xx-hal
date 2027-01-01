//! Non-zero IN and OUT endpoints.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use embassy_usb_driver as driver;
use embassy_usb_driver::{Direction, EndpointError, EndpointInfo};

use super::buffer::{read_volatile_bytes, write_volatile_bytes};
use super::regs::{set_response, set_tx_len, Response};
use super::{mask_has, mask_set, with_state_polled, Instance};
use crate::atomic::{compiler_fence, Ordering};

/// Marker for the IN direction.
pub enum In {}
/// Marker for the OUT direction.
pub enum Out {}

/// One allocated endpoint.
pub struct Endpoint<'d, T: Instance, D> {
    info: EndpointInfo,
    _phantom: PhantomData<(&'d mut T, D)>,
}

impl<'d, T: Instance, D> Endpoint<'d, T, D> {
    pub(super) fn new(info: EndpointInfo) -> Self {
        Self {
            info,
            _phantom: PhantomData,
        }
    }
}

impl<'d, T: Instance, D> driver::Endpoint for Endpoint<'d, T, D> {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        let index = self.info.addr.index();
        let direction = self.info.addr.direction();
        poll_fn(|cx| {
            match direction {
                Direction::In => T::state().ep_in_wakers[index].register(cx.waker()),
                Direction::Out => T::state().ep_out_wakers[index].register(cx.waker()),
            }
            with_state_polled::<T, _>(|inner| {
                let ready = match direction {
                    Direction::In => mask_has(inner.enabled_in, index) && !mask_has(inner.stalled_in, index),
                    Direction::Out => mask_has(inner.enabled_out, index) && !mask_has(inner.stalled_out, index),
                };
                if inner.powered && ready {
                    Poll::Ready(())
                } else {
                    Poll::Pending
                }
            })
        })
        .await;
    }
}

impl<'d, T: Instance> driver::EndpointOut for Endpoint<'d, T, Out> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let index = self.info.addr.index();
        let mut generation = None;
        let (len, addr) = poll_fn(|cx| {
            T::state().ep_out_wakers[index].register(cx.waker());
            with_state_polled::<T, _>(|inner| {
                if !inner.powered || !mask_has(inner.enabled_out, index) || mask_has(inner.stalled_out, index) {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                let expected = *generation.get_or_insert(inner.out_gen[index]);
                if inner.out_gen[index] != expected {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if mask_has(inner.out_done, index) {
                    mask_set(&mut inner.out_done, index, false);
                    Poll::Ready(Ok((
                        inner.out_len[index] as usize,
                        inner.ep_buffer_addr(index, Direction::Out),
                    )))
                } else {
                    // Arm ACK only when there is no completed packet to consume.
                    mask_set(&mut inner.rx_busy, index, true);
                    set_response::<T>(index, Direction::Out, Response::Ack);
                    Poll::Pending
                }
            })
        })
        .await?;

        if len > buf.len() || len > usize::from(self.info.max_packet_size) {
            return Err(EndpointError::BufferOverflow);
        }
        // Hardware set OUT = NAK before setting `out_done`, so this buffer is
        // exclusively owned by software until the next `read()` arms ACK.
        unsafe { read_volatile_bytes(addr, &mut buf[..len]) };
        Ok(len)
    }
}

impl<'d, T: Instance> driver::EndpointIn for Endpoint<'d, T, In> {
    async fn write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        let index = self.info.addr.index();
        if buf.len() > usize::from(self.info.max_packet_size) {
            return Err(EndpointError::BufferOverflow);
        }

        // Wait if a previously canceled `write()` still has a packet armed in
        // hardware so we never overwrite an in-flight DMA buffer.
        let mut generation = None;
        let addr = poll_fn(|cx| {
            T::state().ep_in_wakers[index].register(cx.waker());
            with_state_polled::<T, _>(|inner| {
                if !inner.powered || !mask_has(inner.enabled_in, index) || mask_has(inner.stalled_in, index) {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                let expected = *generation.get_or_insert(inner.in_gen[index]);
                if inner.in_gen[index] != expected {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if mask_has(inner.tx_busy, index) {
                    Poll::Pending
                } else {
                    Poll::Ready(Ok(inner.ep_buffer_addr(index, Direction::In)))
                }
            })
        })
        .await?;
        let expected = generation.expect("poll_fn recorded generation");

        // Hardware IN is NAK and `tx_busy` is false: copy outside critical sections.
        unsafe { write_volatile_bytes(addr, buf) };
        compiler_fence(Ordering::SeqCst);

        with_state_polled::<T, _>(|inner| {
            if !inner.powered
                || !mask_has(inner.enabled_in, index)
                || mask_has(inner.stalled_in, index)
                || inner.in_gen[index] != expected
            {
                return Err(EndpointError::Disabled);
            }
            mask_set(&mut inner.in_done, index, false);
            mask_set(&mut inner.tx_busy, index, true);
            set_tx_len::<T>(index, buf.len() as u8);
            set_response::<T>(index, Direction::In, Response::Ack);
            Ok(())
        })?;

        poll_fn(|cx| {
            T::state().ep_in_wakers[index].register(cx.waker());
            with_state_polled::<T, _>(|inner| {
                if !inner.powered
                    || !mask_has(inner.enabled_in, index)
                    || mask_has(inner.stalled_in, index)
                    || inner.in_gen[index] != expected
                {
                    Poll::Ready(Err(EndpointError::Disabled))
                } else if mask_has(inner.in_done, index) {
                    mask_set(&mut inner.in_done, index, false);
                    Poll::Ready(Ok(()))
                } else {
                    Poll::Pending
                }
            })
        })
        .await
    }
}
