//! Low-level USBFS endpoint register accessors.
//!
//! Each endpoint's control register is a distinct PAC type with identical
//! bitfields, so `modify_ctrl!` and `read_ctrl!` dispatch by index. On
//! `usb_ch583` (`EP_COUNT = 4`), arms for endpoints 4–7 are omitted at compile
//! time.

use embassy_usb_driver::Direction;

use super::buffer::dma_address;
use super::{mask_has, Inner, Instance};

/// Token in `INT_ST.MASK_UIS_TOKEN`.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Token {
    Out = 0,
    Sof = 1,
    In = 2,
    Idle = 3,
}

impl Token {
    pub(super) fn from_bits(bits: u8) -> Self {
        match bits & 0b11 {
            1 => Token::Sof,
            2 => Token::In,
            3 => Token::Idle,
            _ => Token::Out,
        }
    }
}

/// Handshake response in `UEPn_CTRL`.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(super) enum Response {
    Ack = 0b00,
    Nak = 0b10,
    Stall = 0b11,
}

macro_rules! modify_ctrl {
    ($regs:expr, $index:expr, |$w:ident| $body:expr) => {
        match $index {
            0 => $regs.uep0_ctrl().modify(|$w| $body),
            1 => $regs.uep1_ctrl().modify(|$w| $body),
            2 => $regs.uep2_ctrl().modify(|$w| $body),
            #[cfg(usb_ch583)]
            _ => $regs.uep3_ctrl().modify(|$w| $body),
            #[cfg(not(usb_ch583))]
            3 => $regs.uep3_ctrl().modify(|$w| $body),
            #[cfg(not(usb_ch583))]
            4 => $regs.uep4_ctrl().modify(|$w| $body),
            #[cfg(not(usb_ch583))]
            5 => $regs.uep5_ctrl().modify(|$w| $body),
            #[cfg(not(usb_ch583))]
            6 => $regs.uep6_ctrl().modify(|$w| $body),
            #[cfg(not(usb_ch583))]
            _ => $regs.uep7_ctrl().modify(|$w| $body),
        }
    };
}

macro_rules! read_ctrl {
    ($regs:expr, $index:expr, |$w:ident| $body:expr) => {
        match $index {
            0 => {
                let $w = $regs.uep0_ctrl().read();
                $body
            }
            1 => {
                let $w = $regs.uep1_ctrl().read();
                $body
            }
            2 => {
                let $w = $regs.uep2_ctrl().read();
                $body
            }
            #[cfg(usb_ch583)]
            _ => {
                let $w = $regs.uep3_ctrl().read();
                $body
            }
            #[cfg(not(usb_ch583))]
            3 => {
                let $w = $regs.uep3_ctrl().read();
                $body
            }
            #[cfg(not(usb_ch583))]
            4 => {
                let $w = $regs.uep4_ctrl().read();
                $body
            }
            #[cfg(not(usb_ch583))]
            5 => {
                let $w = $regs.uep5_ctrl().read();
                $body
            }
            #[cfg(not(usb_ch583))]
            6 => {
                let $w = $regs.uep6_ctrl().read();
                $body
            }
            #[cfg(not(usb_ch583))]
            _ => {
                let $w = $regs.uep7_ctrl().read();
                $body
            }
        }
    };
}

#[inline]
pub(super) fn set_ep0_dma<T: Instance>(address: usize) {
    T::regs().uep0_dma().write(|w| w.set_uep0_dma(dma_address(address)));
}

#[inline]
pub(super) fn hardware_setup_pending<T: Instance>() -> bool {
    let regs = T::regs();
    regs.int_fg().read().uif_transfer() && regs.int_st().read().uis_setup_act()
}

#[inline(never)]
pub(super) fn set_response<T: Instance>(index: usize, direction: Direction, response: Response) {
    let regs = T::regs();
    modify_ctrl!(regs, index, |w| {
        match direction {
            Direction::In => w.set_mask_uep_t_res(response as u8),
            Direction::Out => w.set_mask_uep_r_res(response as u8),
        }
    });
}

#[inline(never)]
pub(super) fn endpoint_response<T: Instance>(index: usize, direction: Direction) -> Response {
    let regs = T::regs();
    let bits = read_ctrl!(regs, index, |w| {
        match direction {
            Direction::In => w.mask_uep_t_res(),
            Direction::Out => w.mask_uep_r_res(),
        }
    });
    match bits {
        0b00 => Response::Ack,
        0b11 => Response::Stall,
        _ => Response::Nak,
    }
}

#[inline(never)]
pub(super) fn set_toggle<T: Instance>(index: usize, direction: Direction, data1: bool) {
    let regs = T::regs();
    modify_ctrl!(regs, index, |w| {
        match direction {
            Direction::In => w.set_uep_t_tog(data1),
            Direction::Out => w.set_uep_r_tog(data1),
        }
    });
}

#[inline(never)]
pub(super) fn flip_toggle<T: Instance>(index: usize, direction: Direction) {
    let regs = T::regs();
    modify_ctrl!(regs, index, |w| {
        match direction {
            Direction::In => w.set_uep_t_tog(!w.uep_t_tog()),
            Direction::Out => w.set_uep_r_tog(!w.uep_r_tog()),
        }
    });
}

#[inline(never)]
pub(super) fn nak_and_flip_toggle<T: Instance>(index: usize, direction: Direction) {
    let regs = T::regs();
    modify_ctrl!(regs, index, |w| {
        match direction {
            Direction::In => {
                w.set_mask_uep_t_res(Response::Nak as u8);
                w.set_uep_t_tog(!w.uep_t_tog());
            }
            Direction::Out => {
                w.set_mask_uep_r_res(Response::Nak as u8);
                w.set_uep_r_tog(!w.uep_r_tog());
            }
        }
    });
}

#[inline(never)]
pub(super) fn set_tx_len<T: Instance>(index: usize, len: u8) {
    let regs = T::regs();
    match index {
        0 => regs.uep0_t_len().write(|w| w.set_uep0_t_len(len)),
        1 => regs.uep1_t_len().write(|w| w.set_uep1_t_len(len)),
        2 => regs.uep2_t_len().write(|w| w.set_uep2_t_len(len)),
        #[cfg(usb_ch583)]
        _ => regs.uep3_t_len().write(|w| w.set_uep3_t_len(len)),
        #[cfg(not(usb_ch583))]
        3 => regs.uep3_t_len().write(|w| w.set_uep3_t_len(len)),
        #[cfg(not(usb_ch583))]
        4 => regs.uep4_t_len().write(|w| w.set_uep4_t_len(len)),
        #[cfg(not(usb_ch583))]
        5 => regs.uep5_t_len().write(|w| w.set_uep5_t_len(len)),
        #[cfg(not(usb_ch583))]
        6 => regs.uep6_t_len().write(|w| w.set_uep6_t_len(len)),
        #[cfg(not(usb_ch583))]
        _ => regs.uep7_t_len().write(|w| w.set_uep7_t_len(len)),
    }
}

/// Program `UEPn_DMA`, `UEPn_MOD` (`RX_EN`/`TX_EN` from the allocated topology),
/// and disable hardware `AUTO_TOG` for a non-zero endpoint without disturbing
/// handshake responses or toggles.
#[inline(never)]
pub(super) fn program_endpoint_mod_and_dma<T: Instance>(inner: &Inner, index: usize) {
    let regs = T::regs();
    let rx = mask_has(inner.alloc_out, index);
    let tx = mask_has(inner.alloc_in, index);
    let base = inner.ep_dma_base[index];

    match index {
        1 => {
            if rx || tx {
                regs.uep1_dma().write(|w| w.set_uep1_dma(dma_address(base)));
            }
            regs.uep4_1_mod().modify(|w| {
                w.set_uep1_buf_mod(false);
                w.set_uep1_rx_en(rx);
                w.set_uep1_tx_en(tx);
            });
        }
        2 => {
            if rx || tx {
                regs.uep2_dma().write(|w| w.set_uep2_dma(dma_address(base)));
            }
            regs.uep2_3_mod().modify(|w| {
                w.set_uep2_buf_mod(false);
                w.set_uep2_rx_en(rx);
                w.set_uep2_tx_en(tx);
            });
        }
        #[cfg(usb_ch583)]
        _ => {
            if rx || tx {
                regs.uep3_dma().write(|w| w.set_uep3_dma(dma_address(base)));
            }
            regs.uep2_3_mod().modify(|w| {
                w.set_uep3_buf_mod(false);
                w.set_uep3_rx_en(rx);
                w.set_uep3_tx_en(tx);
            });
        }
        #[cfg(not(usb_ch583))]
        3 => {
            if rx || tx {
                regs.uep3_dma().write(|w| w.set_uep3_dma(dma_address(base)));
            }
            regs.uep2_3_mod().modify(|w| {
                w.set_uep3_buf_mod(false);
                w.set_uep3_rx_en(rx);
                w.set_uep3_tx_en(tx);
            });
        }
        #[cfg(not(usb_ch583))]
        4 => {
            regs.uep4_1_mod().modify(|w| {
                w.set_uep4_rx_en(rx);
                w.set_uep4_tx_en(tx);
            });
        }
        #[cfg(not(usb_ch583))]
        5 => {
            if rx || tx {
                regs.uep5_dma().write(|w| w.set_uep5_dma(dma_address(base)));
            }
            regs.uep567_mod().modify(|w| {
                w.set_uep5_rx_en(rx);
                w.set_uep5_tx_en(tx);
            });
        }
        #[cfg(not(usb_ch583))]
        6 => {
            if rx || tx {
                regs.uep6_dma().write(|w| w.set_uep6_dma(dma_address(base)));
            }
            regs.uep567_mod().modify(|w| {
                w.set_uep6_rx_en(rx);
                w.set_uep6_tx_en(tx);
            });
        }
        #[cfg(not(usb_ch583))]
        _ => {
            if rx || tx {
                regs.uep7_dma().write(|w| w.set_uep7_dma(dma_address(base)));
            }
            regs.uep567_mod().modify(|w| {
                w.set_uep7_rx_en(rx);
                w.set_uep7_tx_en(tx);
            });
        }
    }

    if rx || tx {
        // Keep `AUTO_TOG` disabled on all endpoints so hardware never mutates
        // `UEPn_CTRL` concurrently with software updating the opposite
        // direction of a bidirectional endpoint or re-polling an OUT read.
        modify_ctrl!(regs, index, |w| w.set_uep_auto_tog(false));
    }
}
