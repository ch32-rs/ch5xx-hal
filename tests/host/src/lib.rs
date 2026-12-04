//! The NFC protocol modules of `ch5xx-hal`, built for the host so that their
//! unit tests run with `cargo test`. Each module is the HAL's own file; this
//! crate only gives them the `crate::atomic` and `crate::nfc` paths they use.
#![allow(dead_code)]

pub mod atomic {
    pub use core::sync::atomic::*;
}

pub mod nfc;
