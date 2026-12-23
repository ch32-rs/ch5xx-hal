#![no_std]
#![allow(dead_code)]

// Compile production modules directly. QingKe's runtime and critical-section
// implementation require a RISC-V target.
use core::sync::atomic;

#[path = "../../src/dma/address.rs"]
mod address;
#[path = "../../src/dma/buffer.rs"]
mod buffer;
#[path = "../../src/delay/calibration.rs"]
mod calibration;
#[path = "../../src/embassy/reload_math.rs"]
mod reload_math;
#[path = "../../src/embassy/time_scale.rs"]
mod time_scale;
#[path = "../../src/timer/types.rs"]
mod timer_types;
