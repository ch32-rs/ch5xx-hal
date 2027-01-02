//! Caller-supplied SRAM arena and two-phase endpoint DMA layout for USBFS.
//!
//! WCH USBFS endpoints address main SRAM directly through `UEPn_DMA` (17-bit
//! offset on CH581/CH584/CH585, 14-bit on CH573, 16-bit elsewhere) with 4-byte
//! alignment:
//!
//! - When an endpoint enables only one direction, hardware uses `UEPn_DMA + 0`.
//! - When an endpoint enables both RX and TX (`BUF_MOD = 0`), hardware splits
//!   the buffer into `[RX 64 B | TX <=64 B]` starting at `UEPn_DMA`.
//! - Endpoint 4 has no DMA register of its own; its buffer immediately follows
//!   endpoint 0's (`UEP0_DMA + 64`, plus `+128` for TX when bidirectional).
//!   Endpoint 0 uses a single fixed 64-byte shared RX/TX buffer (`UEP0_DMA` is
//!   programmed once at startup and never switched at runtime).

use super::{Error, EP_COUNT, MAX_PACKET};

#[cfg(dma_window)]
const SRAM_BASE: usize = crate::_generated::DMA_WINDOW_START;
#[cfg(dma_window)]
const DMA_WINDOW: usize = crate::_generated::DMA_WINDOW_END - SRAM_BASE;

#[cfg(not(dma_window))]
const SRAM_BASE: usize = 0x2000_0000;
#[cfg(usbfs_ch585)]
const DMA_WINDOW: usize = 128 * 1024;
#[cfg(not(any(usbfs_ch585, dma_window)))]
const DMA_WINDOW: usize = 64 * 1024;

#[cfg(usb_8ep)]
pub(super) const ALLOC_ORDER: &[usize] = &[1, 2, 3, 5, 6, 7, 4];
#[cfg(not(usb_8ep))]
pub(super) const ALLOC_ORDER: &[usize] = &[1, 2, 3];

#[inline]
pub(super) const fn align4(len: usize) -> usize {
    (len + 3) & !3
}

/// Whether `[address, address + length)` lies inside the controller's DMA SRAM
/// window.
pub(super) fn memory_valid(address: usize, length: usize) -> bool {
    address >= SRAM_BASE
        && address
            .checked_add(length)
            .is_some_and(|end| end <= SRAM_BASE + DMA_WINDOW)
}

/// Encode a 4-byte-aligned SRAM buffer address for a `UEPn_DMA` register.
#[cfg(usbfs_ch585)]
#[inline]
pub(super) fn dma_address(address: usize) -> u32 {
    debug_assert!(address & 3 == 0, "usb buffer is not 4-byte aligned");
    (address & (DMA_WINDOW - 1)) as u32
}

/// Encode a 4-byte-aligned SRAM buffer address for a `UEPn_DMA` register.
#[cfg(not(usbfs_ch585))]
#[inline]
pub(super) fn dma_address(address: usize) -> u16 {
    debug_assert!(address & 3 == 0, "usb buffer is not 4-byte aligned");
    (address & (DMA_WINDOW - 1)) as u16
}

/// Minimum bytes required in `endpoint_memory` for a USBFS device.
///
/// Includes 3 bytes of worst-case 4-byte alignment slack plus the 64-byte
/// shared EP0 control buffer. Each IN endpoint adds `align4(max_packet_size)`
/// bytes and each OUT endpoint adds 64 bytes, regardless of whether IN and OUT
/// share an endpoint index.
pub const fn buffer_size(in_max_packet_sizes: &[u16], out_endpoint_count: usize) -> usize {
    let mut total = 3 + MAX_PACKET;
    let mut i = 0;
    while i < in_max_packet_sizes.len() {
        total += align4(in_max_packet_sizes[i] as usize);
        i += 1;
    }
    total + out_endpoint_count * MAX_PACKET
}

/// Volatile read from a DMA packet buffer.
#[inline]
pub(super) unsafe fn read_volatile_bytes(address: usize, out: &mut [u8]) {
    let src = address as *const u8;
    for (slot, byte) in out.iter_mut().enumerate() {
        *byte = core::ptr::read_volatile(src.add(slot));
    }
}

/// Volatile write to a DMA packet buffer.
#[inline]
pub(super) unsafe fn write_volatile_bytes(address: usize, input: &[u8]) {
    let dst = address as *mut u8;
    for (slot, byte) in input.iter().enumerate() {
        core::ptr::write_volatile(dst.add(slot), *byte);
    }
}

/// Validated, 4-byte-aligned backing arena for one USBFS controller.
#[derive(Clone, Copy, Debug)]
pub(super) struct Arena {
    base: usize,
    capacity: usize,
}

impl Arena {
    pub(super) fn new(endpoint_memory: &mut [u8]) -> Result<Self, Error> {
        let address = endpoint_memory.as_mut_ptr() as usize;
        let len = endpoint_memory.len();
        // Host simulations use process memory instead of MCU SRAM.
        if cfg!(all(test, not(target_arch = "riscv32"))) {
            return Self::aligned(address, len);
        }
        Self::from_raw(address, len)
    }

    fn from_raw(address: usize, len: usize) -> Result<Self, Error> {
        if !memory_valid(address, len) {
            return Err(Error::InvalidMemory);
        }
        Self::aligned(address, len)
    }

    fn aligned(address: usize, len: usize) -> Result<Self, Error> {
        let aligned = address.checked_add(3).ok_or(Error::InvalidMemory)? & !3;
        let capacity = len.checked_sub(aligned - address).ok_or(Error::BufferTooSmall)?;
        if capacity < MAX_PACKET {
            return Err(Error::BufferTooSmall);
        }
        Ok(Self {
            base: aligned,
            capacity,
        })
    }

    pub(super) fn capacity(&self) -> usize {
        self.capacity
    }
}

/// Recorded per-endpoint allocation state before [`Layout::compute`].
#[derive(Clone, Copy, Default)]
pub(super) struct EndpointSpec {
    pub(super) has_in: bool,
    pub(super) has_out: bool,
    pub(super) in_mps: u16,
}

impl EndpointSpec {
    /// Bytes required for this non-zero endpoint in the DMA arena.
    pub(super) fn bytes(self) -> usize {
        match (self.has_out, self.has_in) {
            (false, false) => 0,
            (true, false) => MAX_PACKET,
            (false, true) => align4(usize::from(self.in_mps)),
            // Bidirectional endpoints lay out RX in [0..64) and TX in [64..64+in_mps).
            (true, true) => MAX_PACKET + align4(usize::from(self.in_mps)),
        }
    }
}

/// Resolved DMA buffer addresses for every endpoint.
#[derive(Clone, Copy, Debug)]
pub(super) struct Layout {
    pub(super) ep_dma_base: [usize; EP_COUNT],
    #[cfg(test)]
    pub(super) used_bytes: usize,
}

impl Layout {
    /// Compute the total byte footprint of `specs` inside an arena.
    pub(super) fn required_bytes(specs: &[EndpointSpec; EP_COUNT]) -> usize {
        let mut used = MAX_PACKET;
        let mut index = 1;
        while index < EP_COUNT {
            used += specs[index].bytes();
            index += 1;
        }
        used
    }

    /// Assign 4-byte-aligned addresses for all allocated endpoints.
    pub(super) fn compute(arena: Arena, specs: &[EndpointSpec; EP_COUNT]) -> Option<Self> {
        let mut ep_dma_base = [0usize; EP_COUNT];
        ep_dma_base[0] = arena.base;
        let mut cursor = MAX_PACKET;

        // Hardware places EP4 directly after EP0 (`UEP0_DMA + 64`).
        #[cfg(usb_8ep)]
        {
            let ep4_size = specs[4].bytes();
            if ep4_size != 0 {
                ep_dma_base[4] = arena.base + cursor;
                cursor += ep4_size;
            }
        }

        let mut index = 1;
        while index < EP_COUNT {
            if index != 4 {
                let size = specs[index].bytes();
                if size != 0 {
                    ep_dma_base[index] = arena.base + cursor;
                    cursor += size;
                }
            }
            index += 1;
        }

        if cursor > arena.capacity() {
            return None;
        }
        Some(Self {
            ep_dma_base,
            #[cfg(test)]
            used_bytes: cursor,
        })
    }
}

#[cfg(test)]
mod tests {
    use embassy_usb_driver::Direction;

    use super::*;
    use crate::usb::{mask_set, Inner};

    #[test]
    fn sram_window_validation() {
        assert!(memory_valid(SRAM_BASE, 256));
        assert!(memory_valid(SRAM_BASE + DMA_WINDOW - 128, 128));
        assert!(!memory_valid(SRAM_BASE - 4, 128));
        assert!(!memory_valid(SRAM_BASE + DMA_WINDOW - 64, 128));
        assert!(!memory_valid(usize::MAX - 4, 16));
    }

    #[cfg(usb_ch573)]
    #[test]
    fn ch573_usb_dma_uses_the_last_16_kib() {
        let size = buffer_size(&[8, 64], 1);
        assert_eq!(Arena::from_raw(0x2000_3e1c, size).unwrap_err(), Error::InvalidMemory);
        assert_eq!(Arena::from_raw(0x2000_3ffc, 64).unwrap_err(), Error::InvalidMemory);
        assert!(Arena::from_raw(0x2000_4000, 0x4000).is_ok());
        assert!(Arena::from_raw(0x2000_7fc0, 64).is_ok());
        assert_eq!(Arena::from_raw(0x2000_7fc0, 65).unwrap_err(), Error::InvalidMemory);
        assert_eq!(dma_address(0x2000_4000), 0);
        assert_eq!(dma_address(0x2000_7c00), 0x3c00);
        assert_eq!(dma_address(0x2000_7ffc), 0x3ffc);
    }

    #[test]
    fn arena_enforces_alignment_and_minimum_size() {
        assert_eq!(Arena::from_raw(SRAM_BASE, 63).unwrap_err(), Error::BufferTooSmall);
        assert_eq!(Arena::from_raw(SRAM_BASE + 1, 66).unwrap_err(), Error::BufferTooSmall);
        let aligned = Arena::from_raw(SRAM_BASE + 1, 67).unwrap();
        assert_eq!(aligned.capacity(), 64);
    }

    #[test]
    fn ep0_and_bidirectional_layout() {
        let arena = Arena::from_raw(SRAM_BASE, 512).unwrap();
        let mut specs = [EndpointSpec::default(); EP_COUNT];
        // EP1: bidirectional (OUT 64 B + IN 8 B)
        specs[1] = EndpointSpec {
            has_in: true,
            has_out: true,
            in_mps: 8,
        };
        // EP2: IN-only (8 B)
        specs[2] = EndpointSpec {
            has_in: true,
            has_out: false,
            in_mps: 8,
        };
        // EP3: OUT-only (64 B)
        specs[3] = EndpointSpec {
            has_in: false,
            has_out: true,
            in_mps: 0,
        };

        let layout = Layout::compute(arena, &specs).unwrap();
        assert_eq!(layout.ep_dma_base[0], SRAM_BASE);
        assert_eq!(layout.ep_dma_base[1], SRAM_BASE + 64);
        assert_eq!(layout.ep_dma_base[2], SRAM_BASE + 64 + 72);
        assert_eq!(layout.ep_dma_base[3], SRAM_BASE + 64 + 72 + 8);
        assert_eq!(layout.used_bytes, 64 + 72 + 8 + 64);
        assert_eq!(layout.used_bytes + 3, buffer_size(&[8, 8], 2));

        let mut inner = Inner::new();
        inner.ep_dma_base = layout.ep_dma_base;
        for (index, spec) in specs.iter().enumerate() {
            mask_set(&mut inner.alloc_in, index, spec.has_in);
            mask_set(&mut inner.alloc_out, index, spec.has_out);
        }
        assert_eq!(inner.ep_buffer_addr(0, Direction::Out), SRAM_BASE);
        assert_eq!(inner.ep_buffer_addr(0, Direction::In), SRAM_BASE);
        assert_eq!(inner.ep_buffer_addr(1, Direction::Out), layout.ep_dma_base[1]);
        assert_eq!(
            inner.ep_buffer_addr(1, Direction::In),
            layout.ep_dma_base[1] + MAX_PACKET
        );
        assert_eq!(inner.ep_buffer_addr(2, Direction::In), layout.ep_dma_base[2]);
        assert_eq!(inner.ep_buffer_addr(3, Direction::Out), layout.ep_dma_base[3]);
    }

    #[cfg(usb_8ep)]
    #[test]
    fn ep4_follows_ep0_single_and_bidirectional() {
        let arena = Arena::from_raw(SRAM_BASE, 512).unwrap();

        // Single-direction EP4 IN uses EP0 + 64.
        let mut single = [EndpointSpec::default(); EP_COUNT];
        single[4] = EndpointSpec {
            has_in: true,
            has_out: false,
            in_mps: 64,
        };
        let layout = Layout::compute(arena, &single).unwrap();
        assert_eq!(layout.ep_dma_base[0], SRAM_BASE);
        assert_eq!(layout.ep_dma_base[4], SRAM_BASE + MAX_PACKET);
        assert_eq!(layout.used_bytes, 2 * MAX_PACKET);

        // Bidirectional EP4 uses EP0 + 64 (OUT) and EP0 + 128 (IN).
        let mut bidir = [EndpointSpec::default(); EP_COUNT];
        bidir[4] = EndpointSpec {
            has_in: true,
            has_out: true,
            in_mps: 32,
        };
        let layout = Layout::compute(arena, &bidir).unwrap();
        assert_eq!(layout.ep_dma_base[4], SRAM_BASE + MAX_PACKET);
        assert_eq!(layout.used_bytes, 2 * MAX_PACKET + 32);

        let mut inner = Inner::new();
        inner.ep_dma_base = layout.ep_dma_base;
        mask_set(&mut inner.alloc_in, 4, true);
        mask_set(&mut inner.alloc_out, 4, true);
        assert_eq!(inner.ep_buffer_addr(0, Direction::In), SRAM_BASE);
        assert_eq!(inner.ep_buffer_addr(4, Direction::Out), SRAM_BASE + MAX_PACKET);
        assert_eq!(inner.ep_buffer_addr(4, Direction::In), SRAM_BASE + 2 * MAX_PACKET);
    }
}
