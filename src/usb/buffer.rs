use core::cell::UnsafeCell;

use super::MAX_PACKET;

/// Endpoint packet buffer. DMA reads and writes it, so access is volatile.
#[repr(C, align(4))]
pub(crate) struct Buffer {
    data: [u8; MAX_PACKET],
}

impl Buffer {
    pub(super) const fn new() -> Self {
        Self { data: [0; MAX_PACKET] }
    }

    pub(super) fn read(&self, out: &mut [u8]) {
        for (slot, byte) in out.iter_mut().enumerate() {
            *byte = unsafe { core::ptr::read_volatile(self.data.as_ptr().add(slot)) };
        }
    }

    pub(super) fn write(&mut self, input: &[u8]) {
        for (slot, byte) in input.iter().enumerate() {
            unsafe { core::ptr::write_volatile(self.data.as_mut_ptr().add(slot), *byte) };
        }
    }

    /// The value the DMA register takes: 4-byte aligned.
    #[cfg(usbfs_ch585)]
    pub(super) fn dma_address(&self) -> u32 {
        let address = self.data.as_ptr() as usize;
        debug_assert!(address % 4 == 0, "usb buffer is not 4-byte aligned");
        (address & 0x1FFFF) as u32
    }

    /// The value the DMA register takes: the low 16 bits, 4-byte aligned.
    #[cfg(not(usbfs_ch585))]
    pub(super) fn dma_address(&self) -> u16 {
        let address = self.data.as_ptr() as usize;
        debug_assert!(address % 4 == 0, "usb buffer is not 4-byte aligned");
        #[cfg(dma_window)]
        debug_assert!(
            (crate::_generated::DMA_WINDOW_START..crate::_generated::DMA_WINDOW_END).contains(&address),
            "usb buffer outside the DMA address window"
        );
        (address & 0xFFFF) as u16
    }
}

/// DMA storage for one controller. Writes precede reads so the section can be NOLOAD.
#[repr(C, align(4))]
#[doc(hidden)]
pub struct Buffers {
    /// Endpoint 0's buffer, shared by both directions.
    control: UnsafeCell<Buffer>,
    /// Endpoint 4 has no DMA register; its buffer follows endpoint 0's.
    ep4: UnsafeCell<Buffer>,
    endpoints: [UnsafeCell<Buffer>; 7],
}

// The serial engine and the driver are the only users, and endpoint ownership
// keeps them from touching the same buffer at once.
unsafe impl Sync for Buffers {}

impl Buffers {
    #[doc(hidden)]
    pub const fn new() -> Self {
        Self {
            control: UnsafeCell::new(Buffer::new()),
            ep4: UnsafeCell::new(Buffer::new()),
            endpoints: [const { UnsafeCell::new(Buffer::new()) }; 7],
        }
    }

    /// The shared packet buffer for an endpoint, independent of direction.
    ///
    /// The caller must keep the endpoint exclusively owned, so the reference it
    /// builds from the pointer is the only handle to that buffer.
    #[doc(hidden)]
    pub(crate) fn slot(&self, index: usize) -> *mut Buffer {
        match index {
            0 => self.control.get(),
            4 => self.ep4.get(),
            i => self.endpoints[i - 1].get(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ep0_and_ep4_dma_layout_is_preserved() {
        assert_eq!(core::mem::align_of::<Buffers>(), 4);
        assert_eq!(core::mem::offset_of!(Buffers, ep4), MAX_PACKET);
    }
}
