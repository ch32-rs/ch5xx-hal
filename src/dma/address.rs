//! Validate DMA byte ranges against the SRAM reachable by each peripheral.

/// SRAM range this chip's DMA engines can reach.
#[cfg(dma_window)]
const WINDOW: core::ops::Range<usize> = crate::_generated::DMA_WINDOW_START..crate::_generated::DMA_WINDOW_END;
#[cfg(not(any(ch569, dma_window)))]
const WINDOW: core::ops::Range<usize> = 0x2000_0000..0x2002_0000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    Empty,
    Unaligned,
    Address,
    Length,
    InvalidMode,
    InvalidWidth,
    Fifo,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Descriptor {
    pub(crate) start: u32,
    pub(crate) end: u32,
}
impl Descriptor {
    /// Construct a word transfer within the DMA window.
    /// Exclusive END itself must be representable, so the top word is reserved.
    ///
    /// `words` is in 32-bit timer words, the unit of the timer DMA engine.
    pub fn new(address: usize, words: usize) -> Result<Self, Error> {
        let bytes = words.checked_mul(4).ok_or(Error::Length)?;
        Self::bytes(address, bytes)
    }

    /// A byte-addressed descriptor for engines that move bytes, such as SPI.
    ///
    /// The start is kept 32-bit aligned even though the registers decode byte
    /// offsets: the vendor documents byte alignment, and the stricter rule also
    /// keeps every chunk of a split transfer aligned. `end` is exclusive.
    pub fn bytes(address: usize, bytes: usize) -> Result<Self, Error> {
        if bytes == 0 {
            return Err(Error::Empty);
        }
        if address & 3 != 0 {
            return Err(Error::Unaligned);
        }
        let end = address.checked_add(bytes).ok_or(Error::Length)?;
        // CH569 splits SRAM into 16 KiB RAMS and up to 96 KiB RAMX (the
        // USER_MEM option decides the real size); its 18-bit DMA offsets
        // reach both, but not the unmapped hole in between.
        #[cfg(ch569)]
        let in_sram = (address >= 0x2000_0000 && end <= 0x2000_4000) || (address >= 0x2002_0000 && end <= 0x2003_8000);
        #[cfg(not(ch569))]
        let in_sram = address >= WINDOW.start && end < WINDOW.end;
        if !in_sram {
            return Err(Error::Address);
        }
        // DMA_NOW counts from the start of the addressable window on CH573.
        #[cfg(dma_window)]
        let base = WINDOW.start;
        #[cfg(not(dma_window))]
        let base = 0x2000_0000;
        Ok(Self {
            start: (address - base) as u32,
            end: (end - base) as u32,
        })
    }

    /// Transfer size in bytes.
    pub const fn len(self) -> usize {
        (self.end - self.start) as usize
    }

    /// Transfer size in 32-bit timer words.
    pub const fn words(self) -> usize {
        self.len() / 4
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(dma_window)]
    const BASE: usize = 0x2000_4000;
    #[cfg(not(dma_window))]
    const BASE: usize = 0x2000_0000;

    #[test]
    fn descriptors() {
        assert_eq!(Descriptor::new(BASE + 0x10, 8).unwrap().words(), 8);
        assert_eq!(Descriptor::new(0x2000_0000, 0), Err(Error::Empty));
        assert_eq!(Descriptor::new(0x2000_0001, 1), Err(Error::Unaligned));
        assert_eq!(Descriptor::new(0x1fff_fffc, 1), Err(Error::Address));
        assert_eq!(Descriptor::new(0x2001_fffc, 1), Err(Error::Address));
        assert_eq!(Descriptor::new(0x2000_0000, usize::MAX), Err(Error::Length));
        assert_eq!(Descriptor::new(usize::MAX - 3, 2), Err(Error::Length));
    }
    #[test]
    fn byte_descriptors() {
        let d = Descriptor::bytes(BASE + 0x10, 13).unwrap();
        assert_eq!(d.start as usize, 0x10);
        assert_eq!(d.end as usize, 0x1d);
        assert_eq!(d.len(), 13);
        assert_eq!(Descriptor::bytes(0x2000_0000, 0), Err(Error::Empty));
        assert_eq!(Descriptor::bytes(0x2000_0001, 1), Err(Error::Unaligned));
        assert_eq!(Descriptor::bytes(0x2001_fffc, 4), Err(Error::Address));
        assert_eq!(Descriptor::bytes(usize::MAX - 3, 8), Err(Error::Length));
    }
    #[cfg(dma_window)]
    #[test]
    fn ch573_dma_offsets_match_register_readback() {
        let d = Descriptor::new(0x2000_7c00, 16).unwrap();
        assert_eq!((d.start, d.end), (0x3c00, 0x3c40));
        assert_eq!(Descriptor::bytes(0x2000_7c00, 96).unwrap().end, 0x3c60);
    }

    #[cfg(not(ch569))]
    #[test]
    fn complete_sram_boundary_sweep() {
        let limit = if cfg!(dma_window) { 0x2000_8000 } else { 0x2002_0000 };
        for offset in (0..0x20000).step_by(4) {
            let address = 0x2000_0000 + offset;
            assert_eq!(
                Descriptor::new(address, 1).is_ok(),
                address >= BASE && address + 4 < limit
            );
            if address >= BASE && address + 8 < limit {
                let d = Descriptor::new(address, 2).unwrap();
                assert_eq!(d.start as usize, address - BASE);
                assert_eq!(d.end as usize, address - BASE + 8);
            }
        }
    }
    #[cfg(ch569)]
    #[test]
    fn ch569_rams_and_ramx_windows() {
        assert!(Descriptor::new(0x2000_0000, 1).is_ok());
        let d = Descriptor::bytes(0x2000_3ffc, 4).unwrap();
        assert_eq!(d.end, 0x4000);
        assert_eq!(Descriptor::bytes(0x2000_3ffc, 8), Err(Error::Address));
        assert_eq!(Descriptor::new(0x2000_4000, 1), Err(Error::Address));
        assert_eq!(Descriptor::new(0x2001_0000, 1), Err(Error::Address));
        assert_eq!(Descriptor::new(0x2001_fffc, 1), Err(Error::Address));
        let d = Descriptor::bytes(0x2002_0000, 16).unwrap();
        assert_eq!(d.start, 0x20000);
        assert_eq!(d.end, 0x20010);
        assert!(Descriptor::bytes(0x2003_7ffc, 4).is_ok());
        assert_eq!(Descriptor::bytes(0x2003_7ffc, 8), Err(Error::Address));
        assert_eq!(Descriptor::new(0x2003_8000, 1), Err(Error::Address));
    }
}
