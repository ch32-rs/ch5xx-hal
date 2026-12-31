//! ISO/IEC 14443-4 (ISO-DEP) primitives: `RATS` / `ATS`, block framing and
//! frame waiting times.
//!
//! Pure helpers and the session state (block numbering, chaining, `WTX`,
//! `R(NAK)` recovery) used by the reader's ISO-DEP session
//! ([`crate::nfc::pcd::IsoDep`]) and unit-tested on the host.

/// `RATS` command byte.
pub const CMD_RATS: u8 = 0xE0;

/// I-block PCB base (`0b000x_xx1x`): block number in bit 0, chaining in bit 4.
pub const PCB_I_BLOCK: u8 = 0x02;
/// R-block `ACK` PCB base (`0b1010_x01x`).
pub const PCB_R_ACK: u8 = 0xA2;
/// R-block `NAK` PCB base (`0b1011_x01x`).
pub const PCB_R_NAK: u8 = 0xB2;
/// S-block `DESELECT`.
pub const PCB_S_DESELECT: u8 = 0xC2;
/// S-block `WTX` (waiting time extension).
pub const PCB_S_WTX: u8 = 0xF2;
/// Chaining bit of an I-block PCB.
pub const PCB_CHAINING: u8 = 0x10;
/// CID-following bit of any PCB.
pub const PCB_CID: u8 = 0x08;
/// NAD-following bit of an I-block PCB.
pub const PCB_NAD: u8 = 0x04;

/// Frame size for a given `FSDI` / `FSCI` code (ISO/IEC 14443-4:2018, Table 1).
/// Codes 13..=15 are RFU and map to 4096 bytes.
pub const fn frame_size(code: u8) -> usize {
    match code {
        0 => 16,
        1 => 24,
        2 => 32,
        3 => 40,
        4 => 48,
        5 => 64,
        6 => 96,
        7 => 128,
        8 => 256,
        9 => 512,
        10 => 1024,
        11 => 2048,
        _ => 4096,
    }
}

/// Largest `FSDI` (0..=12) whose frame size fits in `bytes`.
pub const fn fsdi_for(bytes: usize) -> u8 {
    let mut code = 12u8;
    while code > 0 && frame_size(code) > bytes {
        code -= 1;
    }
    code
}

/// Frame waiting time in microseconds for `FWI` (`(256 * 16 / fc) * 2^FWI`,
/// ~302 us per unit). `FWI = 15` is RFU and treated as the default 4.
pub const fn fwt_us(fwi: u8) -> u32 {
    let fwi = if fwi > 14 { 4 } else { fwi };
    // 4096 / 13.56 MHz = 512000 / 1695 us = 302 + 110 / 1695 us, split so the
    // scaled remainder stays in u32 up to FWI = 14.
    (302 << fwi) + (110 << fwi) / 1695 + 1
}

/// Start-up frame guard time in microseconds for `SFGI` (0 means none).
pub const fn sfgt_us(sfgi: u8) -> u32 {
    if sfgi == 0 || sfgi > 14 {
        0
    } else {
        fwt_us(sfgi)
    }
}

/// Activation frame waiting time for the `RATS` answer (`65536 / fc`).
pub const ACTIVATION_FWT_US: u32 = 4833;

/// Parsed `ATS` (answer to select).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ats {
    /// Maximum frame size the card accepts (`FSC`, from `FSCI`).
    pub fsc: usize,
    /// `TA(1)` bit-rate capabilities, if present.
    pub ta: Option<u8>,
    /// Frame waiting time integer (`TB(1)` high nibble, default 4).
    pub fwi: u8,
    /// Start-up frame guard time integer (`TB(1)` low nibble, default 0).
    pub sfgi: u8,
    /// `TC(1)` bit 0: the card supports NAD.
    pub nad_supported: bool,
    /// `TC(1)` bit 1: the card supports CID (default true).
    pub cid_supported: bool,
    /// Offset and length of the historical bytes inside the `ATS`.
    pub historical: (usize, usize),
}

impl Ats {
    /// Parse an `ATS` (without its CRC). `ats[0]` is `TL`, which must equal
    /// `ats.len()` (no trailing bytes).
    pub fn parse(ats: &[u8]) -> Option<Self> {
        let tl = usize::from(*ats.first()?);
        if tl == 0 || tl != ats.len() {
            return None;
        }
        let ats = &ats[..tl];
        let mut out = Ats {
            fsc: 32,
            ta: None,
            fwi: 4,
            sfgi: 0,
            nad_supported: false,
            cid_supported: true,
            historical: (tl, 0),
        };
        if tl == 1 {
            return Some(out);
        }
        let t0 = ats[1];
        out.fsc = frame_size(t0 & 0x0f);
        let mut i = 2;
        if t0 & 0x10 != 0 {
            out.ta = Some(*ats.get(i)?);
            i += 1;
        }
        if t0 & 0x20 != 0 {
            let tb = *ats.get(i)?;
            out.fwi = tb >> 4;
            out.sfgi = tb & 0x0f;
            i += 1;
        }
        if t0 & 0x40 != 0 {
            let tc = *ats.get(i)?;
            out.nad_supported = tc & 0x01 != 0;
            out.cid_supported = tc & 0x02 != 0;
            i += 1;
        }
        out.historical = (i, tl - i);
        Some(out)
    }

    /// Frame waiting time in microseconds.
    pub const fn fwt_us(&self) -> u32 {
        fwt_us(self.fwi)
    }
}

/// Block kind decoded from a received PCB.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Block {
    /// I-block: block number, chaining flag.
    I { number: u8, chaining: bool },
    /// R-block: block number, `true` for NAK.
    R { number: u8, nak: bool },
    /// S-block `WTX`.
    Wtx,
    /// S-block `DESELECT`.
    Deselect,
    /// Anything else (including blocks with CID/NAD, which this reader never requests).
    Invalid,
}

/// Classify a received PCB.
pub const fn classify(pcb: u8) -> Block {
    if pcb & (PCB_CID | PCB_NAD) != 0 && pcb & 0xC0 == 0 {
        return Block::Invalid;
    }
    match pcb & 0xC0 {
        0x00 if pcb & 0x22 == 0x02 => Block::I {
            number: pcb & 1,
            chaining: pcb & PCB_CHAINING != 0,
        },
        0x80 if pcb & 0x26 == 0x22 && pcb & PCB_CID == 0 => Block::R {
            number: pcb & 1,
            nak: pcb & 0x10 != 0,
        },
        0xC0 if pcb & 0x07 == 0x02 && pcb & PCB_CID == 0 => match pcb & 0x30 {
            0x30 => Block::Wtx,
            0x00 => Block::Deselect,
            _ => Block::Invalid,
        },
        _ => Block::Invalid,
    }
}

/// ISO/IEC 14443-4 §7.6.5.2 recovery rule for the block currently in flight.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Recovery {
    /// Sent an I-block: send `R(NAK)` carrying the current block number.
    Nak,
    /// Sent `R(ACK)` while receiving a PICC chain: repeat `R(ACK)`.
    RepeatAck,
    /// Sent `S(DESELECT)`: retransmit `S(DESELECT)`.
    RepeatDeselect,
}

/// Compute the PCB to transmit after a recoverable timeout or framing error.
pub const fn recovery_pcb(mode: Recovery, block_number: u8) -> u8 {
    match mode {
        Recovery::Nak => PCB_R_NAK | (block_number & 1),
        Recovery::RepeatAck => PCB_R_ACK | (block_number & 1),
        Recovery::RepeatDeselect => PCB_S_DESELECT,
    }
}

/// Maximum frame size (bytes, including 2-byte CRC_A) handled by the HAL PCD.
pub(crate) const MAX_FRAME_BYTES: usize = 64;
/// Longest RX wait supported by the CH585 NFC engine (`0xFFFF * 8 / fc`).
pub(crate) const MAX_HW_TIMEOUT_US: u32 = 38_663;
/// Extra waiting time added to every FWT (`ΔFWT = 49152 / fc`).
pub(crate) const DELTA_FWT_US: u32 = 3_625;
/// Default cap on consecutive `S(WTX)` waiting-time extensions per APDU exchange.
pub(crate) const DEFAULT_MAX_WTX: u16 = 16;

/// Low-level block link used by [`SessionState`] (implemented by
/// [`crate::nfc::pcd::Pcd`] on hardware and by simulated cards in host tests).
pub(crate) trait IsoDepLink {
    type Error;

    /// Transmit `tx_with_crc` and receive one parity- and CRC-validated frame
    /// (without its 2-byte CRC) into `rx`, returning the payload length.
    fn transceive_block(
        &mut self,
        tx_with_crc: &[u8],
        rx: &mut [u8; MAX_FRAME_BYTES],
        timeout_us: u32,
    ) -> Result<usize, Self::Error>;

    /// Whether `err` warrants an ISO/IEC 14443-4 §7.6.5.2 recovery retry.
    fn is_recoverable(err: &Self::Error) -> bool;
    fn err_protocol() -> Self::Error;
    fn err_timeout() -> Self::Error;
    fn err_buffer_too_small() -> Self::Error;
    fn err_session_invalid() -> Self::Error;
}

/// Pure ISO/IEC 14443-4 session state machine (chaining, `S(WTX)`, §7.6.5.2
/// recovery, and invalidation on mid-flight error), shared between
/// [`crate::nfc::pcd::IsoDep`] and host unit tests.
pub(crate) struct SessionState {
    pub ats: Ats,
    pub ats_raw: [u8; MAX_FRAME_BYTES],
    pub ats_len: usize,
    pub block_number: u8,
    pub fwt_us: u32,
    pub max_wtx: u16,
    pub valid: bool,
}

impl SessionState {
    pub(crate) fn from_ats_bytes(ats_bytes: &[u8]) -> Option<Self> {
        if ats_bytes.len() > MAX_FRAME_BYTES {
            return None;
        }
        let ats = Ats::parse(ats_bytes)?;
        let mut raw = [0u8; MAX_FRAME_BYTES];
        raw[..ats_bytes.len()].copy_from_slice(ats_bytes);
        Some(Self {
            fwt_us: ats.fwt_us(),
            ats,
            ats_raw: raw,
            ats_len: ats_bytes.len(),
            block_number: 0,
            max_wtx: DEFAULT_MAX_WTX,
            valid: true,
        })
    }

    pub(crate) fn ats_bytes(&self) -> &[u8] {
        &self.ats_raw[..self.ats_len]
    }

    pub(crate) fn historical_bytes(&self) -> &[u8] {
        let (start, len) = self.ats.historical;
        self.ats_raw[..self.ats_len].get(start..start + len).unwrap_or(&[])
    }

    /// Send one block (`frame` without CRC) and return the answer's length
    /// (without CRC) in `rx`. Handles `S(WTX)` and ISO 14443-4 recovery.
    /// `wtx_count` counts the `S(WTX)` accepted so far for the whole APDU.
    pub(crate) fn send_block<L: IsoDepLink>(
        &mut self,
        link: &mut L,
        frame: &[u8],
        recovery: Recovery,
        rx: &mut [u8; MAX_FRAME_BYTES],
        wtx_count: &mut u16,
    ) -> Result<usize, L::Error> {
        use crate::nfc::iso14443a::append_crc_a;

        let mut orig = [0u8; MAX_FRAME_BYTES];
        orig[..frame.len()].copy_from_slice(frame);
        let orig_len = frame.len();
        let is_i_block = matches!(classify(frame[0]), Block::I { .. });

        let mut tx = [0u8; MAX_FRAME_BYTES];
        tx[..orig_len].copy_from_slice(frame);
        let mut tx_len = orig_len;
        let mut timeout = self.fwt_us;
        let mut retries = 0u8;
        loop {
            append_crc_a(&mut tx, tx_len);
            let wait_us = timeout.saturating_add(DELTA_FWT_US).min(MAX_HW_TIMEOUT_US);
            match link.transceive_block(&tx[..tx_len + 2], rx, wait_us) {
                Ok(n) => match classify(rx[0]) {
                    Block::Wtx => {
                        if n != 2 {
                            return Err(L::err_protocol());
                        }
                        let wtxm = rx[1] & 0x3f;
                        if !(1..=59).contains(&wtxm) {
                            return Err(L::err_protocol());
                        }
                        if *wtx_count >= self.max_wtx {
                            return Err(L::err_timeout());
                        }
                        // Best effort beyond MAX_HW_TIMEOUT_US (bench-verified limit).
                        let ext_timeout = self.fwt_us.saturating_mul(u32::from(wtxm));
                        *wtx_count += 1;
                        tx[0] = PCB_S_WTX;
                        tx[1] = wtxm;
                        tx_len = 2;
                        timeout = ext_timeout;
                    }
                    // An R-block never carries an INF field (ISO/IEC 14443-4 §7.1.1.1).
                    Block::R { .. } if n != 1 => return Err(L::err_protocol()),
                    Block::R { number, nak: false } if is_i_block && number != self.block_number => {
                        // The card never got our I-block: retransmit it.
                        if retries >= 2 {
                            return Err(L::err_protocol());
                        }
                        retries += 1;
                        tx[..orig_len].copy_from_slice(&orig[..orig_len]);
                        tx_len = orig_len;
                        timeout = self.fwt_us;
                    }
                    _ => return Ok(n),
                },
                Err(e) if L::is_recoverable(&e) && retries < 2 => {
                    retries += 1;
                    tx[0] = recovery_pcb(recovery, self.block_number);
                    tx_len = 1;
                    timeout = self.fwt_us;
                }
                Err(e) => return Err(e),
            }
        }
    }

    pub(crate) fn exchange<L: IsoDepLink>(
        &mut self,
        link: &mut L,
        capdu: &[u8],
        rapdu: &mut [u8],
    ) -> Result<usize, L::Error> {
        if !self.valid {
            return Err(L::err_session_invalid());
        }
        let res = self.exchange_inner(link, capdu, rapdu);
        if res.is_err() {
            self.valid = false;
        }
        res
    }

    fn exchange_inner<L: IsoDepLink>(
        &mut self,
        link: &mut L,
        capdu: &[u8],
        rapdu: &mut [u8],
    ) -> Result<usize, L::Error> {
        let max_inf = self.ats.fsc.min(MAX_FRAME_BYTES) - 3;
        let mut rx = [0u8; MAX_FRAME_BYTES];
        // One `S(WTX)` budget for the whole APDU, chained blocks included.
        let mut wtx_count = 0u16;
        let mut frame = [0u8; MAX_FRAME_BYTES];

        // Transmit, chaining if the APDU does not fit one frame.
        let mut sent = 0;
        let mut n = loop {
            let chunk = (capdu.len() - sent).min(max_inf);
            let last = sent + chunk == capdu.len();
            frame[0] = PCB_I_BLOCK | self.block_number | if last { 0 } else { PCB_CHAINING };
            frame[1..1 + chunk].copy_from_slice(&capdu[sent..sent + chunk]);
            let n = self.send_block(link, &frame[..1 + chunk], Recovery::Nak, &mut rx, &mut wtx_count)?;
            sent += chunk;
            if last {
                break n;
            }
            match classify(rx[0]) {
                Block::R { number, nak: false } if number == self.block_number => self.block_number ^= 1,
                _ => return Err(L::err_protocol()),
            }
        };

        // Receive, acknowledging chained I-blocks.
        let mut len = 0;
        loop {
            match classify(rx[0]) {
                Block::I { number, chaining } if number == self.block_number => {
                    let inf = &rx[1..n];
                    // A chained block must carry data: otherwise the card could keep the
                    // reader acknowledging empty blocks forever.
                    if chaining && inf.is_empty() {
                        return Err(L::err_protocol());
                    }
                    let dst = rapdu
                        .get_mut(len..len + inf.len())
                        .ok_or_else(L::err_buffer_too_small)?;
                    dst.copy_from_slice(inf);
                    len += inf.len();
                    self.block_number ^= 1;
                    if !chaining {
                        return Ok(len);
                    }
                    n = self.send_block(
                        link,
                        &[PCB_R_ACK | self.block_number],
                        Recovery::RepeatAck,
                        &mut rx,
                        &mut wtx_count,
                    )?;
                }
                _ => return Err(L::err_protocol()),
            }
        }
    }

    pub(crate) fn deselect<L: IsoDepLink>(&mut self, link: &mut L) -> Result<(), L::Error> {
        self.valid = false;
        let mut rx = [0u8; MAX_FRAME_BYTES];
        let mut wtx_count = 0u16;
        let n = self.send_block(
            link,
            &[PCB_S_DESELECT],
            Recovery::RepeatDeselect,
            &mut rx,
            &mut wtx_count,
        )?;
        if n == 1 && classify(rx[0]) == Block::Deselect {
            Ok(())
        } else {
            Err(L::err_protocol())
        }
    }
}

/// A transport that exchanges ISO/IEC 7816-4 APDUs with a card (implemented
/// by the reader's ISO-DEP session; host tests use a simulated card).
pub trait Apdu {
    type Error;

    /// Send `capdu` and write the response APDU (data + `SW1 SW2`) into
    /// `rapdu`, returning its length.
    fn exchange(&mut self, capdu: &[u8], rapdu: &mut [u8]) -> Result<usize, Self::Error>;
}

/// Status word helpers for response APDUs.
pub mod sw {
    /// Split a response APDU into data and status word (`SW1 SW2`).
    pub fn split(rapdu: &[u8]) -> Option<(&[u8], u16)> {
        if rapdu.len() < 2 {
            return None;
        }
        let (data, sw) = rapdu.split_at(rapdu.len() - 2);
        Some((data, u16::from_be_bytes([sw[0], sw[1]])))
    }

    /// `90 00`: success.
    pub const OK: u16 = 0x9000;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_sizes_and_fsdi() {
        assert_eq!(frame_size(0), 16);
        assert_eq!(frame_size(5), 64);
        assert_eq!(frame_size(8), 256);
        assert_eq!(frame_size(9), 512);
        assert_eq!(frame_size(12), 4096);
        assert_eq!(fsdi_for(64), 5);
        assert_eq!(fsdi_for(100), 6);
        assert_eq!(fsdi_for(16), 0);
        assert_eq!(fsdi_for(1000), 9);
        assert_eq!(fsdi_for(5000), 12);
    }

    #[test]
    fn frame_waiting_times() {
        assert_eq!(fwt_us(0), 303);
        assert_eq!(fwt_us(4), 4834);
        assert_eq!(fwt_us(7), 38665);
        assert_eq!(fwt_us(15), fwt_us(4));
        assert_eq!(sfgt_us(0), 0);
        assert_eq!(sfgt_us(1), 605);
        // Same as the exact 64-bit formula.
        for fwi in 0..=14u8 {
            let exact = (4096u64 * 1_000_000 * (1u64 << fwi)) / 13_560_000 + 1;
            assert_eq!(u64::from(fwt_us(fwi)), exact, "FWI {fwi}");
        }
    }

    #[test]
    fn parse_full_ats() {
        // DESFire EV1: TL=06, T0=75 (TA,TB,TC present, FSCI=5), TA=77, TB=81, TC=02, hist=80.
        let ats = [0x06, 0x75, 0x77, 0x81, 0x02, 0x80];
        let a = Ats::parse(&ats).unwrap();
        assert_eq!(a.fsc, 64);
        assert_eq!(a.ta, Some(0x77));
        assert_eq!((a.fwi, a.sfgi), (8, 1));
        assert!(a.cid_supported && !a.nad_supported);
        assert_eq!(a.historical, (5, 1));
        assert_eq!(a.fwt_us(), fwt_us(8));
    }

    #[test]
    fn parse_minimal_and_partial_ats() {
        let a = Ats::parse(&[0x01]).unwrap();
        assert_eq!((a.fsc, a.fwi, a.sfgi, a.ta), (32, 4, 0, None));
        // Only TB present, FSCI = 8, two historical bytes.
        let a = Ats::parse(&[0x05, 0x28, 0x70, 0xAA, 0xBB]).unwrap();
        assert_eq!((a.fsc, a.fwi, a.sfgi, a.ta), (256, 7, 0, None));
        assert_eq!(a.historical, (3, 2));
        // TL mismatch (shorter or longer than buffer), or interface bytes missing.
        assert_eq!(Ats::parse(&[0x05, 0x78]), None);
        assert_eq!(Ats::parse(&[0x01, 0x00]), None);
        assert_eq!(Ats::parse(&[0x03, 0x70, 0x11]), None);
        assert_eq!(Ats::parse(&[]), None);
        assert_eq!(Ats::parse(&[0x00]), None);
    }

    #[test]
    fn recovery_pcbs_follow_iso_14443_4() {
        assert_eq!(recovery_pcb(Recovery::Nak, 0), PCB_R_NAK);
        assert_eq!(recovery_pcb(Recovery::Nak, 1), PCB_R_NAK | 1);
        assert_eq!(recovery_pcb(Recovery::RepeatAck, 0), PCB_R_ACK);
        assert_eq!(recovery_pcb(Recovery::RepeatAck, 1), PCB_R_ACK | 1);
        assert_eq!(recovery_pcb(Recovery::RepeatDeselect, 1), PCB_S_DESELECT);
    }

    #[test]
    fn classify_blocks() {
        assert_eq!(
            classify(0x02),
            Block::I {
                number: 0,
                chaining: false
            }
        );
        assert_eq!(
            classify(0x13),
            Block::I {
                number: 1,
                chaining: true
            }
        );
        assert_eq!(classify(0xA2), Block::R { number: 0, nak: false });
        assert_eq!(classify(0xA3), Block::R { number: 1, nak: false });
        assert_eq!(classify(0xB2), Block::R { number: 0, nak: true });
        assert_eq!(classify(0xF2), Block::Wtx);
        assert_eq!(classify(0xC2), Block::Deselect);
        assert_eq!(classify(0x0A), Block::Invalid); // I-block with CID
        assert_eq!(classify(0xAA), Block::Invalid); // R-block with CID
        assert_eq!(classify(0x00), Block::Invalid);
        assert_eq!(classify(0xE2), Block::Invalid);
    }

    #[test]
    fn status_word_split() {
        assert_eq!(sw::split(&[0x6F, 0x00, 0x90, 0x00]), Some((&[0x6F, 0x00][..], sw::OK)));
        assert_eq!(sw::split(&[0x6A, 0x82]), Some((&[][..], 0x6A82)));
        assert_eq!(sw::split(&[0x90]), None);
    }

    // ---- Simulated ISO-DEP link & card tests (exercises full SessionState) ----

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum MockErr {
        Timeout,
        Crc,
        Protocol,
        BufferTooSmall,
        SessionInvalid,
    }

    struct ScriptedLink<'a> {
        steps: &'a [(&'a [u8], Result<&'a [u8], MockErr>)],
        idx: usize,
        seen_timeouts: [u32; 16],
    }

    impl<'a> ScriptedLink<'a> {
        fn new(steps: &'a [(&'a [u8], Result<&'a [u8], MockErr>)]) -> Self {
            Self {
                steps,
                idx: 0,
                seen_timeouts: [0; 16],
            }
        }
    }

    impl IsoDepLink for ScriptedLink<'_> {
        type Error = MockErr;

        fn transceive_block(
            &mut self,
            tx_with_crc: &[u8],
            rx: &mut [u8; MAX_FRAME_BYTES],
            timeout_us: u32,
        ) -> Result<usize, MockErr> {
            assert_eq!(crate::nfc::iso14443a::crc_a(tx_with_crc), 0, "TX CRC invalid");
            let payload = &tx_with_crc[..tx_with_crc.len() - 2];
            assert!(
                self.idx < self.steps.len(),
                "unexpected extra TX #{}: {:02x?}",
                self.idx,
                payload
            );
            let (expected_tx, reply) = self.steps[self.idx];
            assert_eq!(payload, expected_tx, "step {} TX mismatch", self.idx);
            if self.idx < self.seen_timeouts.len() {
                self.seen_timeouts[self.idx] = timeout_us;
            }
            self.idx += 1;
            match reply {
                Ok(bytes) => {
                    rx[..bytes.len()].copy_from_slice(bytes);
                    Ok(bytes.len())
                }
                Err(e) => Err(e),
            }
        }

        fn is_recoverable(err: &MockErr) -> bool {
            matches!(err, MockErr::Timeout | MockErr::Crc)
        }
        fn err_protocol() -> MockErr {
            MockErr::Protocol
        }
        fn err_timeout() -> MockErr {
            MockErr::Timeout
        }
        fn err_buffer_too_small() -> MockErr {
            MockErr::BufferTooSmall
        }
        fn err_session_invalid() -> MockErr {
            MockErr::SessionInvalid
        }
    }

    fn session_fsc(fsci: u8, fwi: u8) -> SessionState {
        // TL=4, T0=0x20|fsci (TB present), TB=fwi<<4, 1 historical byte 0x99.
        let ats = [0x04, 0x20 | fsci, fwi << 4, 0x99];
        let s = SessionState::from_ats_bytes(&ats).unwrap();
        assert_eq!(s.ats_bytes(), &ats);
        assert_eq!(s.historical_bytes(), &[0x99]);
        s
    }

    #[test]
    fn isodep_single_exchange_toggles_block_number_and_deselects() {
        let mut s = session_fsc(5, 4); // FSC=64, FWI=4
        let steps: &[(&[u8], Result<&[u8], MockErr>)] = &[
            (&[0x02, 0x00, 0xA4], Ok(&[0x02, 0x90, 0x00])),
            (&[0x03, 0x00, 0xB0], Ok(&[0x03, 0xAB, 0xCD, 0x90, 0x00])),
            (&[PCB_S_DESELECT], Ok(&[PCB_S_DESELECT])),
        ];
        let mut link = ScriptedLink::new(steps);
        let mut out = [0u8; 32];
        assert_eq!(s.exchange(&mut link, &[0x00, 0xA4], &mut out), Ok(2));
        assert_eq!(&out[..2], &[0x90, 0x00]);
        assert_eq!(s.exchange(&mut link, &[0x00, 0xB0], &mut out), Ok(4));
        assert_eq!(&out[..4], &[0xAB, 0xCD, 0x90, 0x00]);
        assert_eq!(s.deselect(&mut link), Ok(()));
        assert_eq!(link.idx, steps.len());
        // Session is closed after deselect.
        assert_eq!(s.exchange(&mut link, &[0x00], &mut out), Err(MockErr::SessionInvalid));
    }

    #[test]
    fn isodep_outbound_and_inbound_chaining() {
        // FSCI=0 -> FSC=16 -> max_inf = 13 bytes per I-block.
        let mut s = session_fsc(0, 4);
        let capdu = [0x11u8; 28]; // 13 + 13 + 2 bytes -> 3 outbound I-blocks
        let mut b0 = [0u8; 14];
        b0[0] = PCB_I_BLOCK | PCB_CHAINING;
        b0[1..].copy_from_slice(&capdu[..13]);
        let mut b1 = [0u8; 14];
        b1[0] = PCB_I_BLOCK | PCB_CHAINING | 1;
        b1[1..].copy_from_slice(&capdu[13..26]);
        let b2 = [PCB_I_BLOCK, 0x11, 0x11];

        let steps: &[(&[u8], Result<&[u8], MockErr>)] = &[
            (&b0, Ok(&[PCB_R_ACK])),
            (&b1, Ok(&[PCB_R_ACK | 1])),
            (&b2, Ok(&[PCB_I_BLOCK | PCB_CHAINING, 1, 2, 3])),
            (&[PCB_R_ACK | 1], Ok(&[PCB_I_BLOCK | PCB_CHAINING | 1, 4, 5])),
            (&[PCB_R_ACK], Ok(&[PCB_I_BLOCK, 0x90, 0x00])),
        ];
        let mut link = ScriptedLink::new(steps);
        let mut out = [0u8; 16];
        let n = s.exchange(&mut link, &capdu, &mut out).unwrap();
        assert_eq!(&out[..n], &[1, 2, 3, 4, 5, 0x90, 0x00]);
        assert_eq!(link.idx, steps.len());
    }

    #[test]
    fn isodep_wtx_valid_clamped_malformed_and_limit() {
        // Mastercard-like FWI=7 (38.665 ms): WTXM=2 asks for 77 ms, clamped to MAX_HW_TIMEOUT_US.
        let mut s = session_fsc(5, 7);
        let steps: &[(&[u8], Result<&[u8], MockErr>)] = &[
            (&[0x02, 0x00, 0xA4], Ok(&[PCB_S_WTX, 0x42])), // PLI bits ignored, WTXM=2
            (&[PCB_S_WTX, 0x02], Ok(&[0x02, 0x90, 0x00])),
        ];
        let mut link = ScriptedLink::new(steps);
        let mut out = [0u8; 16];
        assert_eq!(s.exchange(&mut link, &[0x00, 0xA4], &mut out), Ok(2));
        assert_eq!(link.seen_timeouts[0], MAX_HW_TIMEOUT_US);
        assert_eq!(link.seen_timeouts[1], MAX_HW_TIMEOUT_US);

        // Malformed WTX: wrong length (1 or 3), WTXM=0, WTXM=60 -> Protocol + invalidated.
        for bad_wtx in [
            &[PCB_S_WTX][..],
            &[PCB_S_WTX, 1, 2][..],
            &[PCB_S_WTX, 0][..],
            &[PCB_S_WTX, 60][..],
        ] {
            let mut s = session_fsc(5, 4);
            let steps: &[(&[u8], Result<&[u8], MockErr>)] = &[(&[0x02, 0x00], Ok(bad_wtx))];
            let mut link = ScriptedLink::new(steps);
            assert_eq!(s.exchange(&mut link, &[0x00], &mut out), Err(MockErr::Protocol));
            assert_eq!(s.exchange(&mut link, &[0x00], &mut out), Err(MockErr::SessionInvalid));
        }

        // max_wtx limit stops infinite WTX loop with Timeout.
        let mut s = session_fsc(5, 4);
        s.max_wtx = 1;
        let steps: &[(&[u8], Result<&[u8], MockErr>)] = &[
            (&[0x02, 0x00], Ok(&[PCB_S_WTX, 1])),
            (&[PCB_S_WTX, 1], Ok(&[PCB_S_WTX, 1])),
        ];
        let mut link = ScriptedLink::new(steps);
        assert_eq!(s.exchange(&mut link, &[0x00], &mut out), Err(MockErr::Timeout));
    }

    #[test]
    fn isodep_wtx_budget_covers_the_whole_apdu() {
        // max_wtx = 1: one WTX before the first chained block, one more before the
        // next one exceeds the APDU's budget.
        let mut s = session_fsc(5, 4);
        s.max_wtx = 1;
        let steps: &[(&[u8], Result<&[u8], MockErr>)] = &[
            (&[0x02, 0x00], Ok(&[PCB_S_WTX, 1])),
            (&[PCB_S_WTX, 1], Ok(&[PCB_I_BLOCK | PCB_CHAINING, 0x01])),
            (&[PCB_R_ACK | 1], Ok(&[PCB_S_WTX, 1])),
        ];
        let mut link = ScriptedLink::new(steps);
        let mut out = [0u8; 16];
        assert_eq!(s.exchange(&mut link, &[0x00], &mut out), Err(MockErr::Timeout));
        assert_eq!(link.idx, steps.len());
    }

    /// Run `capdu` against `steps` and expect a protocol error that ends the session.
    fn expect_protocol_error(fsci: u8, capdu: &[u8], steps: &[(&[u8], Result<&[u8], MockErr>)]) {
        let mut s = session_fsc(fsci, 4);
        let mut link = ScriptedLink::new(steps);
        let mut out = [0u8; 16];
        assert_eq!(s.exchange(&mut link, capdu, &mut out), Err(MockErr::Protocol));
        assert_eq!(link.idx, steps.len());
        assert_eq!(s.exchange(&mut link, capdu, &mut out), Err(MockErr::SessionInvalid));
    }

    #[test]
    fn isodep_r_ack_with_inf_does_not_retransmit() {
        // A mismatched R(ACK) would make the reader send the I-block again:
        // directly, and after the recovery R(NAK).
        expect_protocol_error(5, &[0xAA], &[(&[0x02, 0xAA], Ok(&[PCB_R_ACK | 1, 0x00]))]);
        expect_protocol_error(
            5,
            &[0xAA],
            &[
                (&[0x02, 0xAA], Err(MockErr::Timeout)),
                (&[PCB_R_NAK], Ok(&[PCB_R_ACK | 1, 0x00])),
            ],
        );
    }

    #[test]
    fn isodep_r_ack_with_inf_does_not_advance_the_chain() {
        // FSC = 16: 13 + 1 bytes. The R(ACK) has the right number.
        let mut b0 = [0x11u8; 14];
        b0[0] = PCB_I_BLOCK | PCB_CHAINING;
        expect_protocol_error(0, &[0x11; 14], &[(&b0, Ok(&[PCB_R_ACK, 0x00]))]);
    }

    #[test]
    fn isodep_r_nak_from_the_card_is_a_protocol_error() {
        // A PICC never sends R(NAK), with or without trailing bytes.
        expect_protocol_error(5, &[0xAA], &[(&[0x02, 0xAA], Ok(&[PCB_R_NAK]))]);
        expect_protocol_error(5, &[0xAA], &[(&[0x02, 0xAA], Ok(&[PCB_R_NAK, 0x00]))]);
    }

    #[test]
    fn isodep_receives_256_data_bytes_in_chained_blocks() {
        // FSD = 64 bytes with CRC: at most 61 INF bytes per block, so 256 data
        // bytes and the status word take five blocks.
        let rapdu: [u8; 258] = core::array::from_fn(|i| i as u8);
        let mut blocks = [[0u8; 62]; 5];
        let mut lens = [0usize; 5];
        for (k, chunk) in rapdu.chunks(61).enumerate() {
            let chaining = if k < 4 { PCB_CHAINING } else { 0 };
            blocks[k][0] = PCB_I_BLOCK | chaining | (k as u8 & 1);
            blocks[k][1..1 + chunk.len()].copy_from_slice(chunk);
            lens[k] = 1 + chunk.len();
        }
        let steps: &[(&[u8], Result<&[u8], MockErr>)] = &[
            (&[0x02, 0x00, 0xA4], Ok(&blocks[0][..lens[0]])),
            (&[PCB_R_ACK | 1], Ok(&blocks[1][..lens[1]])),
            (&[PCB_R_ACK], Ok(&blocks[2][..lens[2]])),
            (&[PCB_R_ACK | 1], Ok(&blocks[3][..lens[3]])),
            (&[PCB_R_ACK], Ok(&blocks[4][..lens[4]])),
        ];
        let mut s = session_fsc(5, 4);
        let mut link = ScriptedLink::new(steps);
        let mut out = [0u8; 258];
        assert_eq!(s.exchange(&mut link, &[0x00, 0xA4], &mut out), Ok(258));
        assert_eq!(out, rapdu);
        assert_eq!(link.idx, steps.len());
    }

    #[test]
    fn isodep_rejects_empty_chained_block() {
        let mut s = session_fsc(5, 4);
        let steps: &[(&[u8], Result<&[u8], MockErr>)] = &[(&[0x02, 0x00], Ok(&[PCB_I_BLOCK | PCB_CHAINING]))];
        let mut link = ScriptedLink::new(steps);
        let mut out = [0u8; 16];
        assert_eq!(s.exchange(&mut link, &[0x00], &mut out), Err(MockErr::Protocol));
        assert_eq!(s.exchange(&mut link, &[0x00], &mut out), Err(MockErr::SessionInvalid));
    }

    #[test]
    fn isodep_recovery_lost_command_lost_reply_chained_ack_and_deselect() {
        // 1) Lost command I-block -> R(NAK, 0) -> card replies R(ACK, 1) -> retransmit I-block!
        let mut s = session_fsc(5, 4);
        let steps: &[(&[u8], Result<&[u8], MockErr>)] = &[
            (&[0x02, 0xAA], Err(MockErr::Timeout)),
            (&[PCB_R_NAK], Ok(&[PCB_R_ACK | 1])),
            (&[0x02, 0xAA], Ok(&[0x02, 0x90, 0x00])),
        ];
        let mut link = ScriptedLink::new(steps);
        let mut out = [0u8; 16];
        assert_eq!(s.exchange(&mut link, &[0xAA], &mut out), Ok(2));

        // 2) Lost reply during PICC chaining -> MUST repeat R(ACK), NOT R(NAK)!
        let steps2: &[(&[u8], Result<&[u8], MockErr>)] = &[
            (&[0x03, 0xBB], Ok(&[PCB_I_BLOCK | PCB_CHAINING | 1, 0x10])),
            (&[PCB_R_ACK], Err(MockErr::Crc)),
            (&[PCB_R_ACK], Ok(&[PCB_I_BLOCK, 0x90, 0x00])),
        ];
        let mut link2 = ScriptedLink::new(steps2);
        assert_eq!(s.exchange(&mut link2, &[0xBB], &mut out), Ok(3));
        assert_eq!(&out[..3], &[0x10, 0x90, 0x00]);

        // 3) Lost S(DESELECT) -> MUST repeat S(DESELECT), NOT R(NAK)!
        let steps3: &[(&[u8], Result<&[u8], MockErr>)] = &[
            (&[PCB_S_DESELECT], Err(MockErr::Timeout)),
            (&[PCB_S_DESELECT], Ok(&[PCB_S_DESELECT])),
        ];
        let mut link3 = ScriptedLink::new(steps3);
        assert_eq!(s.deselect(&mut link3), Ok(()));
    }

    #[test]
    fn isodep_short_buffer_invalidates_session_and_rejects_oversized_ats() {
        // BufferTooSmall mid-chain invalidates the session.
        let mut s = session_fsc(5, 4);
        let steps: &[(&[u8], Result<&[u8], MockErr>)] =
            &[(&[0x02, 0x01], Ok(&[PCB_I_BLOCK | PCB_CHAINING, 1, 2, 3, 4]))];
        let mut link = ScriptedLink::new(steps);
        let mut tiny = [0u8; 2];
        assert_eq!(s.exchange(&mut link, &[0x01], &mut tiny), Err(MockErr::BufferTooSmall));
        assert_eq!(
            s.exchange(&mut link, &[0x01], &mut [0u8; 16]),
            Err(MockErr::SessionInvalid)
        );

        // Full 64-byte ATS retains all historical bytes; > 64 bytes rejected.
        let mut long_ats = [0x55u8; MAX_FRAME_BYTES];
        long_ats[0] = MAX_FRAME_BYTES as u8;
        long_ats[1] = 0x05; // no TA/TB/TC -> 62 historical bytes
        let s64 = SessionState::from_ats_bytes(&long_ats).unwrap();
        assert_eq!(s64.historical_bytes().len(), 62);
        assert!(SessionState::from_ats_bytes(&[0u8; MAX_FRAME_BYTES + 1]).is_none());
    }
}
