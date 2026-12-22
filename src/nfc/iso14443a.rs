//! ISO/IEC 14443-3A primitives: CRC-A, odd parity, Modified Miller RX decoding,
//! Manchester TX encoding (for CH585 `TMR0`/`TMR3` 13.56 MHz baseband), and
//! cascade anti-collision helpers.
//!
//! All functions in this module are pure `no_std` Rust with no hardware
//! accesses so they can be exhaustively unit-tested on the host.

// Some card-emulation baseband helpers (`TMR0_*`, `TMR3_*`, the DMA Manchester
// encoders, Miller) serve only `picc`, which is left out when `TMR0` or `TMR3`
// runs the time driver.
#![cfg_attr(any(feature = "time-driver-tmr0", feature = "time-driver-tmr3"), allow(dead_code))]

/// ISO/IEC 14443-3A short-frame commands.
pub const CMD_REQA: u8 = 0x26;
pub const CMD_WUPA: u8 = 0x52;
pub const CMD_SELECT_CL1: u8 = 0x93;
pub const CMD_SELECT_CL2: u8 = 0x95;
pub const CMD_SELECT_CL3: u8 = 0x97;
pub const CMD_HLTA: u8 = 0x50;

/// Cascade tag (byte 0 of CL1 for 7-byte UIDs).
pub const UID0_CT: u8 = 0x88;

/// SAK values.
pub const SAK_INCOMPLETE: u8 = 0x04;
pub const SAK_COMPLETE_T2T: u8 = 0x00;
pub const SAK_COMPLETE_ISODEP: u8 = 0x20;

/// `TMR0` capture word threshold separating real pulse durations (`< 0x0200_0000`)
/// from timeout / idle / processed sentinel words (`>= 0x0200_0000`).
pub(crate) const TMR0_IDLE_BIT: u32 = 0x0200_0000;

/// Sentinel written back into consumed `TMR0` DMA slots.
pub(crate) const TMR0_CONSUMED_SENTINEL: u32 = 0x0200_0001;

/// `TMR0` capture timeout (`CNT_END = 288` cycles of 13.56 MHz = 2.25 etu).
pub(crate) const TMR0_PICC_CNT_END: u32 = 288;

/// `TMR3` PWM period (`CNT_END = 18` cycles in `PWM_Times_4` 13.56 MHz mode).
pub(crate) const TMR3_PICC_CNT_END: u32 = 18;

/// `TMR3` DMA duty value for active 848 kHz subcarrier half-bit (`8 / 18` ≈ 50%).
pub(crate) const MANCHESTER_ON: u8 = 8;
/// `TMR3` DMA duty value for silent half-bit.
pub(crate) const MANCHESTER_OFF: u8 = 0;

/// Number of trailing zero words appended after Manchester data for EoF + PWM drain.
pub(crate) const MANCHESTER_EOF_WORDS: usize = 9;

/// Minimum `TMR3` DMA buffer size (in `u32` words) to encode `bit_len` bits.
/// SoF (2) + per full byte 9 bits * 2 half-bits + remainder * 2 + EoF (9).
#[inline]
pub(crate) const fn manchester_dma_words(bit_len: usize) -> usize {
    let full_bytes = bit_len / 8;
    let rem_bits = bit_len % 8;
    2 + full_bytes * 18 + rem_bits * 2 + MANCHESTER_EOF_WORDS
}

/// Pre-encoded half-bit byte count (excluding SoF and EoF) for `bit_len` bits.
#[inline]
pub(crate) const fn manchester_raw_len(bit_len: usize) -> usize {
    let full_bytes = bit_len / 8;
    let rem_bits = bit_len % 8;
    full_bytes * 18 + rem_bits * 2
}

/// Compute ISO/IEC 14443-3A CRC-A (CRC-16/CCITT-FALSE variant with init `0x6363`,
/// reflected polynomial `0x8408`).
///
/// Checking a received frame including its 2 trailing CRC bytes yields `0`.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
pub fn crc_a(data: &[u8]) -> u16 {
    let mut crc: u16 = 0x6363;
    for &b in data {
        let mut ch = b ^ (crc as u8);
        ch ^= ch << 4;
        crc = (crc >> 8) ^ ((ch as u16) << 8) ^ ((ch as u16) << 3) ^ ((ch as u16) >> 4);
    }
    crc
}

/// Compute CRC-A over `buf[..len]` and write the two CRC bytes (LSB first) at
/// `buf[len]` and `buf[len + 1]`. Returns the computed CRC.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
pub fn append_crc_a(buf: &mut [u8], len: usize) -> u16 {
    let crc = crc_a(&buf[..len]);
    buf[len] = (crc & 0xff) as u8;
    buf[len + 1] = (crc >> 8) as u8;
    crc
}

/// Odd parity bit for one byte (`1` if the byte has an even number of set bits).
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
pub const fn odd_parity(byte: u8) -> u8 {
    ((byte.count_ones() & 1) ^ 1) as u8
}

/// Fill `out_parity[..data.len()]` with the odd parity bit of each byte in `data`.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
pub fn calc_odd_parity(data: &[u8], out_parity: &mut [u8]) {
    let len = data.len().min(out_parity.len());
    let mut i = 0;
    while i < len {
        out_parity[i] = odd_parity(data[i]);
        i += 1;
    }
}

/// Check that every byte in `data` matches its odd parity bit in `parity`.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
pub fn check_odd_parity(data: &[u8], parity: &[u8]) -> bool {
    if data.len() > parity.len() {
        return false;
    }
    let mut i = 0;
    while i < data.len() {
        if odd_parity(data[i]) != (parity[i] & 1) {
            return false;
        }
        i += 1;
    }
    true
}

/// Compute ISO 14443-3A BCC (XOR of 4 UID bytes).
#[inline]
pub const fn calc_bcc(uid4: &[u8; 4]) -> u8 {
    uid4[0] ^ uid4[1] ^ uid4[2] ^ uid4[3]
}

/// Incremental Modified Miller decoder for `TMR0` 13.56 MHz rising-to-rising
/// capture durations.
#[derive(Clone, Copy, Debug)]
pub(crate) struct MillerDecoder {
    acc: u32,
    prev_bit: u8,
    bit_in_byte: u8,
    byte_idx: usize,
    total_bits: u16,
}

/// Outcome of feeding one `TMR0` capture word into [`MillerDecoder`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum MillerStep {
    /// Keep feeding capture words.
    Continue,
    /// End-of-frame reached cleanly (`>= 0x0200_0000`).
    /// Contains `(total_bits, last_bit_was_one)` for FDT timing selection.
    Done { bits: u16, last_bit_one: bool },
    /// Malformed pulse spacing or output buffer overflow.
    Error,
}

impl Default for MillerDecoder {
    #[inline]
    fn default() -> Self {
        Self::new()
    }
}

impl MillerDecoder {
    /// Create a fresh decoder positioned right after the SoF pulse.
    #[inline]
    pub const fn new() -> Self {
        Self {
            acc: 0,
            prev_bit: 0,
            bit_in_byte: 0,
            byte_idx: 0,
            total_bits: 0,
        }
    }

    /// Number of decoded bits so far (including parity bits).
    #[cfg(test)]
    #[inline]
    pub const fn total_bits(&self) -> u16 {
        self.total_bits
    }

    /// Push one decoded bit (`0` or `1`) into `data` / `parity`.
    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    #[inline]
    fn push_bit(&mut self, bit: u8, data: &mut [u8], parity: &mut [u8]) -> bool {
        if self.bit_in_byte == 8 {
            if self.byte_idx >= parity.len() {
                return false;
            }
            parity[self.byte_idx] = bit;
            self.byte_idx += 1;
            self.bit_in_byte = 0;
            if self.byte_idx < data.len() {
                data[self.byte_idx] = 0;
            }
        } else {
            if self.byte_idx >= data.len() {
                return false;
            }
            if self.bit_in_byte == 0 {
                data[self.byte_idx] = 0;
            }
            data[self.byte_idx] |= bit << self.bit_in_byte;
            self.bit_in_byte += 1;
        }
        self.total_bits = self.total_bits.saturating_add(1);
        true
    }

    /// Feed one `TMR0` capture word (`dt` in 13.56 MHz cycles, or `>= 0x0200_0000`
    /// for timeout/EoF).
    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    #[inline]
    pub fn feed(&mut self, sample: u32, data: &mut [u8], parity: &mut [u8]) -> MillerStep {
        // An idle/timeout word terminates the frame.
        if sample >= TMR0_IDLE_BIT {
            return self.finish_eof();
        }

        self.acc = self.acc.wrapping_add(sample);
        if self.acc <= 0x3f {
            // Short glitch / double edge (< 0.5 etu): accumulate with next sample.
            return MillerStep::Continue;
        }

        let dt = self.acc;
        self.acc = 0;

        if self.prev_bit == 0 {
            if (0x61..=0xa0).contains(&dt) {
                // ~1.0 etu -> bit 0, stay in state 0
                if !self.push_bit(0, data, parity) {
                    return MillerStep::Error;
                }
                self.prev_bit = 0;
                MillerStep::Continue
            } else if (0xa1..=0xe0).contains(&dt) {
                // ~1.5 etu -> bit 1, move to state 1
                if !self.push_bit(1, data, parity) {
                    return MillerStep::Error;
                }
                self.prev_bit = 1;
                MillerStep::Continue
            } else {
                MillerStep::Error
            }
        } else if (0x61..=0xa0).contains(&dt) {
            // ~1.0 etu -> bit 1, stay in state 1
            if !self.push_bit(1, data, parity) {
                return MillerStep::Error;
            }
            self.prev_bit = 1;
            MillerStep::Continue
        } else if (0xa1..=0xe0).contains(&dt) {
            // ~1.5 etu -> bits 0, 0, move to state 0
            if !self.push_bit(0, data, parity) || !self.push_bit(0, data, parity) {
                return MillerStep::Error;
            }
            self.prev_bit = 0;
            MillerStep::Continue
        } else if (0xe1..=0x120).contains(&dt) {
            // ~2.0 etu -> bits 0, 1, stay in state 1
            if !self.push_bit(0, data, parity) || !self.push_bit(1, data, parity) {
                return MillerStep::Error;
            }
            self.prev_bit = 1;
            MillerStep::Continue
        } else {
            MillerStep::Error
        }
    }

    /// Finalize when the EoF idle word arrives. If `prev_bit == 0`, the trailing
    /// un-pulsed zero bit of the EoF sequence was already pushed as the final
    /// pause or needs the trailing EoF adjustment.
    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    #[inline]
    pub fn finish_eof(&mut self) -> MillerStep {
        // In Modified Miller, EoF after a `0` produces one extra pause before the
        // silent EoF bit, so the last decoded bit in `prev_bit == 0` is actually
        // the EoF marker and must be stripped.
        if self.prev_bit == 0 && self.total_bits > 0 {
            self.total_bits -= 1;
            if self.bit_in_byte == 0 {
                if self.byte_idx > 0 {
                    self.byte_idx -= 1;
                    self.bit_in_byte = 8;
                }
            } else {
                self.bit_in_byte -= 1;
                // No need to mask higher bits for full-byte frames; for 7-bit short
                // frames (`REQA`/`WUPA`), clearing the stripped EoF bit keeps
                // `data[0]` clean (`0x26` / `0x52`).
            }
        }
        MillerStep::Done {
            bits: self.total_bits,
            last_bit_one: self.prev_bit != 0,
        }
    }
}

/// Pre-encode a PICC response (`data`, `parity`, `bit_len` bits) into compact
/// half-bit duty bytes (`MANCHESTER_ON` = 8, `MANCHESTER_OFF` = 0), excluding
/// SoF and EoF.
///
/// Returns the number of bytes written to `out`.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
pub(crate) fn encode_manchester_raw(data: &[u8], parity: &[u8], bit_len: usize, out: &mut [u8]) -> Option<usize> {
    let needed = manchester_raw_len(bit_len);
    if out.len() < needed || data.len() < bit_len.div_ceil(8) || parity.len() < bit_len / 8 {
        return None;
    }

    let mut out_idx = 0usize;
    let mut byte_idx = 0usize;
    let mut bit_in_byte = 0u8;
    let mut rem = bit_len;

    while rem > 0 {
        let bit = (data[byte_idx] >> bit_in_byte) & 1;
        if bit != 0 {
            out[out_idx] = MANCHESTER_ON;
            out[out_idx + 1] = MANCHESTER_OFF;
        } else {
            out[out_idx] = MANCHESTER_OFF;
            out[out_idx + 1] = MANCHESTER_ON;
        }
        out_idx += 2;
        bit_in_byte += 1;
        rem -= 1;

        if bit_in_byte == 8 {
            let p = parity[byte_idx] & 1;
            if p != 0 {
                out[out_idx] = MANCHESTER_ON;
                out[out_idx + 1] = MANCHESTER_OFF;
            } else {
                out[out_idx] = MANCHESTER_OFF;
                out[out_idx + 1] = MANCHESTER_ON;
            }
            out_idx += 2;
            byte_idx += 1;
            bit_in_byte = 0;
        }
    }

    Some(out_idx)
}

/// Encode a complete PICC Manchester frame (SoF + data/parity + EoF) into the
/// `TMR3` `u32` DMA buffer. Returns the total number of `u32` words written.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
pub(crate) fn encode_manchester_dma(data: &[u8], parity: &[u8], bit_len: usize, dma_out: &mut [u32]) -> Option<usize> {
    let total = manchester_dma_words(bit_len);
    if dma_out.len() < total || data.len() < bit_len.div_ceil(8) || parity.len() < bit_len / 8 {
        return None;
    }

    // Start-of-Frame: subcarrier ON for first half-bit, OFF for second half-bit.
    dma_out[0] = MANCHESTER_ON as u32;
    dma_out[1] = MANCHESTER_OFF as u32;

    let mut pos = 2usize;
    let mut byte_idx = 0usize;
    let mut bit_in_byte = 0u8;
    let mut rem = bit_len;

    while rem > 0 {
        let bit = (data[byte_idx] >> bit_in_byte) & 1;
        if bit != 0 {
            dma_out[pos] = MANCHESTER_ON as u32;
            dma_out[pos + 1] = MANCHESTER_OFF as u32;
        } else {
            dma_out[pos] = MANCHESTER_OFF as u32;
            dma_out[pos + 1] = MANCHESTER_ON as u32;
        }
        pos += 2;
        bit_in_byte += 1;
        rem -= 1;

        if bit_in_byte == 8 {
            let p = parity[byte_idx] & 1;
            if p != 0 {
                dma_out[pos] = MANCHESTER_ON as u32;
                dma_out[pos + 1] = MANCHESTER_OFF as u32;
            } else {
                dma_out[pos] = MANCHESTER_OFF as u32;
                dma_out[pos + 1] = MANCHESTER_ON as u32;
            }
            pos += 2;
            byte_idx += 1;
            bit_in_byte = 0;
        }
    }

    // End-of-Frame: 9 zero words (0x24 bytes) for EoF + PWM pipeline drain.
    let mut z = 0;
    while z < MANCHESTER_EOF_WORDS {
        dma_out[pos + z] = 0;
        z += 1;
    }

    Some(pos + MANCHESTER_EOF_WORDS)
}

/// Copy a pre-encoded Manchester raw half-bit slice (from [`encode_manchester_raw`])
/// into the `TMR3` `u32` DMA buffer with SoF and EoF framing.
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
pub(crate) fn expand_manchester_raw_to_dma(raw: &[u8], dma_out: &mut [u32]) -> Option<usize> {
    let total = 2 + raw.len() + MANCHESTER_EOF_WORDS;
    if dma_out.len() < total {
        return None;
    }

    dma_out[0] = MANCHESTER_ON as u32;
    dma_out[1] = MANCHESTER_OFF as u32;

    let mut i = 0;
    while i < raw.len() {
        dma_out[2 + i] = raw[i] as u32;
        i += 1;
    }

    let eof_start = 2 + raw.len();
    let mut z = 0;
    while z < MANCHESTER_EOF_WORDS {
        dma_out[eof_start + z] = 0;
        z += 1;
    }

    Some(total)
}

/// Result of handling one ISO 14443-3A `SELECT_CLn` command (`0x93`/`0x95`/`0x97`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SelectResult {
    /// No match or malformed frame — stay silent and return to IDLE.
    Ignore,
    /// Anti-collision request (`NVB == 0x20`) — send 5-byte UID+BCC (40 bits).
    SendUid,
    /// Full select (`NVB == 0x70`) matched UID & CRC — send 3-byte SAK+CRC (24 bits)
    /// and advance to next state.
    Selected,
}

/// Evaluate an ISO 14443-3A `SELECT` frame against one 4-byte cascade level UID.
///
/// Supports single-tag anti-collision (`NVB == 0x20` request and `NVB == 0x70`
/// full select); intermediate bit-oriented anti-collision `NVB` values return
/// [`SelectResult::Ignore`].
#[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
#[inline]
pub fn evaluate_select(rx_data: &[u8], rx_bits: u16, uid_cl: &[u8; 4]) -> SelectResult {
    if rx_data.len() < 2 {
        return SelectResult::Ignore;
    }
    let nvb = rx_data[1];
    match nvb {
        0x20 if rx_bits == 18 => SelectResult::SendUid,
        0x70 if rx_bits == 81 && rx_data.len() >= 9 => {
            let bcc = calc_bcc(uid_cl);
            if rx_data[2] == uid_cl[0]
                && rx_data[3] == uid_cl[1]
                && rx_data[4] == uid_cl[2]
                && rx_data[5] == uid_cl[3]
                && rx_data[6] == bcc
                && crc_a(&rx_data[..9]) == 0
            {
                SelectResult::Selected
            } else {
                SelectResult::Ignore
            }
        }
        _ => SelectResult::Ignore,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Helper: synthesize `TMR0` Modified Miller capture pulses for a frame of
    /// `data` bytes (or 7-bit short frame if `bits == 7`) + trailing EoF sentinel.
    fn synthesize_miller_pulses(data: &[u8], bits: usize) -> [u32; 256] {
        // Modified Miller (PCD -> PICC, 13.56 MHz cycles, 1 etu = 128):
        // Sequence X (bit 1): pause at +64 (middle of bit)
        // Sequence Y (bit 0 after 1): no pause
        // Sequence Z (bit 0 after 0 or SoF): pause at +0 (start of bit)
        // SoF = sequence Z (pause at t=0)
        // EoF = sequence Y (if prev=1, no pause) or sequence Z (if prev=0, pause at start) + silence
        let mut pauses = [0u32; 256];
        let mut p_cnt = 0usize;

        // SoF pause at t = 0
        pauses[p_cnt] = 0;
        p_cnt += 1;

        let mut t = 128u32;
        let mut prev_bit = 0u8;

        let mut rem = bits;
        let mut byte_idx = 0usize;
        let mut bit_idx = 0u8;
        while rem > 0 {
            let bit = (data[byte_idx] >> bit_idx) & 1;
            if bit == 1 {
                pauses[p_cnt] = t + 64;
                p_cnt += 1;
            } else if prev_bit == 0 {
                pauses[p_cnt] = t;
                p_cnt += 1;
            }
            prev_bit = bit;
            t += 128;
            bit_idx += 1;
            rem -= 1;

            if bit_idx == 8 {
                let p = odd_parity(data[byte_idx]);
                if p == 1 {
                    pauses[p_cnt] = t + 64;
                    p_cnt += 1;
                } else if prev_bit == 0 {
                    pauses[p_cnt] = t;
                    p_cnt += 1;
                }
                prev_bit = p;
                t += 128;
                byte_idx += 1;
                bit_idx = 0;
            }
        }

        // EoF: if last bit was 0, sequence Z emits a pause at start of EoF bit.
        if prev_bit == 0 {
            pauses[p_cnt] = t;
            p_cnt += 1;
        }

        let mut out = [TMR0_IDLE_BIT | TMR0_PICC_CNT_END; 256];
        for i in 1..p_cnt {
            out[i - 1] = pauses[i] - pauses[i - 1];
        }
        out
    }

    #[test]
    fn crc_a_known_vectors() {
        // ISO 14443-3A READ page 0: [0x30, 0x00] -> CRC = 0x02, 0xA8
        let mut frame = [0x30u8, 0x00, 0, 0];
        let crc = append_crc_a(&mut frame, 2);
        assert_eq!(crc, 0xA802);
        assert_eq!(frame[2], 0x02);
        assert_eq!(frame[3], 0xA8);
        assert_eq!(crc_a(&frame), 0);

        // SAK 0x00 -> CRC-A check
        let mut sak = [0x00u8, 0, 0];
        append_crc_a(&mut sak, 1);
        assert_eq!(crc_a(&sak), 0);
    }

    #[test]
    fn odd_parity_table() {
        assert_eq!(odd_parity(0x00), 1);
        assert_eq!(odd_parity(0x01), 0);
        assert_eq!(odd_parity(0x03), 1);
        assert_eq!(odd_parity(0x26), 0); // 3 bits set -> parity 0
        assert_eq!(odd_parity(0x52), 0); // 3 bits set -> parity 0
        assert_eq!(odd_parity(0x93), 1); // 4 bits set -> parity 1
        assert_eq!(odd_parity(0xff), 1); // 8 bits set -> parity 1
    }

    #[test]
    fn decode_reqa_and_wupa() {
        for &cmd in &[CMD_REQA, CMD_WUPA] {
            let pulses = synthesize_miller_pulses(&[cmd], 7);
            let mut dec = MillerDecoder::new();
            let mut data = [0u8; 8];
            let mut parity = [0u8; 8];
            let mut res = MillerStep::Continue;
            for &p in &pulses {
                res = dec.feed(p, &mut data, &mut parity);
                if res != MillerStep::Continue {
                    break;
                }
            }
            assert_eq!(
                res,
                MillerStep::Done {
                    bits: 7,
                    last_bit_one: ((cmd >> 6) & 1) != 0,
                }
            );
            assert_eq!(data[0], cmd);
        }
    }

    #[test]
    fn decode_read_command_with_crc_and_parity() {
        let mut cmd = [0x30u8, 0x04, 0, 0];
        append_crc_a(&mut cmd, 2);
        let pulses = synthesize_miller_pulses(&cmd, 32);

        let mut dec = MillerDecoder::new();
        let mut data = [0u8; 8];
        let mut parity = [0u8; 8];
        let mut res = MillerStep::Continue;
        for &p in &pulses {
            res = dec.feed(p, &mut data, &mut parity);
            if res != MillerStep::Continue {
                break;
            }
        }
        match res {
            MillerStep::Done { bits, .. } => assert_eq!(bits, 36),
            other => panic!("unexpected decode result: {other:?}"),
        }
        assert_eq!(&data[..4], &cmd);
        assert!(check_odd_parity(&data[..4], &parity[..4]));
        assert_eq!(crc_a(&data[..4]), 0);
    }

    #[test]
    fn manchester_encoding_4bit_ack_and_16bit_atqa() {
        // 4-bit ACK (0x0A = 0b1010, LSB first: 0, 1, 0, 1) -> no parity bit
        let mut dma = [0xffu32; 32];
        let words = encode_manchester_dma(&[0x0A], &[0], 4, &mut dma).unwrap();
        assert_eq!(words, 2 + 8 + MANCHESTER_EOF_WORDS);
        // SoF = [8, 0]
        assert_eq!(&dma[0..2], &[8, 0]);
        // bits: 0=[0,8], 1=[8,0], 0=[0,8], 1=[8,0]
        assert_eq!(&dma[2..10], &[0, 8, 8, 0, 0, 8, 8, 0]);
        assert!(dma[10..words].iter().all(|&w| w == 0));

        // 16-bit ATQA [0x44, 0x00] -> raw expand matches direct DMA encode
        let atqa = [0x44u8, 0x00];
        let mut par = [0u8; 2];
        calc_odd_parity(&atqa, &mut par);
        let mut raw = [0u8; manchester_raw_len(16)];
        let raw_len = encode_manchester_raw(&atqa, &par, 16, &mut raw).unwrap();
        assert_eq!(raw_len, 36);

        let mut dma_a = [0u32; 64];
        let mut dma_b = [0u32; 64];
        let len_a = encode_manchester_dma(&atqa, &par, 16, &mut dma_a).unwrap();
        let len_b = expand_manchester_raw_to_dma(&raw, &mut dma_b).unwrap();
        assert_eq!(len_a, len_b);
        assert_eq!(&dma_a[..len_a], &dma_b[..len_b]);

        // Undersized data or parity slices must return None instead of panicking.
        assert_eq!(encode_manchester_raw(&atqa[..1], &par, 16, &mut raw), None);
        assert_eq!(encode_manchester_raw(&atqa, &par[..1], 16, &mut raw), None);
        assert_eq!(encode_manchester_dma(&atqa[..1], &par, 16, &mut dma_a), None);
        assert_eq!(encode_manchester_dma(&atqa, &par[..1], 16, &mut dma_a), None);
    }

    #[test]
    fn evaluate_select_paths() {
        let uid = [0x88, 0x04, 0xAE, 0x38];
        let bcc = calc_bcc(&uid);
        assert_eq!(bcc, 0x1A);
        assert_eq!(evaluate_select(&[0x93, 0x20], 18, &uid), SelectResult::SendUid);
        // NVB 0x20 with the wrong bit count is not an anticollision request.
        assert_eq!(evaluate_select(&[0x93, 0x20], 16, &uid), SelectResult::Ignore);

        // Exact SELECT CL1 captured from an iPhone during bring-up.
        let select = [0x93, 0x70, 0x88, 0x04, 0xae, 0x38, 0x1a, 0x70, 0xa3];
        assert_eq!(crc_a(&select[..7]), 0xa370);
        assert_eq!(evaluate_select(&select, 81, &uid), SelectResult::Selected);

        let mut bad_crc = select;
        bad_crc[8] ^= 1;
        assert_eq!(evaluate_select(&bad_crc, 81, &uid), SelectResult::Ignore);
        let mut bad_uid = select;
        bad_uid[3] ^= 1;
        assert_eq!(evaluate_select(&bad_uid, 81, &uid), SelectResult::Ignore);
        assert_eq!(evaluate_select(&select, 72, &uid), SelectResult::Ignore);
        assert_eq!(evaluate_select(&[0x93], 9, &uid), SelectResult::Ignore);
    }

    #[test]
    fn parity_helpers_round_trip() {
        let data = [0x00u8, 0x01, 0x93, 0x70, 0xff];
        let mut par = [0u8; 5];
        calc_odd_parity(&data, &mut par);
        assert_eq!(par, [1, 0, 1, 0, 1]);
        assert!(check_odd_parity(&data, &par));
        par[2] ^= 1;
        assert!(!check_odd_parity(&data, &par));
        assert!(!check_odd_parity(&data, &par[..2]));
    }

    #[test]
    fn miller_decoder_default_and_error_paths() {
        let mut dec = MillerDecoder::default();
        assert_eq!(dec.total_bits(), 0);
        let mut data = [0u8; 1];
        let mut par = [0u8; 1];
        // Short glitch (<= 0x3f) accumulates; out-of-window pulse widths return Error.
        assert_eq!(dec.feed(10, &mut data, &mut par), MillerStep::Continue);
        assert_eq!(dec.feed(0x40, &mut data, &mut par), MillerStep::Error); // 10 + 0x40 = 0x4a invalid
        assert_eq!(MillerDecoder::new().feed(0x140, &mut data, &mut par), MillerStep::Error);
        // Zero-bit buffer overflow during feed returns Error.
        let mut dec2 = MillerDecoder::new();
        assert_eq!(dec2.feed(128, &mut [], &mut []), MillerStep::Error);
        // Zero-parity encode_manchester_dma branch + expand_manchester_raw_to_dma too-small out.
        let mut dma = [0u32; 64];
        assert!(encode_manchester_dma(&[0x01], &[0x00], 8, &mut dma).is_some());
        assert_eq!(expand_manchester_raw_to_dma(&[0u8; 16], &mut dma[..4]), None);
    }
}
