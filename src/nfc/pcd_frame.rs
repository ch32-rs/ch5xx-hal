//! FIFO word (un)packing for the CH585/CH584 hardware NFC-A reader engine.
//!
//! The PCD engine at `0x4000_E000` exchanges frames through the 16-bit
//! `FIFO_DATA` port, with two different layouts:
//!
//! - **TX**: one word per byte. Bits `[7:0]` hold the byte (sent LSB first),
//!   bit 8 its parity bit; a trailing partial byte (`1..=7` bits, e.g. the
//!   7-bit `REQA`) is a word of its own without parity. `BIT_CNT` is programmed
//!   with the on-air length `9 * full_bytes + trailing_bits`.
//! - **RX**: a contiguous bit stream, 16 bits per word, stream bit `k` at
//!   `word[k / 16]` bit `k % 16`. Each byte is 8 data bits followed by its
//!   parity bit; `BIT_CNT` reads back the received length including parity.
//!   A final chunk of 8 bits or fewer (e.g. a 4-bit ACK/NAK) carries no parity.
//!
//! The hardware neither computes nor checks parity or CRC; callers do it with
//! [`crate::nfc::iso14443a`].
//!
//! All functions here are pure and unit-tested on the host.

/// Words written to the FIFO before a transfer starts; the FIFO holds at least this many.
pub const FIFO_DEPTH: usize = 8;
/// Words moved per `TX_FIFO_TH` / `RX_FIFO_TH` interrupt.
pub const FIFO_CHUNK: usize = 5;

/// Number of on-air bits for `data_bits` bits of payload (parity included).
#[inline]
pub const fn on_air_bits(data_bits: usize) -> usize {
    (data_bits / 8) * 9 + data_bits % 8
}

/// Number of RX FIFO words holding `rx_bits` stream bits.
#[inline]
pub const fn rx_words(rx_bits: usize) -> usize {
    rx_bits.div_ceil(16)
}

/// Pack `data_bits` bits of `data` (with one parity bit per full byte taken
/// from `parity`) into TX FIFO words.
///
/// Returns `(words, on_air_bits)`, or `None` if a buffer is too small, the frame
/// is shorter than 4 bits, or
/// longer than `BIT_CNT` can express.
pub fn pack_tx(data: &[u8], parity: &[u8], data_bits: usize, out: &mut [u16]) -> Option<(usize, u16)> {
    if data_bits < 4 {
        return None;
    }
    let full = data_bits / 8;
    let rem = data_bits % 8;
    let words = full + usize::from(rem != 0);
    if data.len() < words || parity.len() < full || out.len() < words {
        return None;
    }
    let bits = u16::try_from(on_air_bits(data_bits)).ok()?;
    for i in 0..full {
        out[i] = u16::from(data[i]) | (u16::from(parity[i] & 1) << 8);
    }
    if rem != 0 {
        out[full] = u16::from(data[full] & ((1u8 << rem) - 1));
    }
    Some((words, bits))
}

/// Unpack `rx_bits` received stream bits from RX FIFO `words` into bytes and
/// their parity bits.
///
/// `first_bit_offset` (`0..=7`) supports bit-oriented anticollision frames:
/// the first byte then carries only `8 - first_bit_offset` bits, returned
/// right-aligned (the caller merges them above the bits it already knows).
///
/// Bytes without a received parity bit (a final chunk of 8 bits or fewer) get
/// parity `0`. Returns the number of bytes written, or `None` if a buffer is too
/// small or `first_bit_offset > 7`.
pub fn unpack_rx(
    words: &[u16],
    rx_bits: u16,
    first_bit_offset: u8,
    data: &mut [u8],
    parity: &mut [u8],
) -> Option<usize> {
    if first_bit_offset > 7 {
        return None;
    }
    let total = usize::from(rx_bits);
    if words.len() < rx_words(total) {
        return None;
    }
    let bit = |k: usize| ((words[k / 16] >> (k % 16)) & 1) as u8;

    let mut k = 0usize;
    let mut n = 0usize;
    while k < total {
        let data_len = if n == 0 { 8 - usize::from(first_bit_offset) } else { 8 };
        let remaining = total - k;
        let take = remaining.min(data_len);
        if n >= data.len() || n >= parity.len() {
            return None;
        }
        let mut byte = 0u8;
        for i in 0..take {
            byte |= bit(k + i) << i;
        }
        k += take;
        data[n] = byte;
        parity[n] = if remaining > data_len {
            k += 1;
            bit(k - 1)
        } else {
            0
        };
        n += 1;
    }
    Some(n)
}

/// Hardware RX timeout ticks (`8 / fc` each) for `us` microseconds, rounded up
/// and clamped to `1..=0xFFFF` (`0` expires immediately on CH585 silicon).
#[inline]
pub(crate) const fn timeout_ticks_8fc(us: u32) -> u16 {
    // 13.56 MHz / 8 = 339 / 200 ticks/us. Beyond 38_664 us the count passes
    // 0xFFFF anyway, so clamping first keeps the product in u32.
    let us = if us > 40_000 { 40_000 } else { us };
    let t = (us * 339).div_ceil(200);
    if t > 0xFFFF {
        0xFFFF
    } else if t == 0 {
        1
    } else {
        t as u16
    }
}

/// Result of running ISO/IEC 14443-3A cascade anticollision + select.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct SelectedUid {
    pub uid: [u8; 10],
    pub uid_len: u8,
    pub sak: u8,
}

/// Pure single-card ISO/IEC 14443-3A cascade anticollision + select engine,
/// shared by [`crate::nfc::pcd::Pcd::select`] and host unit tests.
pub(crate) fn select_cascade<E>(
    mut exchange: impl FnMut(&[u8], &mut [u8], usize) -> Result<(), E>,
    err_bcc: impl Fn() -> E,
    err_crc: impl Fn() -> E,
    err_protocol: impl Fn() -> E,
) -> Result<SelectedUid, E> {
    use crate::nfc::iso14443a::{
        append_crc_a, calc_bcc, crc_a, CMD_SELECT_CL1, CMD_SELECT_CL2, CMD_SELECT_CL3, SAK_INCOMPLETE, UID0_CT,
    };

    let mut out = SelectedUid {
        uid: [0; 10],
        uid_len: 0,
        sak: 0,
    };
    let levels = [CMD_SELECT_CL1, CMD_SELECT_CL2, CMD_SELECT_CL3];
    for (level_idx, &sel) in levels.iter().enumerate() {
        let mut uid = [0u8; 8];
        exchange(&[sel, 0x20], &mut uid, 5)?;
        let uid4 = [uid[0], uid[1], uid[2], uid[3]];
        if calc_bcc(&uid4) != uid[4] {
            return Err(err_bcc());
        }

        let mut cmd = [0u8; 9];
        cmd[0] = sel;
        cmd[1] = 0x70;
        cmd[2..7].copy_from_slice(&uid[..5]);
        append_crc_a(&mut cmd, 7);
        let mut sak = [0u8; 4];
        exchange(&cmd, &mut sak, 3)?;
        if crc_a(&sak[..3]) != 0 {
            return Err(err_crc());
        }

        let incomplete = sak[0] & SAK_INCOMPLETE != 0;
        let is_last_level = level_idx + 1 == levels.len();
        // The cascade tag opens levels 1 and 2 only: at level 3 the first byte is
        // UID6, which may be 0x88.
        let bad = if is_last_level {
            incomplete
        } else {
            (uid4[0] == UID0_CT) != incomplete
        };
        if bad {
            return Err(err_protocol());
        }

        let cur_len = usize::from(out.uid_len);
        if incomplete {
            out.uid[cur_len..cur_len + 3].copy_from_slice(&uid4[1..4]);
            out.uid_len += 3;
        } else {
            out.uid[cur_len..cur_len + 4].copy_from_slice(&uid4);
            out.uid_len += 4;
            out.sak = sak[0];
            return Ok(out);
        }
    }
    Err(err_protocol())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nfc::iso14443a::{append_crc_a, calc_odd_parity, crc_a, odd_parity};

    /// Build an RX FIFO image the way the hardware would: a contiguous stream
    /// of `data` bytes each followed by its odd parity bit, then `tail_bits`
    /// bits of `tail` without parity.
    fn rx_stream(data: &[u8], tail: u8, tail_bits: usize, words: &mut [u16]) -> u16 {
        words.iter_mut().for_each(|w| *w = 0);
        let mut k = 0usize;
        let mut push = |b: u8| {
            words[k / 16] |= u16::from(b & 1) << (k % 16);
            k += 1;
        };
        for &byte in data {
            for i in 0..8 {
                push(byte >> i);
            }
            push(odd_parity(byte));
        }
        for i in 0..tail_bits {
            push(tail >> i);
        }
        k as u16
    }

    #[test]
    fn short_frame_reqa_packs_seven_bits() {
        let mut out = [0u16; 4];
        assert_eq!(pack_tx(&[0x26], &[], 7, &mut out), Some((1, 7)));
        assert_eq!(out[0], 0x0026);
        // WUPA, with garbage above the 7th bit masked off.
        assert_eq!(pack_tx(&[0xD2], &[], 7, &mut out), Some((1, 7)));
        assert_eq!(out[0], 0x0052);
    }

    #[test]
    fn anticollision_packs_parity_in_bit_8() {
        let cmd = [0x93u8, 0x20];
        let mut par = [0u8; 2];
        calc_odd_parity(&cmd, &mut par);
        let mut out = [0u16; 4];
        assert_eq!(pack_tx(&cmd, &par, 16, &mut out), Some((2, 18)));
        assert_eq!(&out[..2], &[0x0193, 0x0020]);
    }

    #[test]
    fn select_and_long_frames() {
        let mut cmd = [0u8; 9];
        cmd[..7].copy_from_slice(&[0x93, 0x70, 0x88, 0x04, 0xAE, 0x38, 0x1A]);
        append_crc_a(&mut cmd, 7);
        let mut par = [0u8; 9];
        calc_odd_parity(&cmd, &mut par);
        let mut out = [0u16; 16];
        assert_eq!(pack_tx(&cmd, &par, 72, &mut out), Some((9, 81)));
        for i in 0..9 {
            assert_eq!(out[i] & 0xff, u16::from(cmd[i]));
            assert_eq!(out[i] >> 8, u16::from(par[i]));
        }
        // 18-byte COMP_WRITE second half: more words than the FIFO depth.
        let long = [0x5Au8; 18];
        let mut lpar = [0u8; 18];
        calc_odd_parity(&long, &mut lpar);
        assert_eq!(pack_tx(&long, &lpar, 144, &mut out[..]), None); // out too small
        let mut big = [0u16; 18];
        assert_eq!(pack_tx(&long, &lpar, 144, &mut big), Some((18, 162)));
    }

    #[test]
    fn pack_rejects_bad_inputs() {
        let mut out = [0u16; 2];
        assert_eq!(pack_tx(&[0x26], &[], 3, &mut out), None);
        assert_eq!(pack_tx(&[0x93, 0x20], &[1], 16, &mut out), None); // missing parity
        assert_eq!(pack_tx(&[0x93], &[1], 16, &mut out), None); // missing data
        assert_eq!(pack_tx(&[1, 2, 3], &[1, 1, 1], 24, &mut out), None); // out too small
    }

    #[test]
    fn atqa_from_hardware_words() {
        // ATQA 0x0044 as the engine stores it: parities 1 and 1, BIT_CNT 18.
        let words = [0x0144u16, 0x0002];
        let mut data = [0u8; 4];
        let mut par = [0u8; 4];
        assert_eq!(unpack_rx(&words, 18, 0, &mut data, &mut par), Some(2));
        assert_eq!(&data[..2], &[0x44, 0x00]);
        assert_eq!(&par[..2], &[1, 1]);
    }

    #[test]
    fn ack_nak_four_bit_reply() {
        let mut data = [0u8; 2];
        let mut par = [0xffu8; 2];
        assert_eq!(unpack_rx(&[0x000A], 4, 0, &mut data, &mut par), Some(1));
        assert_eq!((data[0], par[0]), (0x0A, 0));
    }

    #[test]
    fn uid_and_t2t_read_round_trip() {
        // CL1 anticollision answer: 4 UID bytes + BCC = 45 bits.
        let uid = [0x88u8, 0x04, 0xAE, 0x38, 0x1A];
        let mut words = [0u16; 16];
        let bits = rx_stream(&uid, 0, 0, &mut words);
        assert_eq!(bits, 45);
        let mut data = [0u8; 24];
        let mut par = [0u8; 24];
        assert_eq!(unpack_rx(&words, bits, 0, &mut data, &mut par), Some(5));
        assert_eq!(&data[..5], &uid);
        for i in 0..5 {
            assert_eq!(par[i], odd_parity(uid[i]));
        }

        // T2T READ answer: 16 data bytes + CRC = 162 bits over 11 words.
        let mut page = [0u8; 18];
        for (i, b) in page.iter_mut().take(16).enumerate() {
            *b = (i as u8).wrapping_mul(37) ^ 0xA5;
        }
        append_crc_a(&mut page, 16);
        let bits = rx_stream(&page, 0, 0, &mut words);
        assert_eq!(bits, 162);
        assert_eq!(rx_words(162), 11);
        assert_eq!(unpack_rx(&words, bits, 0, &mut data, &mut par), Some(18));
        assert_eq!(&data[..18], &page);
        assert_eq!(crc_a(&data[..18]), 0);
    }

    #[test]
    fn bit_oriented_first_byte_offset() {
        // Anticollision resumed at bit 3 of the first UID byte: the card sends
        // the remaining 5 bits of byte 0, its parity, then full bytes.
        let full = [0x04u8, 0xAE];
        let first = 0xB5u8; // byte whose low 3 bits the reader already knows
        let mut words = [0u16; 4];
        let mut k = 0usize;
        let mut push = |b: u8| {
            words[k / 16] |= u16::from(b & 1) << (k % 16);
            k += 1;
        };
        for i in 3..8 {
            push(first >> i);
        }
        push(odd_parity(first));
        for &byte in &full {
            for i in 0..8 {
                push(byte >> i);
            }
            push(odd_parity(byte));
        }
        let bits = k as u16;
        let mut data = [0u8; 4];
        let mut par = [0u8; 4];
        assert_eq!(unpack_rx(&words, bits, 3, &mut data, &mut par), Some(3));
        assert_eq!(data[0], first >> 3);
        assert_eq!((data[0] << 3) | (first & 0x07), first);
        assert_eq!(par[0], odd_parity(first));
        assert_eq!(&data[1..3], &full);
    }

    #[test]
    fn unpack_rejects_short_buffers() {
        let mut data = [0u8; 1];
        let mut par = [0u8; 1];
        assert_eq!(unpack_rx(&[0x0144, 0x0002], 18, 0, &mut data, &mut par), None);
        assert_eq!(unpack_rx(&[0x0144], 18, 0, &mut [0u8; 4], &mut [0u8; 4]), None);
        assert_eq!(unpack_rx(&[0], 4, 8, &mut [0u8; 4], &mut [0u8; 4]), None);
        assert_eq!(unpack_rx(&[], 0, 0, &mut [0u8; 0], &mut [0u8; 0]), Some(0));
        // Trailing partial bits without parity.
        let mut words = [0u16; 4];
        let bits = rx_stream(&[0xA5], 0x03, 2, &mut words);
        let mut out = [0u8; 4];
        let mut par = [0u8; 4];
        assert_eq!(unpack_rx(&words, bits, 0, &mut out, &mut par), Some(2));
        assert_eq!((out[0], out[1]), (0xA5, 0x03));
    }

    #[test]
    fn timeout_ticks_calibration_8fc() {
        assert_eq!(timeout_ticks_8fc(0), 1);
        assert_eq!(timeout_ticks_8fc(1), 2);
        assert_eq!(timeout_ticks_8fc(1_000), 1_695);
        assert_eq!(timeout_ticks_8fc(38_663), 65_534);
        assert_eq!(timeout_ticks_8fc(38_664), 0xFFFF);
        assert_eq!(timeout_ticks_8fc(1_000_000), 0xFFFF);
        assert_eq!(timeout_ticks_8fc(u32::MAX), 0xFFFF);
        // Same as the exact 64-bit formula.
        for us in (0..=100_000).chain([u32::MAX - 1, u32::MAX]) {
            let exact = (u64::from(us) * 13_560_000).div_ceil(8_000_000).clamp(1, 0xFFFF);
            assert_eq!(u64::from(timeout_ticks_8fc(us)), exact, "{us} us");
        }
    }

    #[test]
    fn select_cascade_4_7_10_byte_uids_and_errors() {
        use crate::nfc::iso14443a::calc_bcc;

        #[derive(Debug, PartialEq)]
        enum E {
            Bcc,
            Crc,
            Proto,
            Unexpected,
        }

        let make_sak = |s: u8| -> [u8; 3] {
            let mut b = [s, 0, 0];
            append_crc_a(&mut b, 1);
            b
        };
        let make_cl = |u: [u8; 4]| -> [u8; 5] { [u[0], u[1], u[2], u[3], calc_bcc(&u)] };

        // 4-byte UID (single cascade level)
        let u4 = make_cl([0x5C, 0x0F, 0x35, 0x71]);
        let s4 = make_sak(0x20);
        let mut step = 0;
        let sel = select_cascade(
            |tx, rx, expect| {
                step += 1;
                match (step, tx[0], tx[1], expect) {
                    (1, 0x93, 0x20, 5) => rx[..5].copy_from_slice(&u4),
                    (2, 0x93, 0x70, 3) => rx[..3].copy_from_slice(&s4),
                    _ => return Err(E::Unexpected),
                }
                Ok(())
            },
            || E::Bcc,
            || E::Crc,
            || E::Proto,
        )
        .unwrap();
        assert_eq!(
            (sel.uid_len, sel.sak, &sel.uid[..4]),
            (4, 0x20, &[0x5C, 0x0F, 0x35, 0x71][..])
        );

        // 7-byte UID (CL1 + CL2)
        let u7_1 = make_cl([0x88, 0x04, 0xA2, 0x11]);
        let s7_1 = make_sak(0x04);
        let u7_2 = make_cl([0x27, 0xAE, 0x61, 0x80]);
        let s7_2 = make_sak(0x00);
        let mut step = 0;
        let sel = select_cascade(
            |tx, rx, _| {
                step += 1;
                match (step, tx[0], tx[1]) {
                    (1, 0x93, 0x20) => rx[..5].copy_from_slice(&u7_1),
                    (2, 0x93, 0x70) => rx[..3].copy_from_slice(&s7_1),
                    (3, 0x95, 0x20) => rx[..5].copy_from_slice(&u7_2),
                    (4, 0x95, 0x70) => rx[..3].copy_from_slice(&s7_2),
                    _ => return Err(E::Unexpected),
                }
                Ok(())
            },
            || E::Bcc,
            || E::Crc,
            || E::Proto,
        )
        .unwrap();
        assert_eq!(
            (sel.uid_len, sel.sak, &sel.uid[..7]),
            (7, 0x00, &[0x04, 0xA2, 0x11, 0x27, 0xAE, 0x61, 0x80][..])
        );

        // 10-byte UID (CL1 + CL2 + CL3)
        let u10_2 = make_cl([0x88, 0x27, 0xAE, 0x61]);
        let u10_3 = make_cl([0x80, 0x12, 0x34, 0x56]);
        let s10_3 = make_sak(0x20);
        let mut step = 0;
        let sel = select_cascade(
            |tx, rx, _| {
                step += 1;
                match (step, tx[0], tx[1]) {
                    (1, 0x93, 0x20) => rx[..5].copy_from_slice(&u7_1),
                    (2, 0x93, 0x70) => rx[..3].copy_from_slice(&s7_1),
                    (3, 0x95, 0x20) => rx[..5].copy_from_slice(&u10_2),
                    (4, 0x95, 0x70) => rx[..3].copy_from_slice(&s7_1),
                    (5, 0x97, 0x20) => rx[..5].copy_from_slice(&u10_3),
                    (6, 0x97, 0x70) => rx[..3].copy_from_slice(&s10_3),
                    _ => return Err(E::Unexpected),
                }
                Ok(())
            },
            || E::Bcc,
            || E::Crc,
            || E::Proto,
        )
        .unwrap();
        assert_eq!(
            (sel.uid_len, sel.sak, &sel.uid[..10]),
            (
                10,
                0x20,
                &[0x04, 0xA2, 0x11, 0x27, 0xAE, 0x61, 0x80, 0x12, 0x34, 0x56][..]
            )
        );

        // 10-byte UID whose UID6 is 0x88: at level 3 it is data, not a cascade tag.
        let c1 = make_cl([0x88, 0x04, 0x01, 0x02]);
        let c2 = make_cl([0x88, 0x03, 0x04, 0x05]);
        let c3 = make_cl([0x88, 0x06, 0x07, 0x08]);
        let mut step = 0;
        let sel = select_cascade(
            |tx, rx, _| {
                step += 1;
                match (step, tx[0], tx[1]) {
                    (1, 0x93, 0x20) => rx[..5].copy_from_slice(&c1),
                    (2, 0x93, 0x70) => rx[..3].copy_from_slice(&s7_1),
                    (3, 0x95, 0x20) => rx[..5].copy_from_slice(&c2),
                    (4, 0x95, 0x70) => rx[..3].copy_from_slice(&s7_1),
                    (5, 0x97, 0x20) => rx[..5].copy_from_slice(&c3),
                    (6, 0x97, 0x70) => rx[..3].copy_from_slice(&s10_3),
                    _ => return Err(E::Unexpected),
                }
                Ok(())
            },
            || E::Bcc,
            || E::Crc,
            || E::Proto,
        )
        .unwrap();
        assert_eq!(
            (sel.uid_len, &sel.uid[..10]),
            (10, &[0x04, 0x01, 0x02, 0x03, 0x04, 0x05, 0x88, 0x06, 0x07, 0x08][..])
        );

        // Bad BCC rejected.
        let mut bad_bcc = u4;
        bad_bcc[4] ^= 1;
        assert_eq!(
            select_cascade(
                |_, rx, _| {
                    rx[..5].copy_from_slice(&bad_bcc);
                    Ok(())
                },
                || E::Bcc,
                || E::Crc,
                || E::Proto
            ),
            Err(E::Bcc)
        );

        // Bad SAK CRC rejected.
        let mut bad_crc = s4;
        bad_crc[2] ^= 1;
        let mut step = 0;
        assert_eq!(
            select_cascade(
                |_, rx, _| {
                    step += 1;
                    if step == 1 {
                        rx[..5].copy_from_slice(&u4);
                    } else {
                        rx[..3].copy_from_slice(&bad_crc);
                    }
                    Ok(())
                },
                || E::Bcc,
                || E::Crc,
                || E::Proto
            ),
            Err(E::Crc)
        );

        // CT without SAK_INCOMPLETE (or SAK_INCOMPLETE without CT) -> Protocol.
        for (cl, sak) in [(u7_1, s4), (u4, s7_1)] {
            let mut step = 0;
            assert_eq!(
                select_cascade(
                    |_, rx, _| {
                        step += 1;
                        if step == 1 {
                            rx[..5].copy_from_slice(&cl);
                        } else {
                            rx[..3].copy_from_slice(&sak);
                        }
                        Ok(())
                    },
                    || E::Bcc,
                    || E::Crc,
                    || E::Proto
                ),
                Err(E::Proto)
            );
        }

        // CL3 advertising incomplete -> Protocol.
        let mut step = 0;
        assert_eq!(
            select_cascade(
                |_, rx, _| {
                    step += 1;
                    if step % 2 == 1 {
                        rx[..5].copy_from_slice(&u7_1);
                    } else {
                        rx[..3].copy_from_slice(&s7_1);
                    }
                    Ok(())
                },
                || E::Bcc,
                || E::Crc,
                || E::Proto
            ),
            Err(E::Proto)
        );
    }
}
