//! NFC Forum Type 2 Tag (NTAG213/215-compatible) emulator + NDEF helpers.
//!
//! Designed for zero-friction smartphone pairing and configuration (iOS & Android):
//! - 7-byte UID with pre-encoded Manchester responses for `ATQA`, `CL1`, `SAK1`,
//!   `CL2`, `SAK2` so anti-collision meets the strict ~86 us ISO 14443-3A FDT.
//! - Supports `REQA`/`WUPA`, `SELECT CL1/CL2`, `HLTA`, `READ (0x30)`,
//!   `WRITE (0xA2)`, and `GET_VERSION (0x60)`.
//! - All tag memory accesses from non-ISR code are synchronized via
//!   `critical_section`, so an Embassy task can safely read smartphone-written
//!   NDEF data or update the exposed NDEF payload while PICC is running.

use core::cell::UnsafeCell;

use crate::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};
use crate::nfc::iso14443a::{
    append_crc_a, calc_bcc, calc_odd_parity, check_odd_parity, crc_a, encode_manchester_raw, evaluate_select,
    manchester_raw_len, SelectResult, CMD_HLTA, CMD_REQA, CMD_SELECT_CL1, CMD_SELECT_CL2, CMD_WUPA, SAK_COMPLETE_T2T,
    SAK_INCOMPLETE, UID0_CT,
};
use crate::nfc::ndef;

const CMD_GET_VERSION: u8 = 0x60;
const CMD_READ: u8 = 0x30;
const CMD_WRITE: u8 = 0xA2;

const ACK_VALUE: u8 = 0x0A;
const NAK_INVALID_ARG: u8 = 0x00;
const NAK_CRC_ERROR: u8 = 0x01;

/// Action returned by a PICC protocol handler for one received reader frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PiccResponse<'a> {
    /// Do not transmit a reply (e.g. `HLTA`, non-matching UID, or invalid frame).
    None,
    /// Encode `bits` bits from `(tx_data, tx_parity)` on the fly.
    Bits(u16),
    /// Transmit a pre-encoded Manchester half-bit buffer (`0`/`8` values, no SoF/EoF).
    PreEncoded(&'a [u8]),
}

/// Protocol state machine driven from the PICC RX interrupt (exclusive ownership).
pub trait PiccHandler {
    /// Process one decoded frame from the reader (`rx_bits` bits in `rx_data` / `rx_parity`).
    ///
    /// Write any dynamic response into `tx_data` / `tx_parity` and return [`PiccResponse`].
    /// Runs inside `TMR0_IRQHandler` under strict ISO 14443-3A FDT timing (< 80 us).
    fn on_frame<'a>(
        &'a mut self,
        rx_data: &[u8],
        rx_parity: &[u8],
        rx_bits: u16,
        tx_data: &mut [u8],
        tx_parity: &mut [u8],
    ) -> PiccResponse<'a>;

    /// Optional notification when the RF field drops or the session resets.
    fn on_reset(&mut self) {}
}

/// Shared (`Sync`) protocol handler usable concurrently by `TMR0_IRQHandler` and
/// application / Embassy tasks via interior mutability (e.g. [`Type2Tag`]).
pub trait SyncPiccHandler: Sync {
    /// Process one decoded frame from the reader inside `TMR0_IRQHandler`.
    ///
    /// # Safety
    /// Must only be called from the single non-reentrant PICC RX interrupt context
    /// (or while interrupts are disabled).
    unsafe fn on_frame_isr<'a>(
        &'a self,
        rx_data: &[u8],
        rx_parity: &[u8],
        rx_bits: u16,
        tx_data: &mut [u8],
        tx_parity: &mut [u8],
    ) -> PiccResponse<'a>;

    /// Reset protocol state (called on session start/stop with PICC IRQs disabled).
    fn on_reset_sync(&self) {}
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum T2tState {
    Idle,
    Ready1,
    Ready2,
    Active,
}

/// Default page count matching NTAG215 / WCH's `PICC_T2T` example (135 pages = 540 bytes;
/// 496 bytes of user NDEF memory in pages 4..128, `CC[2] = 0x3E`).
pub const DEFAULT_T2T_PAGES: usize = 135;

/// NFC Forum Type 2 Tag emulator with `PAGES` 4-byte pages (minimum 16, default 135).
///
/// Safe to share across `TMR0_IRQHandler` and Embassy tasks via `&'static Type2Tag`:
/// non-ISR methods synchronize access to `pages` inside a short `critical_section`,
/// while telemetry counters use lock-free atomics.
pub struct Type2Tag<const PAGES: usize = DEFAULT_T2T_PAGES> {
    state: UnsafeCell<T2tState>,
    uid_cl1: [u8; 4],
    uid_cl2: [u8; 4],
    pages: UnsafeCell<[[u8; 4]; PAGES]>,
    read_only: AtomicBool,
    writable_end_page: usize,
    ndef_area_bytes: usize,
    // Immutable pre-encoded Manchester half-bit replies for fast anti-collision
    atqa_raw: [u8; manchester_raw_len(16)],
    cl1_raw: [u8; manchester_raw_len(40)],
    sak1_raw: [u8; manchester_raw_len(24)],
    cl2_raw: [u8; manchester_raw_len(40)],
    sak2_raw: [u8; manchester_raw_len(24)],
    // Lock-free telemetry observable from main loop / Embassy tasks
    write_count: AtomicU32,
    read_count: AtomicU32,
    select_count: AtomicU32,
    last_written_page: AtomicU8,
    dirty: AtomicBool,
}

// SAFETY: Every access to `pages` and `state` — both from foreground/higher-priority
// callers and from `on_frame_isr` — happens strictly inside a `critical_section`,
// which disables all interrupts on this single-core MCU. All other fields are
// immutable or atomic.
unsafe impl<const PAGES: usize> Sync for Type2Tag<PAGES> {}

impl<const PAGES: usize> Type2Tag<PAGES> {
    /// Create a new Type 2 Tag with a 7-byte `uid`.
    ///
    /// Pages 0–3 are populated with the serial number, BCC0/BCC1, internal byte
    /// `0x48`, lock bytes, and Capability Container (`E1 10 <size> 00`).
    /// Page 4 starts with an empty NDEF TLV (`03 00 FE 00`).
    pub fn new(uid: [u8; 7]) -> Self {
        const { assert!(PAGES >= 16, "Type 2 Tag requires at least 16 pages") };

        let uid_cl1 = [UID0_CT, uid[0], uid[1], uid[2]];
        let uid_cl2 = [uid[3], uid[4], uid[5], uid[6]];
        let bcc0 = calc_bcc(&uid_cl1);
        let bcc1 = calc_bcc(&uid_cl2);

        // Reserve the last 5 pages for dynamic lock / config pages on NTAG21x-sized tags.
        let writable_end_page = if PAGES >= 45 { PAGES - 5 } else { PAGES };
        let user_bytes = (writable_end_page - 4) * 4;
        // CC[2] encodes NDEF memory size in multiples of 8 bytes. Match NXP's
        // canonical NTAG215 CC (0x3E = 496 B) for the default 135-page layout.
        let cc_size = if PAGES == 135 {
            0x3E
        } else {
            ((user_bytes / 8).min(0xfe)) as u8
        };

        let mut pages = [[0u8; 4]; PAGES];
        pages[0] = [uid[0], uid[1], uid[2], bcc0];
        pages[1] = [uid[3], uid[4], uid[5], uid[6]];
        pages[2] = [bcc1, 0x48, 0x00, 0x00];
        pages[3] = [0xE1, 0x10, cc_size, 0x00];
        pages[4] = [0x03, 0x00, 0xFE, 0x00];
        if PAGES >= 45 {
            // NTAG21x factory CFG0 (AUTH0 = 0xFF disables password protection)
            // and CFG1 (ACCESS = 0x00) at pages PAGES-4 and PAGES-3.
            pages[PAGES - 4] = [0x00, 0x00, 0x00, 0xFF];
            pages[PAGES - 3] = [0x00, 0x05, 0x00, 0x00];
        }

        let mut atqa_raw = [0u8; manchester_raw_len(16)];
        let mut cl1_raw = [0u8; manchester_raw_len(40)];
        let mut sak1_raw = [0u8; manchester_raw_len(24)];
        let mut cl2_raw = [0u8; manchester_raw_len(40)];
        let mut sak2_raw = [0u8; manchester_raw_len(24)];

        let mut buf = [0u8; 5];
        let mut par = [0u8; 5];

        // ATQA = 0x44, 0x00 (7-byte UID, bit-frame anti-collision)
        buf[0] = 0x44;
        buf[1] = 0x00;
        calc_odd_parity(&buf[..2], &mut par[..2]);
        encode_manchester_raw(&buf[..2], &par[..2], 16, &mut atqa_raw);

        // CL1 UID + BCC0
        buf[..4].copy_from_slice(&uid_cl1);
        buf[4] = bcc0;
        calc_odd_parity(&buf[..5], &mut par[..5]);
        encode_manchester_raw(&buf[..5], &par[..5], 40, &mut cl1_raw);

        // SAK1 (cascade incomplete = 0x04) + CRC-A
        buf[0] = SAK_INCOMPLETE;
        append_crc_a(&mut buf, 1);
        calc_odd_parity(&buf[..3], &mut par[..3]);
        encode_manchester_raw(&buf[..3], &par[..3], 24, &mut sak1_raw);

        // CL2 UID + BCC1
        buf[..4].copy_from_slice(&uid_cl2);
        buf[4] = bcc1;
        calc_odd_parity(&buf[..5], &mut par[..5]);
        encode_manchester_raw(&buf[..5], &par[..5], 40, &mut cl2_raw);

        // SAK2 (T2T complete = 0x00) + CRC-A
        buf[0] = SAK_COMPLETE_T2T;
        append_crc_a(&mut buf, 1);
        calc_odd_parity(&buf[..3], &mut par[..3]);
        encode_manchester_raw(&buf[..3], &par[..3], 24, &mut sak2_raw);

        let ndef_area_bytes = (usize::from(cc_size) * 8).min(user_bytes);

        Self {
            state: UnsafeCell::new(T2tState::Idle),
            uid_cl1,
            uid_cl2,
            pages: UnsafeCell::new(pages),
            read_only: AtomicBool::new(false),
            writable_end_page,
            ndef_area_bytes,
            atqa_raw,
            cl1_raw,
            sak1_raw,
            cl2_raw,
            sak2_raw,
            write_count: AtomicU32::new(0),
            read_count: AtomicU32::new(0),
            select_count: AtomicU32::new(0),
            last_written_page: AtomicU8::new(0),
            dirty: AtomicBool::new(false),
        }
    }

    /// Enable or disable write protection (`CC[3] = 0x0F` when read-only).
    pub fn set_read_only(&self, read_only: bool) {
        // Flag and Capability Container together, so they never disagree.
        critical_section::with(|_| unsafe {
            self.read_only.store(read_only, Ordering::Release);
            (*self.pages.get())[3][3] = if read_only { 0x0F } else { 0x00 };
        });
    }

    /// Read a single 4-byte page (synchronized with the PICC ISR).
    #[inline]
    pub fn page(&self, page: usize) -> Option<[u8; 4]> {
        if page >= PAGES {
            return None;
        }
        Some(critical_section::with(|_| unsafe { (*self.pages.get())[page] }))
    }

    /// Write a single 4-byte user page (`page >= 4`, synchronized with the PICC ISR).
    pub fn set_page(&self, page: usize, data: [u8; 4]) -> bool {
        if page >= 4 && page < self.writable_end_page {
            critical_section::with(|_| unsafe {
                (*self.pages.get())[page] = data;
            });
            true
        } else {
            false
        }
    }

    /// Physical user-page capacity in bytes (pages `4..writable_end_page`).
    #[inline]
    pub const fn user_capacity_bytes(&self) -> usize {
        (self.writable_end_page - 4) * 4
    }

    /// NDEF data area size advertised in `CC[2]` (`CC[2] * 8` bytes, clamped to
    /// [`Self::user_capacity_bytes`]).
    #[inline]
    pub const fn ndef_area_bytes(&self) -> usize {
        self.ndef_area_bytes
    }

    /// Write a raw NDEF message into the tag's advertised NDEF data area
    /// wrapped in a Type 2 Tag NDEF TLV (`0x03 <len> <ndef...> 0xFE`).
    ///
    /// Safe to call even while PICC is running (updates under a short critical section).
    /// Returns `false` if the TLV does not fit in [`Self::ndef_area_bytes`].
    pub fn set_ndef_message(&self, ndef: &[u8]) -> bool {
        let header_len = if ndef.len() < 0xFF { 2 } else { 4 };
        let total = header_len + ndef.len() + 1; // +1 for Terminator TLV 0xFE
        if total > self.ndef_area_bytes() {
            return false;
        }

        critical_section::with(|_| unsafe {
            let pages = &mut *self.pages.get();
            pages[4..self.writable_end_page].fill([0; 4]);

            let mut offset = 0usize;
            let mut write_byte = |b: u8| {
                let page = 4 + (offset / 4);
                let lane = offset % 4;
                pages[page][lane] = b;
                offset += 1;
            };

            write_byte(0x03);
            if ndef.len() < 0xFF {
                write_byte(ndef.len() as u8);
            } else {
                write_byte(0xFF);
                write_byte((ndef.len() >> 8) as u8);
                write_byte((ndef.len() & 0xFF) as u8);
            }
            for &b in ndef {
                write_byte(b);
            }
            write_byte(0xFE);
        });
        true
    }

    /// Extract the current NDEF message payload from the advertised NDEF data
    /// area (pages `4..`, bounded by [`Self::ndef_area_bytes`]).
    ///
    /// Safe to call while PICC is running (copies under a short critical section).
    pub fn read_ndef_message(&self, out: &mut [u8]) -> Option<usize> {
        let cap = self.ndef_area_bytes();
        critical_section::with(|_| unsafe {
            let pages = &*self.pages.get();
            let read_byte = |idx: usize| -> u8 { pages[4 + (idx / 4)][idx % 4] };

            let mut pos = 0usize;
            while pos < cap {
                let tag = read_byte(pos);
                pos += 1;
                match tag {
                    0x00 => continue,
                    0xFE => return None,
                    _ => {
                        if pos >= cap {
                            return None;
                        }
                        let len = match read_byte(pos) {
                            0xFF => {
                                if pos + 2 >= cap {
                                    return None;
                                }
                                let l = ((read_byte(pos + 1) as usize) << 8) | (read_byte(pos + 2) as usize);
                                pos += 3;
                                l
                            }
                            short => {
                                pos += 1;
                                short as usize
                            }
                        };
                        if pos + len > cap {
                            return None;
                        }
                        if tag == 0x03 {
                            if len > out.len() {
                                return None;
                            }
                            for (i, dst) in out[..len].iter_mut().enumerate() {
                                *dst = read_byte(pos + i);
                            }
                            return Some(len);
                        }
                        pos += len;
                    }
                }
            }
            None
        })
    }

    /// Copy the current NDEF message into `buf` and iterate over its records.
    ///
    /// ```ignore
    /// let mut buf = [0u8; 128];
    /// if let Some(records) = tag.read_ndef(&mut buf) {
    ///     for record in records.flatten() {
    ///         if let ndef::RecordKind::Text { lang, text } = record.kind() { /* ... */ }
    ///     }
    /// }
    /// ```
    pub fn read_ndef<'b>(&self, buf: &'b mut [u8]) -> Option<ndef::Records<'b>> {
        let len = self.read_ndef_message(buf)?;
        Some(ndef::records(&buf[..len]))
    }

    /// Number of successful `WRITE` commands received from a reader/smartphone.
    #[inline]
    pub fn write_count(&self) -> u32 {
        self.write_count.load(Ordering::Relaxed)
    }

    /// Number of successful `READ` commands served.
    #[inline]
    pub fn read_count(&self) -> u32 {
        self.read_count.load(Ordering::Relaxed)
    }

    /// Number of full tag selections (`SELECT CL2` -> `ACTIVE`).
    #[inline]
    pub fn select_count(&self) -> u32 {
        self.select_count.load(Ordering::Relaxed)
    }

    /// Page number of the most recent smartphone write.
    #[inline]
    pub fn last_written_page(&self) -> u8 {
        self.last_written_page.load(Ordering::Relaxed)
    }

    /// Returns `true` once after one or more smartphone writes occurred, clearing
    /// the flag atomically.
    #[inline]
    pub fn take_dirty(&self) -> bool {
        self.dirty.swap(false, Ordering::AcqRel)
    }

    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    #[inline]
    fn nak_reply(tx_data: &mut [u8], code: u8) -> PiccResponse<'static> {
        if let Some(first) = tx_data.first_mut() {
            *first = code;
            PiccResponse::Bits(4)
        } else {
            PiccResponse::None
        }
    }

    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    fn handle_frame_inner<'a>(
        &'a self,
        rx_data: &[u8],
        rx_parity: &[u8],
        rx_bits: u16,
        tx_data: &mut [u8],
        tx_parity: &mut [u8],
    ) -> PiccResponse<'a> {
        if rx_data.is_empty() {
            return PiccResponse::None;
        }

        // SAFETY: Every access to `self.state` and `self.pages` happens inside
        // this critical section so no higher-priority ISR can observe or alias
        // the mutable references. Returned `PreEncoded` slices borrow only
        // immutable fields of `self`.
        critical_section::with(|_| unsafe {
            let state = &mut *self.state.get();
            let pages = &mut *self.pages.get();

            // 7-bit short frames: both REQA and WUPA wake the tag from any state.
            //
            // Unlike a passive tag that loses power when the reader drops its
            // RF field, the CH585 is externally powered and its NFC front-end
            // does not raise a field-loss interrupt (WCH's `PICC_T2T` example
            // has no sticky HALT state either). Returning to `Idle` on `HLTA`
            // ensures a subsequent phone session polling with `REQA` after
            // field cycling is answered.
            if rx_bits == 7 {
                if rx_data[0] == CMD_REQA || rx_data[0] == CMD_WUPA {
                    *state = T2tState::Ready1;
                    return PiccResponse::PreEncoded(&self.atqa_raw);
                }
                return PiccResponse::None;
            }

            // Standard frames carry 9 bits per byte (8 data + 1 odd parity).
            let parity_ok = if rx_bits >= 9 && rx_bits.is_multiple_of(9) {
                let nbytes = (rx_bits / 9) as usize;
                rx_data.len() >= nbytes
                    && rx_parity.len() >= nbytes
                    && check_odd_parity(&rx_data[..nbytes], &rx_parity[..nbytes])
            } else {
                false
            };

            match *state {
                T2tState::Idle => PiccResponse::None,

                T2tState::Ready1 => {
                    if parity_ok && rx_data[0] == CMD_SELECT_CL1 {
                        match evaluate_select(rx_data, rx_bits, &self.uid_cl1) {
                            SelectResult::SendUid => PiccResponse::PreEncoded(&self.cl1_raw),
                            SelectResult::Selected => {
                                *state = T2tState::Ready2;
                                PiccResponse::PreEncoded(&self.sak1_raw)
                            }
                            SelectResult::Ignore => {
                                *state = T2tState::Idle;
                                PiccResponse::None
                            }
                        }
                    } else {
                        *state = T2tState::Idle;
                        PiccResponse::None
                    }
                }

                T2tState::Ready2 => {
                    if parity_ok && rx_data[0] == CMD_SELECT_CL2 {
                        match evaluate_select(rx_data, rx_bits, &self.uid_cl2) {
                            SelectResult::SendUid => PiccResponse::PreEncoded(&self.cl2_raw),
                            SelectResult::Selected => {
                                *state = T2tState::Active;
                                self.select_count.fetch_add(1, Ordering::Relaxed);
                                PiccResponse::PreEncoded(&self.sak2_raw)
                            }
                            SelectResult::Ignore => {
                                *state = T2tState::Idle;
                                PiccResponse::None
                            }
                        }
                    } else {
                        *state = T2tState::Idle;
                        PiccResponse::None
                    }
                }

                T2tState::Active => match rx_data[0] {
                    CMD_READ => {
                        if !parity_ok || rx_bits != 36 || rx_data.len() < 4 || crc_a(&rx_data[..4]) != 0 {
                            return Self::nak_reply(tx_data, NAK_CRC_ERROR);
                        }
                        let start = rx_data[1] as usize;
                        if start >= PAGES || tx_data.len() < 18 || tx_parity.len() < 18 {
                            return Self::nak_reply(tx_data, NAK_INVALID_ARG);
                        }
                        let mut p = start;
                        let mut i = 0;
                        while i < 4 {
                            let base = i * 4;
                            let bytes = pages[p];
                            tx_data[base] = bytes[0];
                            tx_data[base + 1] = bytes[1];
                            tx_data[base + 2] = bytes[2];
                            tx_data[base + 3] = bytes[3];
                            p += 1;
                            if p == PAGES {
                                p = 0;
                            }
                            i += 1;
                        }
                        append_crc_a(tx_data, 16);
                        calc_odd_parity(&tx_data[..18], &mut tx_parity[..18]);
                        self.read_count.fetch_add(1, Ordering::Relaxed);
                        PiccResponse::Bits(18 * 8)
                    }

                    CMD_WRITE => {
                        if !parity_ok || rx_bits != 72 || rx_data.len() < 8 || crc_a(&rx_data[..8]) != 0 {
                            return Self::nak_reply(tx_data, NAK_CRC_ERROR);
                        }
                        let page = rx_data[1] as usize;
                        if !self.read_only.load(Ordering::Acquire) && page >= 4 && page < self.writable_end_page {
                            pages[page] = [rx_data[2], rx_data[3], rx_data[4], rx_data[5]];
                            self.last_written_page.store(page as u8, Ordering::Relaxed);
                            self.write_count.fetch_add(1, Ordering::Relaxed);
                            self.dirty.store(true, Ordering::Release);
                            Self::nak_reply(tx_data, ACK_VALUE)
                        } else {
                            Self::nak_reply(tx_data, NAK_INVALID_ARG)
                        }
                    }

                    CMD_GET_VERSION => {
                        // Standard NTAG21x 8-byte GET_VERSION reply (probed by iOS/Android).
                        if !parity_ok || rx_bits != 27 || rx_data.len() < 3 || crc_a(&rx_data[..3]) != 0 {
                            return Self::nak_reply(tx_data, NAK_CRC_ERROR);
                        }
                        if tx_data.len() < 10 || tx_parity.len() < 10 {
                            return PiccResponse::None;
                        }
                        let storage_size_code = if PAGES >= 231 {
                            0x13 // NTAG216
                        } else if PAGES >= 135 {
                            0x11 // NTAG215
                        } else {
                            0x0F // NTAG213
                        };
                        tx_data[0] = 0x00; // fixed header
                        tx_data[1] = 0x04; // vendor ID
                        tx_data[2] = 0x04; // product type: NTAG
                        tx_data[3] = 0x02; // product subtype: 50 pF
                        tx_data[4] = 0x01; // major version
                        tx_data[5] = 0x00; // minor version
                        tx_data[6] = storage_size_code;
                        tx_data[7] = 0x03; // ISO/IEC 14443-3
                        append_crc_a(tx_data, 8);
                        calc_odd_parity(&tx_data[..10], &mut tx_parity[..10]);
                        PiccResponse::Bits(10 * 8)
                    }

                    CMD_HLTA => {
                        if parity_ok
                            && rx_bits == 36
                            && rx_data.len() >= 4
                            && rx_data[1] == 0x00
                            && crc_a(&rx_data[..4]) == 0
                        {
                            *state = T2tState::Idle;
                        }
                        PiccResponse::None
                    }

                    _ => {
                        if parity_ok {
                            *state = T2tState::Idle;
                        }
                        PiccResponse::None
                    }
                },
            }
        })
    }
}

impl<const PAGES: usize> SyncPiccHandler for Type2Tag<PAGES> {
    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    unsafe fn on_frame_isr<'a>(
        &'a self,
        rx_data: &[u8],
        rx_parity: &[u8],
        rx_bits: u16,
        tx_data: &mut [u8],
        tx_parity: &mut [u8],
    ) -> PiccResponse<'a> {
        self.handle_frame_inner(rx_data, rx_parity, rx_bits, tx_data, tx_parity)
    }

    fn on_reset_sync(&self) {
        critical_section::with(|_| unsafe {
            *self.state.get() = T2tState::Idle;
        });
    }
}

impl<const PAGES: usize> PiccHandler for Type2Tag<PAGES> {
    #[cfg_attr(all(target_arch = "riscv32", feature = "highcode"), link_section = ".highcode")]
    fn on_frame<'a>(
        &'a mut self,
        rx_data: &[u8],
        rx_parity: &[u8],
        rx_bits: u16,
        tx_data: &mut [u8],
        tx_parity: &mut [u8],
    ) -> PiccResponse<'a> {
        self.handle_frame_inner(rx_data, rx_parity, rx_bits, tx_data, tx_parity)
    }

    fn on_reset(&mut self) {
        *self.state.get_mut() = T2tState::Idle;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const UID: [u8; 7] = [0x04, 0xAE, 0x38, 0xE2, 0xB5, 0x4C, 0x80];

    /// Feed one reader frame with valid odd parity and return (response, tx_data, tx_parity).
    fn frame(tag: &mut Type2Tag, rx: &[u8], rx_bits: u16) -> (Resp, [u8; 32], [u8; 32]) {
        let mut parity = [0u8; 32];
        calc_odd_parity(rx, &mut parity[..rx.len()]);
        frame_with_parity(tag, rx, &parity[..rx.len()], rx_bits)
    }

    fn frame_with_parity(tag: &mut Type2Tag, rx: &[u8], rx_parity: &[u8], rx_bits: u16) -> (Resp, [u8; 32], [u8; 32]) {
        let mut tx = [0u8; 32];
        let mut par = [0u8; 32];
        let resp = match tag.on_frame(rx, rx_parity, rx_bits, &mut tx, &mut par) {
            PiccResponse::None => Resp::None,
            PiccResponse::Bits(b) => Resp::Bits(b),
            PiccResponse::PreEncoded(raw) => Resp::Raw(raw.len()),
        };
        (resp, tx, par)
    }

    #[derive(Debug, PartialEq)]
    enum Resp {
        None,
        Bits(u16),
        Raw(usize),
    }

    fn with_crc<const N: usize>(head: &[u8]) -> [u8; N] {
        let mut out = [0u8; N];
        out[..head.len()].copy_from_slice(head);
        append_crc_a(&mut out, head.len());
        out
    }

    fn bits(bytes: usize) -> u16 {
        (bytes * 9) as u16
    }

    /// Run REQA, CL1 and CL2 anticollision/select so the tag is ACTIVE.
    fn activate(tag: &mut Type2Tag) {
        let before = tag.select_count();
        assert_eq!(frame(tag, &[CMD_REQA], 7).0, Resp::Raw(manchester_raw_len(16)));
        assert_eq!(
            frame(tag, &[CMD_SELECT_CL1, 0x20], 18).0,
            Resp::Raw(manchester_raw_len(40))
        );
        let bcc0 = calc_bcc(&[0x88, UID[0], UID[1], UID[2]]);
        let sel1: [u8; 9] = with_crc(&[CMD_SELECT_CL1, 0x70, 0x88, UID[0], UID[1], UID[2], bcc0]);
        assert_eq!(frame(tag, &sel1, 81).0, Resp::Raw(manchester_raw_len(24)));
        assert_eq!(
            frame(tag, &[CMD_SELECT_CL2, 0x20], 18).0,
            Resp::Raw(manchester_raw_len(40))
        );
        let bcc1 = calc_bcc(&[UID[3], UID[4], UID[5], UID[6]]);
        let sel2: [u8; 9] = with_crc(&[CMD_SELECT_CL2, 0x70, UID[3], UID[4], UID[5], UID[6], bcc1]);
        assert_eq!(frame(tag, &sel2, 81).0, Resp::Raw(manchester_raw_len(24)));
        assert_eq!(tag.select_count(), before + 1);
    }

    #[test]
    fn factory_layout_matches_ntag215() {
        let tag = Type2Tag::<135>::new(UID);
        assert_eq!(tag.page(0), Some([0x04, 0xAE, 0x38, 0x88 ^ 0x04 ^ 0xAE ^ 0x38]));
        assert_eq!(tag.page(1), Some([0xE2, 0xB5, 0x4C, 0x80]));
        assert_eq!(tag.page(2).unwrap()[0], 0xE2 ^ 0xB5 ^ 0x4C ^ 0x80);
        assert_eq!(tag.page(3), Some([0xE1, 0x10, 0x3E, 0x00]));
        // CFG0 (page 0x83): AUTH0 = 0xFF disables password protection.
        assert_eq!(tag.page(0x83), Some([0x00, 0x00, 0x00, 0xFF]));
        // CFG1 (page 0x84).
        assert_eq!(tag.page(0x84), Some([0x00, 0x05, 0x00, 0x00]));
        assert_eq!(tag.user_capacity_bytes(), 504); // pages 4..=0x81; CC advertises 496 B of NDEF area
    }

    #[test]
    fn anticollision_rejects_wrong_uid_and_unselected_commands() {
        let mut tag = Type2Tag::<135>::new(UID);
        // Not woken up: READ is ignored.
        let read: [u8; 4] = with_crc(&[CMD_READ, 0x04]);
        assert_eq!(frame(&mut tag, &read, bits(4)).0, Resp::None);

        assert_eq!(frame(&mut tag, &[CMD_WUPA], 7).0, Resp::Raw(manchester_raw_len(16)));
        let wrong: [u8; 9] = with_crc(&[CMD_SELECT_CL1, 0x70, 0x88, 0x00, 0x00, 0x00, 0x88]);
        assert_eq!(frame(&mut tag, &wrong, 81).0, Resp::None);
        // Back to IDLE: CL1 anticollision no longer answered.
        assert_eq!(frame(&mut tag, &[CMD_SELECT_CL1, 0x20], 18).0, Resp::None);
    }

    #[test]
    fn read_returns_four_pages_with_crc_and_parity() {
        let mut tag = Type2Tag::<135>::new(UID);
        activate(&mut tag);
        let read: [u8; 4] = with_crc(&[CMD_READ, 0x03]);
        let (resp, tx, par) = frame(&mut tag, &read, bits(4));
        assert_eq!(resp, Resp::Bits(18 * 8));
        assert_eq!(&tx[..4], &[0xE1, 0x10, 0x3E, 0x00]);
        assert_eq!(&tx[4..8], &[0x03, 0x00, 0xFE, 0x00]);
        assert_eq!(crc_a(&tx[..18]), 0);
        for i in 0..18 {
            assert_eq!(par[i], crate::nfc::iso14443a::odd_parity(tx[i]));
        }
        assert_eq!(tag.read_count(), 1);

        // READ wraps around the end of memory like NTAG21x.
        let wrap: [u8; 4] = with_crc(&[CMD_READ, 134]);
        let (_, tx, _) = frame(&mut tag, &wrap, bits(4));
        assert_eq!(&tx[4..8], &[0x04, 0xAE, 0x38, 0x88 ^ 0x04 ^ 0xAE ^ 0x38]);

        // Bad CRC → NAK (4-bit reply).
        let (resp, tx, _) = frame(&mut tag, &[CMD_READ, 0x03, 0x00, 0x00], bits(4));
        assert_eq!(resp, Resp::Bits(4));
        assert_eq!(tx[0], NAK_CRC_ERROR);
        // Out-of-range page → NAK.
        let oob: [u8; 4] = with_crc(&[CMD_READ, 200]);
        let (resp, tx, _) = frame(&mut tag, &oob, bits(4));
        assert_eq!((resp, tx[0]), (Resp::Bits(4), NAK_INVALID_ARG));
    }

    #[test]
    fn get_version_reports_ntag215() {
        let mut tag = Type2Tag::<135>::new(UID);
        activate(&mut tag);
        let gv: [u8; 3] = with_crc(&[CMD_GET_VERSION]);
        let (resp, tx, _) = frame(&mut tag, &gv, bits(3));
        assert_eq!(resp, Resp::Bits(80));
        assert_eq!(&tx[..8], &[0x00, 0x04, 0x04, 0x02, 0x01, 0x00, 0x11, 0x03]);
        assert_eq!(crc_a(&tx[..10]), 0);
    }

    #[test]
    fn write_then_read_ndef_round_trip() {
        let mut tag = Type2Tag::<135>::new(UID);
        activate(&mut tag);

        // NDEF TLV as NFC Tools on iOS wrote it: 03 0d <13-byte text record> fe.
        let tlv: [u8; 16] = [
            0x03, 0x0d, 0xd1, 0x01, 0x09, 0x54, 0x02, 0x65, 0x6e, 0x74, 0x65, 0x73, 0x74, 0x3d, 0x31, 0xfe,
        ];
        for (i, chunk) in tlv.chunks(4).enumerate() {
            let page = 4 + i as u8;
            let cmd: [u8; 8] = with_crc(&[CMD_WRITE, page, chunk[0], chunk[1], chunk[2], chunk[3]]);
            let (resp, tx, _) = frame(&mut tag, &cmd, bits(8));
            assert_eq!((resp, tx[0]), (Resp::Bits(4), ACK_VALUE));
        }
        assert_eq!(tag.write_count(), 4);
        assert_eq!(tag.last_written_page(), 7);
        assert!(tag.take_dirty());
        assert!(!tag.take_dirty());

        let mut buf = [0u8; 64];
        let mut records = tag.read_ndef(&mut buf).unwrap();
        let record = records.next().unwrap().unwrap();
        assert_eq!(
            record.kind(),
            ndef::RecordKind::Text {
                lang: "en",
                text: "test=1"
            }
        );
        assert!(records.next().is_none());

        // Writes to the UID/CC pages and to the config area are refused.
        for page in [0u8, 3, 130, 0x83] {
            let cmd: [u8; 8] = with_crc(&[CMD_WRITE, page, 1, 2, 3, 4]);
            let (_, tx, _) = frame(&mut tag, &cmd, bits(8));
            assert_eq!(tx[0], NAK_INVALID_ARG, "page {}", page);
        }
        // Read-only tags refuse user writes and advertise CC[3] = 0x0F.
        tag.set_read_only(true);
        let cmd: [u8; 8] = with_crc(&[CMD_WRITE, 4, 0, 0, 0, 0]);
        assert_eq!(frame(&mut tag, &cmd, bits(8)).1[0], NAK_INVALID_ARG);
        assert_eq!(tag.page(3).unwrap()[3], 0x0F);
    }

    #[test]
    fn hlta_returns_to_idle_and_allows_next_reqa_session() {
        let mut tag = Type2Tag::<135>::new(UID);
        activate(&mut tag);
        // HLTA with bad CRC must not leave Active.
        assert_eq!(frame(&mut tag, &[CMD_HLTA, 0x00, 0x00, 0x00], bits(4)).0, Resp::None);
        let read: [u8; 4] = with_crc(&[CMD_READ, 0x04]);
        assert_eq!(frame(&mut tag, &read, bits(4)).0, Resp::Bits(18 * 8));

        // Valid HLTA returns to Idle: ignores READ until woken by REQA or WUPA.
        let hlta: [u8; 4] = with_crc(&[CMD_HLTA, 0x00]);
        assert_eq!(frame(&mut tag, &hlta, bits(4)).0, Resp::None);
        assert_eq!(frame(&mut tag, &read, bits(4)).0, Resp::None);
        // Externally powered CH585 has no field-off POR interrupt, so REQA wakes
        // the tag cleanly for the next phone session (matching WCH PICC_T2T).
        assert_eq!(frame(&mut tag, &[CMD_REQA], 7).0, Resp::Raw(manchester_raw_len(16)));
        assert_eq!(frame(&mut tag, &[CMD_WUPA], 7).0, Resp::Raw(manchester_raw_len(16)));
    }

    #[test]
    fn iphone_multi_session_read_then_write_then_read() {
        // Replays the real iOS NFC Tools flow across three back-to-back taps
        // with NO reset between sessions:
        //   1. Tap 1 (Read): REQA -> SELECT -> GET_VERSION -> READ -> HLTA
        //   2. Tap 2 (Write "test=1"): REQA -> SELECT -> WRITE*5 -> HLTA
        //   3. Tap 3 (Readback): REQA -> SELECT -> READ -> verify "test=1"
        let mut tag = Type2Tag::<135>::new(UID);
        let mut init_ndef = [0u8; 64];
        let n = ndef::build_uri(ndef::uri_prefix::HTTPS, "ch585.local/pair", &mut init_ndef).unwrap();
        assert!(tag.set_ndef_message(&init_ndef[..n]));

        // Session 1: iPhone reads initial URI and ends with HLTA.
        activate(&mut tag);
        let gv: [u8; 3] = with_crc(&[CMD_GET_VERSION]);
        assert_eq!(frame(&mut tag, &gv, bits(3)).0, Resp::Bits(80));
        let rd3: [u8; 4] = with_crc(&[CMD_READ, 0x03]);
        let (resp, tx, _) = frame(&mut tag, &rd3, bits(4));
        assert_eq!(resp, Resp::Bits(18 * 8));
        assert_eq!(&tx[..4], &[0xE1, 0x10, 0x3E, 0x00]);
        let hlta: [u8; 4] = with_crc(&[CMD_HLTA, 0x00]);
        assert_eq!(frame(&mut tag, &hlta, bits(4)).0, Resp::None);

        // Session 2: iPhone starts write session with REQA (NO on_reset called!).
        activate(&mut tag);
        let tlv: [u8; 16] = [
            0x03, 0x0d, 0xd1, 0x01, 0x09, 0x54, 0x02, 0x65, 0x6e, 0x74, 0x65, 0x73, 0x74, 0x3d, 0x31, 0xfe,
        ];
        for (i, chunk) in tlv.chunks(4).enumerate() {
            let page = 4 + i as u8;
            let cmd: [u8; 8] = with_crc(&[CMD_WRITE, page, chunk[0], chunk[1], chunk[2], chunk[3]]);
            let (resp, tx, _) = frame(&mut tag, &cmd, bits(8));
            assert_eq!((resp, tx[0]), (Resp::Bits(4), ACK_VALUE));
        }
        assert_eq!(frame(&mut tag, &hlta, bits(4)).0, Resp::None);

        // Session 3: iPhone reads back the written NDEF message.
        activate(&mut tag);
        let rd4: [u8; 4] = with_crc(&[CMD_READ, 0x04]);
        let (resp, tx, _) = frame(&mut tag, &rd4, bits(4));
        assert_eq!(resp, Resp::Bits(18 * 8));
        assert_eq!(&tx[..16], &tlv);
        let mut buf = [0u8; 64];
        let rec = tag.read_ndef(&mut buf).unwrap().next().unwrap().unwrap();
        assert_eq!(
            rec.kind(),
            ndef::RecordKind::Text {
                lang: "en",
                text: "test=1"
            }
        );
        assert_eq!(tag.select_count(), 3);
    }

    #[test]
    fn t2t_variants_sync_handler_and_tlv_edge_cases() {
        // NTAG213 (45 pages) and NTAG216 (231 pages) GET_VERSION & CC sizes.
        let mut t213 = Type2Tag::<45>::new(UID);
        let mut t216 = Type2Tag::<231>::new(UID);
        assert_eq!(t213.page(3).unwrap()[2], 0x12); // 144 B
        assert_eq!(t213.page(45), None);
        assert!(t213.set_page(4, [0x01, 0x02, 0x03, 0x04]));
        assert_eq!(t213.page(4), Some([0x01, 0x02, 0x03, 0x04]));
        assert!(!t213.set_page(3, [0; 4]));
        assert!(!t213.set_page(40, [0; 4]));

        let mut tx = [0u8; 32];
        let mut par = [0u8; 32];
        let mut p_in = [0u8; 16];
        let gv: [u8; 3] = with_crc(&[CMD_GET_VERSION]);
        calc_odd_parity(&gv, &mut p_in[..3]);

        // Exercise SyncPiccHandler::on_frame_isr + on_reset_sync on NTAG213 and NTAG216.
        for (tag_ref, expected_code) in [
            (&t213 as &dyn SyncPiccHandler, 0x0Fu8),
            (&t216 as &dyn SyncPiccHandler, 0x13u8),
        ] {
            let bcc0 = calc_bcc(&[0x88, UID[0], UID[1], UID[2]]);
            let sel1: [u8; 9] = with_crc(&[CMD_SELECT_CL1, 0x70, 0x88, UID[0], UID[1], UID[2], bcc0]);
            let bcc1 = calc_bcc(&[UID[3], UID[4], UID[5], UID[6]]);
            let sel2: [u8; 9] = with_crc(&[CMD_SELECT_CL2, 0x70, UID[3], UID[4], UID[5], UID[6], bcc1]);
            let mut sp = [0u8; 9];
            unsafe {
                assert!(matches!(
                    tag_ref.on_frame_isr(&[CMD_REQA], &[0], 7, &mut tx, &mut par),
                    PiccResponse::PreEncoded(_)
                ));
                calc_odd_parity(&sel1, &mut sp);
                assert!(matches!(
                    tag_ref.on_frame_isr(&sel1, &sp, 81, &mut tx, &mut par),
                    PiccResponse::PreEncoded(_)
                ));
                calc_odd_parity(&sel2, &mut sp);
                assert!(matches!(
                    tag_ref.on_frame_isr(&sel2, &sp, 81, &mut tx, &mut par),
                    PiccResponse::PreEncoded(_)
                ));
                assert_eq!(
                    tag_ref.on_frame_isr(&gv, &p_in[..3], 27, &mut tx, &mut par),
                    PiccResponse::Bits(80)
                );
                assert_eq!(tx[6], expected_code);
                tag_ref.on_reset_sync();
                assert_eq!(
                    tag_ref.on_frame_isr(&gv, &p_in[..3], 27, &mut tx, &mut par),
                    PiccResponse::None
                );
            }
        }

        // Empty tx_data guard on NAK and GET_VERSION, empty rx_data, unknown commands.
        let mut tag = Type2Tag::<135>::new(UID);
        assert_eq!(tag.on_frame(&[], &[], 0, &mut [], &mut []), PiccResponse::None);
        // Unexpected command in Ready1 / Ready2 resets to Idle.
        assert_eq!(frame(&mut tag, &[CMD_REQA], 7).0, Resp::Raw(manchester_raw_len(16)));
        assert_eq!(frame(&mut tag, &[CMD_READ, 0x04, 0, 0], bits(4)).0, Resp::None);
        // Ready2 unexpected command & wrong UID.
        assert_eq!(frame(&mut tag, &[CMD_REQA], 7).0, Resp::Raw(manchester_raw_len(16)));
        let bcc0 = calc_bcc(&[0x88, UID[0], UID[1], UID[2]]);
        let sel1: [u8; 9] = with_crc(&[CMD_SELECT_CL1, 0x70, 0x88, UID[0], UID[1], UID[2], bcc0]);
        assert_eq!(frame(&mut tag, &sel1, 81).0, Resp::Raw(manchester_raw_len(24)));
        assert_eq!(frame(&mut tag, &[CMD_READ, 0x04, 0, 0], bits(4)).0, Resp::None);
        assert_eq!(frame(&mut tag, &[CMD_REQA], 7).0, Resp::Raw(manchester_raw_len(16)));
        assert_eq!(frame(&mut tag, &sel1, 81).0, Resp::Raw(manchester_raw_len(24)));
        let wrong2: [u8; 9] = with_crc(&[CMD_SELECT_CL2, 0x70, 0, 0, 0, 0, 0]);
        assert_eq!(frame(&mut tag, &wrong2, 81).0, Resp::None);

        // In Active: empty tx_data on NAK returns None instead of panicking;
        // short tx_data on GET_VERSION returns None; bad CRC on GET_VERSION returns NAK;
        // unknown command returns to Idle.
        activate(&mut tag);
        let bad_read = [CMD_READ, 0x04, 0, 0];
        let mut rp = [0u8; 4];
        calc_odd_parity(&bad_read, &mut rp);
        assert_eq!(
            tag.on_frame(&bad_read, &rp, bits(4), &mut [], &mut []),
            PiccResponse::None
        );
        assert_eq!(
            tag.on_frame(&gv, &p_in[..3], 27, &mut [0; 4], &mut [0; 4]),
            PiccResponse::None
        );
        assert_eq!(frame(&mut tag, &[CMD_GET_VERSION, 0, 0], bits(3)).1[0], NAK_CRC_ERROR);
        assert_eq!(frame(&mut tag, &[0x3A, 0x04, 0x08, 0x00], bits(4)).0, Resp::None);
        assert_eq!(frame(&mut tag, &gv, 27).0, Resp::None); // back in Idle

        // TLV edge cases: NULL TLV (0x00) + Lock Control TLV (0x01) skipped before NDEF,
        // long 3-byte NDEF TLV (0xFF hi lo), Terminator-only (0xFE), and short output buf.
        let tag = Type2Tag::<135>::new(UID);
        let long_msg = [0xABu8; 260];
        assert!(tag.set_ndef_message(&long_msg));
        assert_eq!(tag.read_ndef_message(&mut [0u8; 16]), None); // out too small
        let mut out = [0u8; 300];
        assert_eq!(tag.read_ndef_message(&mut out), Some(260));
        assert_eq!(&out[..260], &long_msg);

        // NULL + Lock Control TLV (01 03 a0 0c 34) + NDEF TLV (03 03 d0 00 00) + FE.
        assert!(tag.set_page(4, [0x00, 0x01, 0x03, 0xA0]));
        assert!(tag.set_page(5, [0x0C, 0x34, 0x03, 0x03]));
        assert!(tag.set_page(6, [0xD0, 0x00, 0x00, 0xFE]));
        assert_eq!(tag.read_ndef_message(&mut out), Some(3));
        assert_eq!(&out[..3], &[0xD0, 0x00, 0x00]);

        // Terminator only -> None.
        assert!(tag.set_page(4, [0xFE, 0x00, 0x00, 0x00]));
        assert_eq!(tag.read_ndef_message(&mut out), None);

        let _ = (&mut t213, &mut t216);
    }

    #[test]
    fn bad_parity_write_is_rejected() {
        let mut tag = Type2Tag::<135>::new(UID);
        activate(&mut tag);
        let before = tag.page(4).unwrap();
        let cmd: [u8; 8] = with_crc(&[CMD_WRITE, 4, 0xDE, 0xAD, 0xBE, 0xEF]);
        let mut parity = [0u8; 8];
        calc_odd_parity(&cmd, &mut parity);
        parity[3] ^= 1; // Corrupt parity of one byte while CRC remains valid.
        let (resp, tx, _) = frame_with_parity(&mut tag, &cmd, &parity, bits(8));
        assert_eq!((resp, tx[0]), (Resp::Bits(4), NAK_CRC_ERROR));
        assert_eq!(tag.page(4).unwrap(), before);
        assert_eq!(tag.write_count(), 0);
    }

    #[test]
    fn set_ndef_message_and_builders() {
        let tag = Type2Tag::<135>::new(UID);
        let mut msg = [0u8; 64];
        let n = ndef::build_uri(ndef::uri_prefix::HTTPS, "ch585.local/pair", &mut msg).unwrap();
        assert!(tag.set_ndef_message(&msg[..n]));
        assert_eq!(tag.page(4), Some([0x03, n as u8, 0xd1, 0x01]));
        let mut buf = [0u8; 64];
        let rec = tag.read_ndef(&mut buf).unwrap().next().unwrap().unwrap();
        assert_eq!(
            rec.kind(),
            ndef::RecordKind::Uri {
                prefix: ndef::uri_prefix::HTTPS,
                rest: "ch585.local/pair"
            }
        );

        let n = ndef::build_text("en", "test=1", &mut msg).unwrap();
        assert_eq!(
            &msg[..n],
            &[0xd1, 0x01, 0x09, 0x54, 0x02, 0x65, 0x6e, 0x74, 0x65, 0x73, 0x74, 0x3d, 0x31]
        );
        let n = ndef::build_mime("a/b", &[9, 9], &mut msg).unwrap();
        assert_eq!(&msg[..n], &[0xd2, 0x03, 0x02, b'a', b'/', b'b', 9, 9]);

        // CC[2] = 0x3E advertises 496 bytes of NDEF area:
        // 4-byte long TLV header + 491-byte message + 1-byte terminator = 496 B fits,
        // while 492 bytes (497 B total) must be rejected.
        assert_eq!(tag.ndef_area_bytes(), 496);
        assert!(!tag.set_ndef_message(&[0u8; 492]));
        assert!(tag.set_ndef_message(&[0u8; 491]));
    }
}
