//! NFC-A reader (PCD) example: scan ISO/IEC 14443-A cards and dump Type 2 Tags.
//!
//! ```console
//! cargo run --release --bin nfc_pcd_reader --features highcode
//! ```
//!
//! Every 500 ms the reader turns the 13.56 MHz field on, wakes any card with
//! `WUPA`, selects it (4/7/10-byte UID) and prints `ATQA`, UID and `SAK`. For a
//! Type 2 Tag (`SAK = 0x00`, e.g. NTAG21x) it reads the capability container,
//! walks the NDEF TLV and prints each NDEF record. For an ISO/IEC 14443-4 card
//! (`SAK` bit 5) it sends `RATS`, prints the `ATS`, reads a Type 4 Tag's NDEF
//! message or, for payment cards, lists the applications of the contactless
//! payment directory (AIDs and labels only); for transport cards it reports
//! whether a Calypso application answers `SELECT` (serial number masked),
//! then deselects. Finally it halts
//! the card and turns the field off. Idle cycles print the receiver noise and the antenna
//! low-level detector so the analog front-end can be checked without a card.
//!
//! The `NFC` interrupt drains the 8-word receive FIFO while an answer comes
//! in, so build with `highcode` (handler in SRAM).

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use ch5xx_hal::nfc::iso14443_4::sw;
use ch5xx_hal::nfc::ndef::{self, RecordKind};
use ch5xx_hal::nfc::pcd::{self, Card, IsoDep, Pcd};
use ch5xx_hal::nfc::t4t;
use ch5xx_hal::rcc;
use defmt::{info, warn};
use defmt_rtt as _;
use embassy_time::{Duration, Timer};
use panic_halt as _;
use qingke_rt::entry;

hal::bind_interrupts!(struct Irqs {
    NFC => pcd::InterruptHandler;
});

/// Largest Type 4 Tag NDEF message read back.
const NDEF_MAX: usize = 256;
/// Largest Type 2 Tag data area scanned: an NTAG216's, 872 bytes (CC size byte `0x6D`).
const T2T_AREA_MAX: usize = 872;
// READ takes a one-byte page number: the last read must start below page 256.
const _: () = assert!(4 + (T2T_AREA_MAX - 1) / 4 <= u8::MAX as usize);

fn log_card(card: &Card) {
    info!(
        "card: ATQA {=[u8]:02x} UID {=[u8]:02x} ({} bytes) SAK {=u8:02x}",
        card.atqa,
        card.uid_bytes(),
        card.uid_len(),
        card.sak
    );
}

/// Read a Type 2 Tag's capability container and NDEF message, then print it.
fn dump_t2t(pcd: &mut Pcd<'_>) -> Result<(), pcd::Error> {
    let head = pcd.t2t_read(0)?; // pages 0..=3: UID, lock bytes, CC
    let cc = [head[12], head[13], head[14], head[15]];
    info!("  CC {=[u8]:02x} (NDEF area {} bytes)", cc, usize::from(cc[2]) * 8);
    if cc[0] != 0xE1 {
        info!("  not NDEF formatted");
        return Ok(());
    }

    // Read the data area 16 bytes at a time until the NDEF TLV is complete,
    // clamping the final read to the CC-advertised data boundary.
    let area = (usize::from(cc[2]) * 8).min(T2T_AREA_MAX);
    let mut mem = [0u8; T2T_AREA_MAX];
    let mut have = 0;
    let mut message: Option<(usize, usize)> = None;
    while have < area {
        let chunk = pcd.t2t_read(4 + (have / 4) as u8)?;
        let take = (area - have).min(16);
        mem[have..have + take].copy_from_slice(&chunk[..take]);
        have += take;
        if let Some((start, len)) = find_ndef_tlv(&mem[..have]) {
            if start + len <= have {
                message = Some((start, len));
                break;
            }
        }
    }
    match message {
        Some((start, len)) => {
            info!("  NDEF message ({} bytes): {=[u8]:02x}", len, &mem[start..start + len]);
            log_ndef(&mem[start..start + len]);
        }
        None => info!("  no complete NDEF TLV"),
    }
    Ok(())
}

/// Locate the NDEF TLV (`0x03`) in Type 2 Tag data: returns (offset, length).
fn find_ndef_tlv(data: &[u8]) -> Option<(usize, usize)> {
    let mut i = 0;
    while i < data.len() {
        match data[i] {
            0x00 => i += 1, // NULL TLV
            0xFE => return None,
            tag => {
                let (len, hdr) = match *data.get(i + 1)? {
                    0xFF => (
                        (usize::from(*data.get(i + 2)?) << 8) | usize::from(*data.get(i + 3)?),
                        4,
                    ),
                    l => (usize::from(l), 2),
                };
                if tag == 0x03 {
                    return Some((i + hdr, len));
                }
                i += hdr + len;
            }
        }
    }
    None
}

fn log_ndef(message: &[u8]) {
    for (i, record) in ndef::records(message).enumerate() {
        let Ok(record) = record else {
            warn!("  record {}: malformed", i);
            break;
        };
        match record.kind() {
            RecordKind::Text { lang, text } => info!("  record {}: Text [{}] \"{}\"", i, lang, text),
            RecordKind::Uri { prefix, rest } => {
                info!(
                    "  record {}: URI {}{}",
                    i,
                    ndef::uri_prefix_str(prefix).unwrap_or("?"),
                    rest
                )
            }
            RecordKind::Mime { media_type, data } => {
                info!("  record {}: MIME {} ({} bytes)", i, media_type, data.len())
            }
            RecordKind::Unknown => info!(
                "  record {}: TNF {} type {=[u8]:a}, {} payload bytes",
                i,
                record.tnf(),
                record.record_type,
                record.payload.len()
            ),
        }
    }
}

/// Open ISO-DEP (`RATS`), read a Type 4 Tag's NDEF message, or list the
/// payment applications of an EMV card (PPSE), then deselect.
fn dump_isodep(pcd: &mut Pcd<'_>) -> Result<(), pcd::Error> {
    let mut iso = pcd.rats()?;
    let ats = *iso.ats();
    info!(
        "  ATS {=[u8]:02x} (FSC {} B, FWI {} = {} us, historical {=[u8]:02x})",
        iso.ats_bytes(),
        ats.fsc,
        ats.fwi,
        ats.fwt_us(),
        iso.historical_bytes()
    );

    let mut msg = [0u8; NDEF_MAX];
    match t4t::read_ndef(&mut iso, &mut msg) {
        Ok(len) => {
            info!("  Type 4 Tag NDEF message ({} bytes): {=[u8]:02x}", len, &msg[..len]);
            log_ndef(&msg[..len]);
        }
        Err(t4t::Error::Status(status)) => {
            info!("  no NDEF application (SW {=u16:04x}), trying PPSE", status);
            if !list_payment_apps(&mut iso)? {
                probe_calypso(&mut iso)?;
            }
        }
        Err(t4t::Error::Transport(e)) => return Err(e),
        Err(e) => warn!("  Type 4 Tag read failed: {}", defmt::Debug2Format(&e)),
    }
    iso.deselect()
}

/// `SELECT 2PAY.SYS.DDF01`: the contactless payment directory.
const SELECT_PPSE: [u8; 20] = [
    0x00, 0xA4, 0x04, 0x00, 0x0E, b'2', b'P', b'A', b'Y', b'.', b'S', b'Y', b'S', b'.', b'D', b'D', b'F', b'0', b'1',
    0x00,
];

/// Print the AIDs and labels the PPSE lists (no account data is read).
/// Returns `false` when the card has no payment directory.
fn list_payment_apps(iso: &mut IsoDep<'_, '_>) -> Result<bool, pcd::Error> {
    let mut rapdu = [0u8; 258];
    let n = iso.exchange(&SELECT_PPSE, &mut rapdu)?;
    match sw::split(&rapdu[..n]) {
        Some((fci, sw::OK)) => {
            info!("  PPSE: {} bytes of FCI", fci.len());
            walk_tlv(fci, 0, &mut |tag, value| match tag {
                0x4F => info!("    AID {=[u8]:02x}", value),
                0x50 => match core::str::from_utf8(value) {
                    Ok(label) => info!("    label \"{}\"", label),
                    Err(_) => info!("    label {=[u8]:02x}", value),
                },
                0x87 => info!("    priority {=[u8]:02x}", value),
                _ => {}
            });
            return Ok(true);
        }
        Some((_, status)) => info!("  PPSE: SW {=u16:04x}", status),
        None => warn!("  PPSE: short answer"),
    }
    Ok(false)
}

/// Calypso (transport ticketing) application identifiers: `1TIC.ICA`, used by
/// Navigo and most Intercode networks, then the Calypso Networks Association
/// ISO AID.
const CALYPSO_AIDS: [&[u8]; 2] = [b"1TIC.ICA", &[0xA0, 0x00, 0x00, 0x04, 0x04, 0x01, 0x25, 0x09, 0x01]];

/// Report whether a Calypso application is present. Only the `SELECT`
/// answer is read: DF name and startup information. The application serial
/// number identifies the card and is masked; contracts and event logs live in
/// files that are never read.
fn probe_calypso(iso: &mut IsoDep<'_, '_>) -> Result<(), pcd::Error> {
    let mut rapdu = [0u8; 258];
    for aid in CALYPSO_AIDS {
        let mut capdu = [0u8; 16];
        capdu[..5].copy_from_slice(&[0x00, 0xA4, 0x04, 0x00, aid.len() as u8]);
        capdu[5..5 + aid.len()].copy_from_slice(aid);
        let n = iso.exchange(&capdu[..6 + aid.len()], &mut rapdu)?; // Le = 00
        match sw::split(&rapdu[..n]) {
            Some((fci, sw::OK)) => {
                info!(
                    "  Calypso application {=[u8]:02x} selected ({} bytes of FCI)",
                    aid,
                    fci.len()
                );
                walk_tlv(fci, 0, &mut |tag, value| match tag {
                    0x84 => match core::str::from_utf8(value) {
                        Ok(name) if name.bytes().all(|b| b.is_ascii_graphic()) => {
                            info!("    DF name \"{}\"", name)
                        }
                        _ => info!("    DF name {=[u8]:02x}", value),
                    },
                    0xC7 => info!("    application serial number: {} bytes (masked)", value.len()),
                    0x53 if value.len() >= 7 => info!(
                        "    startup info: platform {=u8:02x}, application type {=u8:02x}, subtype {=u8:02x}, \
                         software issuer {=u8:02x}, version {=u8:02x}.{=u8:02x}",
                        value[1], value[2], value[3], value[4], value[5], value[6]
                    ),
                    _ => {}
                });
                return Ok(());
            }
            Some((_, status)) => info!("  Calypso {=[u8]:02x}: SW {=u16:04x}", aid, status),
            None => warn!("  Calypso: short answer"),
        }
    }
    info!("  no Calypso application");
    Ok(())
}

/// Minimal BER-TLV walk: recurse into constructed tags, hand primitive ones to `visit`.
fn walk_tlv(mut data: &[u8], depth: u8, visit: &mut dyn FnMut(u32, &[u8])) {
    while let Some((tag, value, rest)) = next_tlv(data) {
        if depth < 4 && is_constructed(tag) {
            walk_tlv(value, depth + 1, visit);
        } else {
            visit(tag, value);
        }
        data = rest;
    }
}

fn next_tlv(d: &[u8]) -> Option<(u32, &[u8], &[u8])> {
    let first = *d.first()?;
    if first == 0x00 || first == 0xFF {
        return None; // padding
    }
    let mut tag = u32::from(first);
    let mut i = 1;
    if first & 0x1F == 0x1F {
        loop {
            let b = *d.get(i)?;
            tag = (tag << 8) | u32::from(b);
            i += 1;
            if b & 0x80 == 0 {
                break;
            }
        }
    }
    let l0 = *d.get(i)?;
    i += 1;
    let len = if l0 < 0x80 {
        usize::from(l0)
    } else {
        let bytes = usize::from(l0 & 0x7F);
        if bytes == 0 || bytes > 2 {
            return None;
        }
        let mut l = 0usize;
        for _ in 0..bytes {
            l = (l << 8) | usize::from(*d.get(i)?);
            i += 1;
        }
        l
    };
    let value = d.get(i..i + len)?;
    Some((tag, value, &d[i + len..]))
}

fn is_constructed(tag: u32) -> bool {
    let mut first = tag;
    while first > 0xFF {
        first >>= 8;
    }
    first & 0x20 != 0
}

#[embassy_executor::task]
async fn reader(mut pcd: Pcd<'static>) -> ! {
    let mut idle_cycles = 0u32;
    loop {
        pcd.field_on();
        // Cards need ~1 ms of field; phones up to ~5 ms (WCH BSP uses 5 ms).
        Timer::after(Duration::from_millis(5)).await;
        pcd.auto_nfc_ctr();

        match pcd.activate(true) {
            Ok(card) => {
                idle_cycles = 0;
                log_card(&card);
                if card.sak & 0x20 != 0 {
                    if let Err(e) = dump_isodep(&mut pcd) {
                        warn!("  ISO-DEP failed: {}", defmt::Debug2Format(&e));
                    }
                } else if card.sak == 0x00 {
                    if let Err(e) = dump_t2t(&mut pcd) {
                        warn!("  T2T read failed: {}", defmt::Debug2Format(&e));
                    }
                }
                let _ = pcd.hlta();
            }
            Err(pcd::Error::Timeout) => {
                if idle_cycles.is_multiple_of(10) {
                    info!("no card (rec_noise={}, lp_status={})", pcd.rec_noise(), pcd.lp_status());
                }
                idle_cycles += 1;
            }
            Err(e) => warn!("activation failed: {}", defmt::Debug2Format(&e)),
        }

        pcd.field_off();
        Timer::after(Duration::from_millis(500)).await;
    }
}

#[entry]
fn main() -> ! {
    // WCH's PCD examples run from the HSE PLL; the carrier is derived from it.
    let p = hal::init(rcc::Config::HSE_PLL_78MHZ.into());
    info!("CH585 NFC PCD reader starting (sysclk = {} Hz)", rcc::clocks().sysclk.0);

    let mut pcd =
        Pcd::new(p.NFC, p.PB8, p.PB9, p.PB16, p.PB17, Irqs, pcd::Config::default()).expect("NFC PCD init failed");
    // On WCH CH585M EVT boards PA7 (NFC_CTR) switches the receive divider.
    pcd.attach_nfc_ctr(p.PA7);
    // On CH585F / CH584F (QFN32), uncomment the line below because PA9 is shorted to PB9:
    // pcd.disconnect_qfn32_pa9(p.PA9);

    static mut EXECUTOR: Option<embassy_executor::Executor> = None;
    #[allow(static_mut_refs)]
    let executor = unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(EXECUTOR);
        slot.insert(embassy_executor::Executor::new())
    };
    executor.run(move |spawner| {
        spawner.spawn(reader(pcd).unwrap());
    })
}
