//! NFC-A PICC (card emulation) Type 2 Tag example for smartphone pairing &
//! configuration.
//!
//! ```console
//! cargo run --release --bin nfc_picc_t2t --features highcode
//! ```
//!
//! Emulates an NTAG215-compatible NFC Forum Type 2 Tag (7-byte UID, 496 bytes
//! user NDEF memory) in 100% Rust using:
//! - `NFC` (`0x4000_E000`) as the 13.56 MHz analog front-end
//! - `TMR0` (13.56 MHz capture + circular DMA) for Modified Miller RX + FDT
//! - `TMR3` (13.56 MHz PWM_Times_4 + DMA) for 848 kHz Manchester TX
//!
//! On boot, the tag exposes an NDEF HTTPS URI (`https://ch585.local/pair`)
//! that iOS and Android read natively on tap. Any smartphone NFC writer app
//! (e.g. NFC Tools) can also write a new NDEF message to the tag; the Embassy
//! monitor task detects the write and prints the updated NDEF payload once the
//! tap settles (avoiding `defmt` critical sections during active RF bursts).

#![no_std]
#![no_main]

use ch5xx_hal as hal;
use ch5xx_hal::nfc::ndef::{self, RecordKind};
use ch5xx_hal::nfc::picc::{self, Picc, PiccBuffers};
use ch5xx_hal::nfc::t2t::Type2Tag;
use ch5xx_hal::rcc;
use defmt::info;
use defmt_rtt as _;
use embassy_time::{Duration, Timer};
use panic_halt as _;
use qingke_rt::entry;

hal::bind_interrupts!(struct Irqs {
    TMR0 => picc::RxInterruptHandler;
    TMR3 => picc::TxInterruptHandler;
});

static mut PICC_BUFFERS: PiccBuffers = PiccBuffers::new();
static mut T2T_TAG: Option<Type2Tag> = None;

/// Print every record of an NDEF message in a human-readable form.
fn log_ndef_records(message: &[u8]) {
    for (i, record) in ndef::records(message).enumerate() {
        let record = match record {
            Ok(r) => r,
            Err(e) => {
                info!("  record {}: malformed ({})", i, defmt::Debug2Format(&e));
                break;
            }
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
                info!(
                    "  record {}: MIME {} ({} bytes): {=[u8]:x}",
                    i,
                    media_type,
                    data.len(),
                    data
                )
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

#[embassy_executor::task]
async fn monitor_tag(tag: &'static Type2Tag) -> ! {
    let mut last_selects = 0u32;
    let mut last_writes = 0u32;
    let mut ndef_buf = [0u8; 128];

    loop {
        Timer::after(Duration::from_millis(250)).await;

        let selects = tag.select_count();
        let writes = tag.write_count();

        if tag.take_dirty() {
            // Wait one quiet window so the smartphone finishes writing all pages
            // before we log over RTT (defmt briefly masks interrupts).
            Timer::after(Duration::from_millis(250)).await;
            let final_writes = tag.write_count();
            if final_writes == writes {
                match tag.read_ndef_message(&mut ndef_buf) {
                    Some(len) => {
                        info!(
                            "smartphone wrote NDEF ({} bytes, total writes={}, last page {}): {=[u8]:x}",
                            len,
                            final_writes,
                            tag.last_written_page(),
                            &ndef_buf[..len]
                        );
                        log_ndef_records(&ndef_buf[..len]);
                    }
                    None => info!(
                        "smartphone wrote raw page {} (total writes: {})",
                        tag.last_written_page(),
                        final_writes
                    ),
                }
            }
            last_writes = final_writes;
        } else if selects != last_selects {
            info!(
                "NFC tap detected (selects={}, reads={}, writes={})",
                selects,
                tag.read_count(),
                writes
            );
            last_selects = selects;
            last_writes = writes;
        } else if writes != last_writes {
            last_writes = writes;
        }
    }
}

#[entry]
fn main() -> ! {
    // 13.56 MHz timer mode requires sysclk >= 42 MHz.
    let p = hal::init(rcc::Config::HSE_PLL_78MHZ.into());

    info!("CH585 NFC PICC T2T starting (sysclk = {} Hz)", rcc::clocks().sysclk.0);

    // 7-byte UID (example NXP-style UID; replace with chip unique ID for production).
    let uid = [0x04, 0xAE, 0x38, 0xE2, 0xB5, 0x4C, 0x80];
    let tag = Type2Tag::new(uid);

    // Populate initial NDEF URI for instant smartphone tap testing.
    let mut msg = [0u8; 64];
    let len = ndef::build_uri(ndef::uri_prefix::HTTPS, "ch585.local/pair", &mut msg).unwrap();
    tag.set_ndef_message(&msg[..len]);

    #[allow(static_mut_refs)]
    let (tag_ref, buffers) = unsafe {
        let tag_slot = &mut *core::ptr::addr_of_mut!(T2T_TAG);
        let tag_ref: &'static Type2Tag = tag_slot.insert(tag);
        let buf_ref = &mut *core::ptr::addr_of_mut!(PICC_BUFFERS);
        (tag_ref, buf_ref)
    };

    let mut picc = Picc::new(
        p.NFC,
        p.TMR0,
        p.TMR3,
        p.PB8,
        p.PB9,
        p.PB16,
        p.PB17,
        Irqs,
        picc::Config::default(),
    )
    .expect("NFC PICC init failed");

    // On CH585M EVT boards, PA7 is connected to the NFC_CTR divider.
    picc.disconnect_nfc_ctr_pa7(p.PA7);
    // On CH585F / CH584F (QFN32), uncomment the line below because PA9 is shorted to PB9:
    // picc.disconnect_qfn32_pa9(p.PA9);

    let _session = picc.start_shared(tag_ref, buffers).expect("NFC PICC start failed");

    info!("NFC PICC T2T ready — tap smartphone on antenna!");

    static mut EXECUTOR: Option<embassy_executor::Executor> = None;
    #[allow(static_mut_refs)]
    let executor = unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(EXECUTOR);
        slot.insert(embassy_executor::Executor::new())
    };

    executor.run(move |spawner| {
        spawner.spawn(monitor_tag(tag_ref).unwrap());
    })
}
