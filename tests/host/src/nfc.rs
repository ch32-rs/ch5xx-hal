//! The HAL's NFC protocol modules, by path.

#[path = "../../../src/nfc/iso14443_4.rs"]
pub mod iso14443_4;
#[path = "../../../src/nfc/iso14443a.rs"]
pub mod iso14443a;
#[path = "../../../src/nfc/ndef.rs"]
pub mod ndef;
#[path = "../../../src/nfc/pcd_frame.rs"]
pub mod pcd_frame;
#[path = "../../../src/nfc/t2t.rs"]
pub mod t2t;
#[path = "../../../src/nfc/t4t.rs"]
pub mod t4t;
