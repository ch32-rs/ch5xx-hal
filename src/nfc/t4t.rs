//! NFC Forum Type 4 Tag: read the NDEF message over ISO-DEP APDUs.
//!
//! [`read_ndef`] runs the Type 4 Tag NDEF detection procedure (mapping
//! version 2.0): select the NDEF application, read the Capability Container
//! file `E103`, select the NDEF file it names, read `NLEN` and then the
//! message, in chunks bounded by the card's `MLe`.
//!
//! The procedure only needs an [`Apdu`] transport, so it is unit-tested on the
//! host against a simulated tag.

use crate::nfc::iso14443_4::{sw, Apdu};

/// NDEF Tag Application AID (mapping version 2.0).
pub const NDEF_AID: [u8; 7] = [0xD2, 0x76, 0x00, 0x00, 0x85, 0x01, 0x01];
/// Capability Container file identifier.
pub const CC_FILE_ID: u16 = 0xE103;

/// Largest chunk requested per `READ BINARY` (fits the reader's frame size
/// with a few bytes to spare, so no response chaining is needed).
const MAX_READ: usize = 59;

/// Type 4 Tag errors.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    /// The APDU transport failed.
    Transport(E),
    /// The card answered with a status word other than `90 00`.
    Status(u16),
    /// The Capability Container or a response is malformed or unsupported
    /// (e.g. mapping version 3.0 extended files).
    Format,
    /// The NDEF message does not fit the output buffer.
    BufferTooSmall,
}

/// Capability Container contents relevant to reading.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CapabilityContainer {
    /// Mapping version (`0x20` for 2.0).
    pub version: u8,
    /// Maximum `READ BINARY` response data size.
    pub mle: u16,
    /// Maximum `UPDATE BINARY` command data size.
    pub mlc: u16,
    /// NDEF file identifier.
    pub ndef_file_id: u16,
    /// Maximum NDEF file size (including the 2-byte `NLEN`).
    pub ndef_max_size: u16,
    /// Read access condition (`0x00` = granted).
    pub read_access: u8,
    /// Write access condition (`0x00` = granted, `0xFF` = read-only).
    pub write_access: u8,
}

impl CapabilityContainer {
    /// Parse a mapping version 2.x Capability Container (`CCLEN` >= 15).
    pub fn parse(cc: &[u8]) -> Option<Self> {
        if cc.len() < 15 || u16::from_be_bytes([cc[0], cc[1]]) < 15 {
            return None;
        }
        // Only NFC Forum Type 4 Tag mapping version 2.x is supported here.
        let version = cc[2];
        if version & 0xF0 != 0x20 {
            return None;
        }
        let mle = u16::from_be_bytes([cc[3], cc[4]]);
        let mlc = u16::from_be_bytes([cc[5], cc[6]]);
        // Mandatory NFC Forum T4T v2.0 minimums: MLe >= 0x000F, MLc >= 0x0001.
        if mle < 0x000F || mlc < 0x0001 {
            return None;
        }
        // NDEF File Control TLV: T = 0x04, L = 0x06.
        if cc[7] != 0x04 || cc[8] != 0x06 {
            return None;
        }
        let ndef_max_size = u16::from_be_bytes([cc[11], cc[12]]);
        if ndef_max_size < 0x0005 {
            return None;
        }
        Some(Self {
            version,
            mle,
            mlc,
            ndef_file_id: u16::from_be_bytes([cc[9], cc[10]]),
            ndef_max_size,
            read_access: cc[13],
            write_access: cc[14],
        })
    }
}

fn command<T: Apdu>(t: &mut T, capdu: &[u8], rapdu: &mut [u8]) -> Result<usize, Error<T::Error>> {
    let n = t.exchange(capdu, rapdu).map_err(Error::Transport)?;
    let reply = rapdu.get(..n).ok_or(Error::Format)?;
    let (data, status) = sw::split(reply).ok_or(Error::Format)?;
    if status != sw::OK {
        return Err(Error::Status(status));
    }
    Ok(data.len())
}

fn select_file<T: Apdu>(t: &mut T, file_id: u16) -> Result<(), Error<T::Error>> {
    let id = file_id.to_be_bytes();
    let mut rapdu = [0u8; 8];
    command(t, &[0x00, 0xA4, 0x00, 0x0C, 0x02, id[0], id[1]], &mut rapdu)?;
    Ok(())
}

fn read_binary<T: Apdu>(t: &mut T, offset: u16, out: &mut [u8]) -> Result<(), Error<T::Error>> {
    let off = offset.to_be_bytes();
    let mut rapdu = [0u8; MAX_READ + 2];
    let n = command(t, &[0x00, 0xB0, off[0], off[1], out.len() as u8], &mut rapdu)?;
    if n != out.len() {
        return Err(Error::Format);
    }
    out.copy_from_slice(&rapdu[..n]);
    Ok(())
}

/// Select the NDEF application and read its Capability Container.
pub fn read_capability_container<T: Apdu>(t: &mut T) -> Result<CapabilityContainer, Error<T::Error>> {
    let mut select = [0u8; 13];
    select[..5].copy_from_slice(&[0x00, 0xA4, 0x04, 0x00, NDEF_AID.len() as u8]);
    select[5..12].copy_from_slice(&NDEF_AID);
    // `Le = 00`: the card may answer with up to 256 bytes of FCI, plus the status word.
    select[12] = 0x00;
    let mut rapdu = [0u8; 258];
    command(t, &select, &mut rapdu)?;

    select_file(t, CC_FILE_ID)?;
    let mut cc = [0u8; 15];
    read_binary(t, 0, &mut cc)?;
    CapabilityContainer::parse(&cc).ok_or(Error::Format)
}

/// Read the NDEF message of a Type 4 Tag into `out`; returns its length.
pub fn read_ndef<T: Apdu>(t: &mut T, out: &mut [u8]) -> Result<usize, Error<T::Error>> {
    let cc = read_capability_container(t)?;
    if cc.read_access != 0x00 || cc.mle < 2 {
        return Err(Error::Format);
    }
    select_file(t, cc.ndef_file_id)?;

    let mut nlen = [0u8; 2];
    read_binary(t, 0, &mut nlen)?;
    let len = usize::from(u16::from_be_bytes(nlen));
    if len + 2 > usize::from(cc.ndef_max_size) {
        return Err(Error::Format);
    }
    if len > out.len() {
        return Err(Error::BufferTooSmall);
    }

    let chunk = usize::from(cc.mle).min(MAX_READ);
    let mut done = 0;
    while done < len {
        let n = (len - done).min(chunk);
        read_binary(t, (2 + done) as u16, &mut out[done..done + n])?;
        done += n;
    }
    Ok(len)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Simulated mapping-2.0 Type 4 Tag with an NDEF file `E104`.
    struct SimTag {
        app_selected: bool,
        file: Option<u16>,
        cc: [u8; 15],
        ndef: [u8; 128],
        reads: usize,
        /// FCI length returned by the NDEF application `SELECT`.
        fci_len: usize,
    }

    impl SimTag {
        fn new(message: &[u8], mle: u16) -> Self {
            let mut ndef = [0u8; 128];
            ndef[..2].copy_from_slice(&(message.len() as u16).to_be_bytes());
            ndef[2..2 + message.len()].copy_from_slice(message);
            let m = mle.to_be_bytes();
            Self {
                app_selected: false,
                file: None,
                cc: [
                    0x00, 0x0F, 0x20, m[0], m[1], 0x00, 0x34, 0x04, 0x06, 0xE1, 0x04, 0x00, 0x80, 0x00, 0x00,
                ],
                ndef,
                reads: 0,
                fci_len: 0,
            }
        }
    }

    impl Apdu for SimTag {
        type Error = ();

        fn exchange(&mut self, c: &[u8], r: &mut [u8]) -> Result<usize, ()> {
            let status = |r: &mut [u8], n: usize, sw: u16| {
                r[n..n + 2].copy_from_slice(&sw.to_be_bytes());
                Ok(n + 2)
            };
            match (c[0], c[1], c[2]) {
                (0x00, 0xA4, 0x04) => {
                    self.app_selected = c[4] == 7 && c[5..12] == NDEF_AID;
                    if !self.app_selected {
                        return status(r, 0, 0x6A82);
                    }
                    // Like the ISO-DEP session, refuse an answer that does not fit.
                    let fci = r.get_mut(..self.fci_len + 2).ok_or(())?;
                    fci.fill(0x6F);
                    status(r, self.fci_len, 0x9000)
                }
                (0x00, 0xA4, 0x00) if self.app_selected => {
                    let id = u16::from_be_bytes([c[5], c[6]]);
                    if id == CC_FILE_ID || id == 0xE104 {
                        self.file = Some(id);
                        status(r, 0, 0x9000)
                    } else {
                        status(r, 0, 0x6A82)
                    }
                }
                (0x00, 0xB0, _) => {
                    let off = usize::from(u16::from_be_bytes([c[2], c[3]]));
                    let le = usize::from(c[4]);
                    let mle = usize::from(u16::from_be_bytes([self.cc[3], self.cc[4]]));
                    let src: &[u8] = match self.file {
                        Some(CC_FILE_ID) => &self.cc,
                        Some(_) => &self.ndef,
                        None => return status(r, 0, 0x6986),
                    };
                    if le > mle || off + le > src.len() {
                        return status(r, 0, 0x6B00);
                    }
                    self.reads += 1;
                    r[..le].copy_from_slice(&src[off..off + le]);
                    status(r, le, 0x9000)
                }
                _ => status(r, 0, 0x6D00),
            }
        }
    }

    #[test]
    fn reads_ndef_in_mle_sized_chunks() {
        let mut msg = [0u8; 100];
        let n = crate::nfc::ndef::build_uri(
            crate::nfc::ndef::uri_prefix::HTTPS,
            "example.com/a-rather-long-path-for-chunking-tests",
            &mut msg,
        )
        .unwrap();
        let mut tag = SimTag::new(&msg[..n], 0x10);
        let mut out = [0u8; 128];
        let len = read_ndef(&mut tag, &mut out).unwrap();
        assert_eq!(&out[..len], &msg[..n]);
        // CC + NLEN + ceil(n / 16) chunks.
        assert_eq!(tag.reads, 2 + n.div_ceil(16));
        let rec = crate::nfc::ndef::records(&out[..len]).next().unwrap().unwrap();
        assert!(matches!(rec.kind(), crate::nfc::ndef::RecordKind::Uri { .. }));
    }

    #[test]
    fn select_answer_with_a_256_byte_fci() {
        let mut tag = SimTag::new(&[0xD0, 0, 0], 0x20);
        tag.fci_len = 256;
        let mut out = [0u8; 16];
        assert_eq!(read_ndef(&mut tag, &mut out), Ok(3));
        assert_eq!(&out[..3], &[0xD0, 0, 0]);
    }

    #[test]
    fn capability_container_fields() {
        let mut tag = SimTag::new(&[0xD0, 0, 0], 0x3B);
        let cc = read_capability_container(&mut tag).unwrap();
        assert_eq!(cc.version, 0x20);
        assert_eq!((cc.mle, cc.mlc), (0x3B, 0x34));
        assert_eq!((cc.ndef_file_id, cc.ndef_max_size), (0xE104, 0x80));
        assert_eq!((cc.read_access, cc.write_access), (0, 0));
    }

    #[test]
    fn errors_are_reported() {
        // Not a Type 4 Tag: SELECT of the NDEF application fails.
        struct NoApp;
        impl Apdu for NoApp {
            type Error = ();
            fn exchange(&mut self, _: &[u8], r: &mut [u8]) -> Result<usize, ()> {
                r[..2].copy_from_slice(&[0x6A, 0x82]);
                Ok(2)
            }
        }
        assert_eq!(read_ndef(&mut NoApp, &mut [0u8; 16]), Err(Error::Status(0x6A82)));

        // Output buffer too small for the message.
        let mut tag = SimTag::new(&[0xD1, 0x01, 0x05, b'T', 0x02, b'e', b'n', b'h', b'i'], 0x20);
        assert_eq!(read_ndef(&mut tag, &mut [0u8; 4]), Err(Error::BufferTooSmall));

        // Mapping 3.0 style CC (extended NDEF File Control TLV) is rejected.
        let mut cc = [0u8; 15];
        cc[..9].copy_from_slice(&[0x00, 0x11, 0x30, 0, 0x3B, 0, 0x34, 0x06, 0x08]);
        assert_eq!(CapabilityContainer::parse(&cc), None);

        // Unsupported mapping major version (3.0 or 1.0) with 2.0-looking TLV is rejected.
        let mut v3_cc = [
            0x00, 0x0F, 0x30, 0x00, 0x3B, 0x00, 0x34, 0x04, 0x06, 0xE1, 0x04, 0x00, 0x80, 0x00, 0x00,
        ];
        assert_eq!(CapabilityContainer::parse(&v3_cc), None);
        v3_cc[2] = 0x10;
        assert_eq!(CapabilityContainer::parse(&v3_cc), None);

        // Out-of-bounds length returned by a buggy Apdu transport must not panic.
        struct BogusLen;
        impl Apdu for BogusLen {
            type Error = ();
            fn exchange(&mut self, _: &[u8], r: &mut [u8]) -> Result<usize, ()> {
                Ok(r.len() + 10)
            }
        }
        assert_eq!(read_ndef(&mut BogusLen, &mut [0u8; 16]), Err(Error::Format));

        // Mandatory CC range checks: CCLEN < 15, MLe < 0x000F, MLc == 0, bad TLV, ndef_max_size < 5.
        let valid = [
            0x00, 0x0F, 0x20, 0x00, 0x3B, 0x00, 0x34, 0x04, 0x06, 0xE1, 0x04, 0x00, 0x80, 0x00, 0x00,
        ];
        assert!(CapabilityContainer::parse(&valid[..14]).is_none());
        let mut bad = valid;
        bad[1] = 0x0E;
        assert!(CapabilityContainer::parse(&bad).is_none());
        let mut bad = valid;
        bad[4] = 0x0E; // MLe = 14 < 15
        assert!(CapabilityContainer::parse(&bad).is_none());
        let mut bad = valid;
        bad[6] = 0x00; // MLc = 0
        assert!(CapabilityContainer::parse(&bad).is_none());
        let mut bad = valid;
        bad[12] = 0x04; // ndef_max_size = 4 < 5
        assert!(CapabilityContainer::parse(&bad).is_none());

        // Read access denied (read_access != 0x00) -> Format.
        let mut tag = SimTag::new(&[0xD0, 0, 0], 0x20);
        tag.cc[13] = 0xFF;
        assert_eq!(read_ndef(&mut tag, &mut [0u8; 16]), Err(Error::Format));

        // NLEN > ndef_max_size -> Format.
        let mut tag = SimTag::new(&[0xD0, 0, 0], 0x20);
        tag.ndef[0] = 0x01;
        tag.ndef[1] = 0x00; // NLEN = 256 > ndef_max_size (128)
        assert_eq!(read_ndef(&mut tag, &mut [0u8; 300]), Err(Error::Format));
    }
}
