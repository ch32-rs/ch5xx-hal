//! NFC Data Exchange Format (NDEF) parsing and building, `no_std` and allocation-free.
//!
//! [`records`] walks an NDEF message record by record (short and long records,
//! optional ID field, `MB`/`ME`/`CF` flags) and [`Record::kind`] decodes the
//! record types a smartphone typically writes:
//!
//! - NFC Forum Well-Known Text (`"T"`) as [`RecordKind::Text`],
//! - NFC Forum Well-Known URI (`"U"`) as [`RecordKind::Uri`], with
//!   [`uri_prefix_str`] expanding the one-byte abbreviation,
//! - RFC 2046 media types (`TNF = 0x02`) as [`RecordKind::Mime`].
//!
//! [`MessageBuilder`] is the symmetric writer: it appends records into a
//! caller-provided buffer and sets `MB` on the first and `ME` on the last one.
//!
//! ```ignore
//! let mut buf = [0u8; 64];
//! let mut b = MessageBuilder::new(&mut buf);
//! b.uri(uri_prefix::HTTPS, "ch585.local/pair")?;
//! b.text("en", "pairing")?;
//! let len = b.finish()?;
//! for record in records(&buf[..len]) {
//!     match record?.kind() { /* ... */ }
//! }
//! ```
//!
//! All functions are pure (no hardware access) and unit-tested on the host.

/// Type Name Format values (`TNF`, the low three bits of the record header).
pub mod tnf {
    pub const EMPTY: u8 = 0x00;
    pub const WELL_KNOWN: u8 = 0x01;
    pub const MEDIA_TYPE: u8 = 0x02;
    pub const ABSOLUTE_URI: u8 = 0x03;
    pub const EXTERNAL: u8 = 0x04;
    pub const UNKNOWN: u8 = 0x05;
    pub const UNCHANGED: u8 = 0x06;
}

/// URI identifier codes (first payload byte of a Well-Known `"U"` record).
pub mod uri_prefix {
    pub const NONE: u8 = 0x00;
    pub const HTTP_WWW: u8 = 0x01;
    pub const HTTPS_WWW: u8 = 0x02;
    pub const HTTP: u8 = 0x03;
    pub const HTTPS: u8 = 0x04;
    pub const TEL: u8 = 0x05;
    pub const MAILTO: u8 = 0x06;
}

/// Prefix strings for the NFC Forum URI RTD identifier codes `0x00..=0x23`.
const URI_PREFIXES: [&str; 36] = [
    "",
    "http://www.",
    "https://www.",
    "http://",
    "https://",
    "tel:",
    "mailto:",
    "ftp://anonymous:anonymous@",
    "ftp://ftp.",
    "ftps://",
    "sftp://",
    "smb://",
    "nfs://",
    "ftp://",
    "dav://",
    "news:",
    "telnet://",
    "imap:",
    "rtsp://",
    "urn:",
    "pop:",
    "sip:",
    "sips:",
    "tftp:",
    "btspp://",
    "btl2cap://",
    "btgoep://",
    "tcpobex://",
    "irdaobex://",
    "file://",
    "urn:epc:id:",
    "urn:epc:tag:",
    "urn:epc:pat:",
    "urn:epc:raw:",
    "urn:epc:",
    "urn:nfc:",
];

/// Expand a URI identifier code into its prefix string (`None` for reserved codes).
pub fn uri_prefix_str(code: u8) -> Option<&'static str> {
    URI_PREFIXES.get(usize::from(code)).copied()
}

const FLAG_MB: u8 = 0x80;
const FLAG_ME: u8 = 0x40;
const FLAG_CF: u8 = 0x20;
const FLAG_SR: u8 = 0x10;
const FLAG_IL: u8 = 0x08;
const TNF_MASK: u8 = 0x07;

/// NDEF parsing / building errors.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A record header or field runs past the end of the message, or the
    /// message ends before a terminating `ME` record.
    Truncated,
    /// The output buffer is too small for the record being built.
    BufferTooSmall,
    /// A field exceeds its encodable length (type/ID > 255, language > 63,
    /// or total payload > `u32::MAX`).
    FieldTooLong,
}

/// One raw NDEF record, borrowing from the message buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Record<'a> {
    /// Raw header byte (`MB ME CF SR IL TNF[2:0]`).
    pub header: u8,
    /// Type field (e.g. `b"T"`, `b"U"`, or a MIME type).
    pub record_type: &'a [u8],
    /// Optional ID field (empty when `IL = 0`).
    pub id: &'a [u8],
    /// Payload bytes.
    pub payload: &'a [u8],
}

impl<'a> Record<'a> {
    /// Type Name Format (`tnf::*`).
    #[inline]
    pub const fn tnf(&self) -> u8 {
        self.header & TNF_MASK
    }

    /// Message Begin flag.
    #[inline]
    pub const fn is_first(&self) -> bool {
        self.header & FLAG_MB != 0
    }

    /// Message End flag.
    #[inline]
    pub const fn is_last(&self) -> bool {
        self.header & FLAG_ME != 0
    }

    /// Chunk Flag: this record is a non-final chunk of a chunked payload.
    #[inline]
    pub const fn is_chunked(&self) -> bool {
        self.header & FLAG_CF != 0
    }

    /// Decode the record into one of the well-known shapes.
    ///
    /// Chunked records (`CF = 1` or `TNF = Unchanged`) decode as
    /// [`RecordKind::Unknown`] so callers do not mistake a partial chunk for a
    /// complete record; inspect [`Self::is_chunked`] and raw fields instead.
    pub fn kind(&self) -> RecordKind<'a> {
        if self.is_chunked() || self.tnf() == tnf::UNCHANGED {
            return RecordKind::Unknown;
        }
        match (self.tnf(), self.record_type) {
            (tnf::WELL_KNOWN, b"T") => decode_text(self.payload).unwrap_or(RecordKind::Unknown),
            (tnf::WELL_KNOWN, b"U") => decode_uri(self.payload).unwrap_or(RecordKind::Unknown),
            (tnf::MEDIA_TYPE, ty) => match core::str::from_utf8(ty) {
                Ok(media_type) => RecordKind::Mime {
                    media_type,
                    data: self.payload,
                },
                Err(_) => RecordKind::Unknown,
            },
            _ => RecordKind::Unknown,
        }
    }
}

/// Typed view of a decoded [`Record`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RecordKind<'a> {
    /// Well-Known Text record encoded in UTF-8. UTF-16 text records decode as
    /// [`RecordKind::Unknown`]; their raw payload stays available on the record.
    Text { lang: &'a str, text: &'a str },
    /// Well-Known URI record: `prefix` is the identifier code (see
    /// [`uri_prefix_str`]), `rest` the remainder of the URI.
    Uri { prefix: u8, rest: &'a str },
    /// Media-type record (`TNF = 0x02`).
    Mime { media_type: &'a str, data: &'a [u8] },
    /// Any other record, or a well-known record with a malformed payload.
    Unknown,
}

fn decode_text(payload: &[u8]) -> Option<RecordKind<'_>> {
    let (&status, rest) = payload.split_first()?;
    if status & 0x80 != 0 {
        return None; // UTF-16
    }
    let lang_len = usize::from(status & 0x3f);
    if rest.len() < lang_len {
        return None;
    }
    let (lang, text) = rest.split_at(lang_len);
    Some(RecordKind::Text {
        lang: core::str::from_utf8(lang).ok()?,
        text: core::str::from_utf8(text).ok()?,
    })
}

fn decode_uri(payload: &[u8]) -> Option<RecordKind<'_>> {
    let (&prefix, rest) = payload.split_first()?;
    Some(RecordKind::Uri {
        prefix,
        rest: core::str::from_utf8(rest).ok()?,
    })
}

/// Iterator over the records of an NDEF message. See [`records`].
#[derive(Clone, Debug)]
pub struct Records<'a> {
    buf: &'a [u8],
    pos: usize,
    done: bool,
    in_chunk: bool,
    missing_me: bool,
}

/// Iterate over the records of an NDEF `message`.
///
/// Iteration stops after a record with `ME` set or after the first [`Error`].
/// If the buffer ends without a terminating `ME` record (or with an
/// unterminated chunk sequence), the iterator yields `Err(Error::Truncated)`.
pub fn records(message: &[u8]) -> Records<'_> {
    Records {
        buf: message,
        pos: 0,
        done: message.is_empty(),
        in_chunk: false,
        missing_me: false,
    }
}

impl<'a> Records<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], Error> {
        let end = self.pos.checked_add(n).ok_or(Error::Truncated)?;
        let slice = self.buf.get(self.pos..end).ok_or(Error::Truncated)?;
        self.pos = end;
        Ok(slice)
    }

    fn parse_one(&mut self) -> Result<Record<'a>, Error> {
        let header = self.take(1)?[0];
        let type_len = usize::from(self.take(1)?[0]);
        let payload_len = if header & FLAG_SR != 0 {
            usize::from(self.take(1)?[0])
        } else {
            let b = self.take(4)?;
            u32::from_be_bytes([b[0], b[1], b[2], b[3]]) as usize
        };
        let id_len = if header & FLAG_IL != 0 {
            usize::from(self.take(1)?[0])
        } else {
            0
        };
        let record_type = self.take(type_len)?;
        let id = self.take(id_len)?;
        let payload = self.take(payload_len)?;
        Ok(Record {
            header,
            record_type,
            id,
            payload,
        })
    }
}

impl<'a> Iterator for Records<'a> {
    type Item = Result<Record<'a>, Error>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        if self.missing_me {
            self.done = true;
            return Some(Err(Error::Truncated));
        }
        let result = self.parse_one();
        match &result {
            Ok(r) => {
                if r.is_chunked() {
                    if r.is_last() {
                        // A final record (ME=1) cannot also carry CF=1.
                        self.done = true;
                        return Some(Err(Error::Truncated));
                    }
                    self.in_chunk = true;
                } else if self.in_chunk && r.tnf() == tnf::UNCHANGED {
                    self.in_chunk = false;
                }
                if r.is_last() {
                    self.done = true;
                } else if self.pos >= self.buf.len() {
                    // Reached end of buffer without ME (or with an open chunk).
                    self.missing_me = true;
                }
            }
            Err(_) => {
                self.done = true;
            }
        }
        Some(result)
    }
}

/// Appends NDEF records into a caller-provided buffer.
///
/// The first record gets `MB`; [`MessageBuilder::finish`] sets `ME` on the last
/// one. Payloads up to 255 bytes use the short-record form, longer ones the
/// four-byte length form.
pub struct MessageBuilder<'b> {
    buf: &'b mut [u8],
    len: usize,
    last_header: Option<usize>,
}

impl<'b> MessageBuilder<'b> {
    pub fn new(buf: &'b mut [u8]) -> Self {
        Self {
            buf,
            len: 0,
            last_header: None,
        }
    }

    /// Append one record whose payload is the concatenation of `payload_parts`.
    pub fn record(&mut self, tnf: u8, record_type: &[u8], id: &[u8], payload_parts: &[&[u8]]) -> Result<(), Error> {
        if record_type.len() > 255 || id.len() > 255 {
            return Err(Error::FieldTooLong);
        }
        let payload_len = payload_parts
            .iter()
            .try_fold(0usize, |acc, p| acc.checked_add(p.len()))
            .ok_or(Error::FieldTooLong)?;
        let payload_len_u32 = u32::try_from(payload_len).map_err(|_| Error::FieldTooLong)?;
        let short = payload_len <= 255;
        let header_len = 2 + if short { 1 } else { 4 } + usize::from(!id.is_empty());
        let total = header_len
            .checked_add(record_type.len())
            .and_then(|n| n.checked_add(id.len()))
            .and_then(|n| n.checked_add(payload_len))
            .ok_or(Error::BufferTooSmall)?;
        if self.len.checked_add(total).is_none_or(|end| end > self.buf.len()) {
            return Err(Error::BufferTooSmall);
        }

        let mut header = tnf & TNF_MASK;
        if self.last_header.is_none() {
            header |= FLAG_MB;
        }
        if short {
            header |= FLAG_SR;
        }
        if !id.is_empty() {
            header |= FLAG_IL;
        }

        let start = self.len;
        let mut w = start;
        let mut put = |bytes: &[u8]| {
            self.buf[w..w + bytes.len()].copy_from_slice(bytes);
            w += bytes.len();
        };
        put(&[header, record_type.len() as u8]);
        if short {
            put(&[payload_len as u8]);
        } else {
            put(&payload_len_u32.to_be_bytes());
        }
        if !id.is_empty() {
            put(&[id.len() as u8]);
        }
        put(record_type);
        put(id);
        for part in payload_parts {
            put(part);
        }
        self.len = w;
        self.last_header = Some(start);
        Ok(())
    }

    /// Append a Well-Known URI record (`prefix` is a [`uri_prefix`] code).
    pub fn uri(&mut self, prefix: u8, rest: &str) -> Result<(), Error> {
        self.record(tnf::WELL_KNOWN, b"U", &[], &[&[prefix], rest.as_bytes()])
    }

    /// Append a Well-Known UTF-8 Text record with an IANA language code.
    pub fn text(&mut self, lang: &str, text: &str) -> Result<(), Error> {
        if lang.len() > 63 {
            return Err(Error::FieldTooLong);
        }
        self.record(
            tnf::WELL_KNOWN,
            b"T",
            &[],
            &[&[lang.len() as u8], lang.as_bytes(), text.as_bytes()],
        )
    }

    /// Append a media-type record (e.g. `application/vnd.bluetooth.ep.oob`).
    pub fn mime(&mut self, media_type: &str, data: &[u8]) -> Result<(), Error> {
        self.record(tnf::MEDIA_TYPE, media_type.as_bytes(), &[], &[data])
    }

    /// Bytes written so far.
    pub fn len(&self) -> usize {
        self.len
    }

    /// `true` while no record has been appended.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Set `ME` on the last record and return the message length. An empty
    /// builder yields a single empty record (`D0 00 00`), the NDEF encoding of
    /// "no content".
    pub fn finish(mut self) -> Result<usize, Error> {
        if self.last_header.is_none() {
            self.record(tnf::EMPTY, &[], &[], &[])?;
        }
        if let Some(h) = self.last_header {
            self.buf[h] |= FLAG_ME;
        }
        Ok(self.len)
    }
}

/// Build a single-record URI message. Returns the message length.
pub fn build_uri(prefix: u8, rest: &str, out: &mut [u8]) -> Result<usize, Error> {
    let mut b = MessageBuilder::new(out);
    b.uri(prefix, rest)?;
    b.finish()
}

/// Build a single-record UTF-8 Text message. Returns the message length.
pub fn build_text(lang: &str, text: &str, out: &mut [u8]) -> Result<usize, Error> {
    let mut b = MessageBuilder::new(out);
    b.text(lang, text)?;
    b.finish()
}

/// Build a single-record media-type message. Returns the message length.
pub fn build_mime(media_type: &str, data: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    let mut b = MessageBuilder::new(out);
    b.mime(media_type, data)?;
    b.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The exact message NFC Tools on iOS wrote during bring-up ("test=1", lang "en").
    const IPHONE_TEXT: [u8; 13] = [
        0xd1, 0x01, 0x09, 0x54, 0x02, 0x65, 0x6e, 0x74, 0x65, 0x73, 0x74, 0x3d, 0x31,
    ];

    #[test]
    fn parses_iphone_text_record() {
        let mut it = records(&IPHONE_TEXT);
        let r = it.next().unwrap().unwrap();
        assert!(r.is_first() && r.is_last() && !r.is_chunked());
        assert_eq!(r.tnf(), tnf::WELL_KNOWN);
        assert_eq!(r.record_type, b"T");
        assert!(r.id.is_empty());
        assert_eq!(
            r.kind(),
            RecordKind::Text {
                lang: "en",
                text: "test=1"
            }
        );
        assert!(it.next().is_none());
    }

    #[test]
    fn builder_reproduces_iphone_text_record() {
        let mut buf = [0u8; 32];
        let n = build_text("en", "test=1", &mut buf).unwrap();
        assert_eq!(&buf[..n], &IPHONE_TEXT);
    }

    #[test]
    fn uri_round_trip_and_prefix_table() {
        let mut buf = [0u8; 32];
        let n = build_uri(uri_prefix::HTTPS, "ch585.local/pair", &mut buf).unwrap();
        assert_eq!(&buf[..5], &[0xd1, 0x01, 0x11, b'U', 0x04]);
        let r = records(&buf[..n]).next().unwrap().unwrap();
        match r.kind() {
            RecordKind::Uri { prefix, rest } => {
                assert_eq!(uri_prefix_str(prefix), Some("https://"));
                assert_eq!(rest, "ch585.local/pair");
            }
            other => panic!("unexpected {:?}", other),
        }
        assert_eq!(uri_prefix_str(0x00), Some(""));
        assert_eq!(uri_prefix_str(0x23), Some("urn:nfc:"));
        assert_eq!(uri_prefix_str(0x24), None);
    }

    #[test]
    fn multi_record_message_sets_mb_and_me() {
        let mut buf = [0u8; 96];
        let mut b = MessageBuilder::new(&mut buf);
        b.uri(uri_prefix::HTTPS, "example.com").unwrap();
        b.text("fr", "bonjour").unwrap();
        b.mime("application/vnd.test", &[1, 2, 3]).unwrap();
        let n = b.finish().unwrap();

        let all: [Record; 3] = {
            let mut it = records(&buf[..n]);
            let a = it.next().unwrap().unwrap();
            let b = it.next().unwrap().unwrap();
            let c = it.next().unwrap().unwrap();
            assert!(it.next().is_none());
            [a, b, c]
        };
        assert!(all[0].is_first() && !all[0].is_last());
        assert!(!all[1].is_first() && !all[1].is_last());
        assert!(!all[2].is_first() && all[2].is_last());
        assert_eq!(
            all[1].kind(),
            RecordKind::Text {
                lang: "fr",
                text: "bonjour"
            }
        );
        assert_eq!(
            all[2].kind(),
            RecordKind::Mime {
                media_type: "application/vnd.test",
                data: &[1, 2, 3]
            }
        );
    }

    #[test]
    fn long_record_and_id_field() {
        let payload = [0xa5u8; 300];
        let mut buf = [0u8; 400];
        let mut b = MessageBuilder::new(&mut buf);
        b.record(tnf::EXTERNAL, b"x:y", b"id1", &[&payload]).unwrap();
        let n = b.finish().unwrap();
        // header: no SR, IL set, ME|MB, TNF external
        assert_eq!(buf[0], 0x80 | 0x40 | 0x08 | tnf::EXTERNAL);
        assert_eq!(&buf[2..6], &300u32.to_be_bytes());
        let r = records(&buf[..n]).next().unwrap().unwrap();
        assert_eq!(r.record_type, b"x:y");
        assert_eq!(r.id, b"id1");
        assert_eq!(r.payload.len(), 300);
        assert_eq!(r.kind(), RecordKind::Unknown);
    }

    #[test]
    fn empty_builder_yields_empty_record() {
        let mut buf = [0u8; 4];
        let n = MessageBuilder::new(&mut buf).finish().unwrap();
        assert_eq!(&buf[..n], &[0xd0, 0x00, 0x00]);
        let r = records(&buf[..n]).next().unwrap().unwrap();
        assert_eq!(r.tnf(), tnf::EMPTY);
    }

    #[test]
    fn truncated_messages_report_errors() {
        for cut in 1..IPHONE_TEXT.len() {
            let mut it = records(&IPHONE_TEXT[..cut]);
            assert_eq!(it.next(), Some(Err(Error::Truncated)), "cut at {}", cut);
            assert!(it.next().is_none());
        }
        assert!(records(&[]).next().is_none());
        // Long-record length overflowing the buffer.
        assert_eq!(
            records(&[0xc1, 0x01, 0xff, 0xff, 0xff, 0xff, b'T']).next(),
            Some(Err(Error::Truncated))
        );
    }

    #[test]
    fn malformed_well_known_payloads_decode_as_unknown() {
        // UTF-16 text record (status bit 7 set).
        let utf16 = [0xd1, 0x01, 0x05, b'T', 0x82, b'e', b'n', 0x00, b'a'];
        assert_eq!(records(&utf16).next().unwrap().unwrap().kind(), RecordKind::Unknown);
        // Language length larger than the payload.
        let bad_lang = [0xd1, 0x01, 0x02, b'T', 0x05, b'e'];
        assert_eq!(records(&bad_lang).next().unwrap().unwrap().kind(), RecordKind::Unknown);
        // Invalid UTF-8 in a URI.
        let bad_uri = [0xd1, 0x01, 0x03, b'U', 0x04, 0xff, 0xfe];
        assert_eq!(records(&bad_uri).next().unwrap().unwrap().kind(), RecordKind::Unknown);
        // Empty URI payload.
        let empty_uri = [0xd1, 0x01, 0x00, b'U'];
        assert_eq!(records(&empty_uri).next().unwrap().unwrap().kind(), RecordKind::Unknown);
    }

    #[test]
    fn builder_rejects_oversized_inputs() {
        let mut small = [0u8; 8];
        assert_eq!(
            build_uri(uri_prefix::HTTPS, "example.com", &mut small),
            Err(Error::BufferTooSmall)
        );
        let mut buf = [0u8; 128];
        let lang = core::str::from_utf8(&[b'a'; 64]).unwrap();
        assert_eq!(build_text(lang, "x", &mut buf), Err(Error::FieldTooLong));
    }

    #[test]
    fn chunked_and_missing_me_records_are_handled() {
        // First chunk of a Well-Known Text record (MB|CF|SR|TNF=1), missing ME.
        let chunk = [0xb1, 0x01, 0x05, b'T', 0x02, b'e', b'n', b'h', b'i'];
        let mut it = records(&chunk);
        let r = it.next().unwrap().unwrap();
        assert!(r.is_chunked());
        // Must not present a partial chunk as a complete Text record.
        assert_eq!(r.kind(), RecordKind::Unknown);
        // Reaching end of buffer without ME reports Truncated.
        assert_eq!(it.next(), Some(Err(Error::Truncated)));
        assert!(it.next().is_none());

        // Single record without ME reports Truncated after the record.
        let no_me = [0x91, 0x01, 0x02, b'U', 0x04, b'a'];
        let mut it = records(&no_me);
        assert!(it.next().unwrap().is_ok());
        assert_eq!(it.next(), Some(Err(Error::Truncated)));
        assert!(it.next().is_none());

        // CF and ME both set on one record is malformed.
        let cf_and_me = [0xf1, 0x01, 0x02, b'U', 0x04, b'a'];
        assert_eq!(records(&cf_and_me).next(), Some(Err(Error::Truncated)));

        // Properly terminated 2-chunk sequence: first CF=1, second TNF=UNCHANGED CF=0 ME=1.
        let two_chunks = [
            0xb1, 0x01, 0x02, b'T', 0x02, b'e', // chunk 1 (MB|CF|SR|WK)
            0x56, 0x00, 0x02, b'n', b'x', // chunk 2 (ME|SR|UNCHANGED)
        ];
        let mut it = records(&two_chunks);
        let c1 = it.next().unwrap().unwrap();
        assert!(c1.is_chunked() && c1.kind() == RecordKind::Unknown);
        let c2 = it.next().unwrap().unwrap();
        assert!(!c2.is_chunked() && c2.is_last() && c2.kind() == RecordKind::Unknown);
        assert!(it.next().is_none());

        // Non-UTF-8 MIME type decodes as Unknown; build_mime, len/is_empty, FieldTooLong.
        let bad_mime = [0xd2, 0x02, 0x01, 0xff, 0xfe, 0x42];
        assert_eq!(records(&bad_mime).next().unwrap().unwrap().kind(), RecordKind::Unknown);

        let mut buf = [0u8; 64];
        let mut b = MessageBuilder::new(&mut buf);
        assert!(b.is_empty() && b.len() == 0);
        assert_eq!(
            b.record(tnf::EXTERNAL, &[b'a'; 256], &[], &[]),
            Err(Error::FieldTooLong)
        );
        assert_eq!(
            b.record(tnf::EXTERNAL, b"x", &[b'i'; 256], &[]),
            Err(Error::FieldTooLong)
        );
        let n = build_mime("application/octet-stream", &[1, 2], &mut buf).unwrap();
        assert!(n > 0);
    }
}
