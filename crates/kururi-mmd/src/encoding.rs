use encoding_rs::SHIFT_JIS;

use crate::error::{MmdError, Result};
use crate::pmx::PmxTextEncoding;

/// Decodes a NUL-terminated fixed-size Shift_JIS / CP932 byte buffer into a UTF-8 `String`.
pub fn decode_fixed_sjis(bytes: &[u8]) -> String {
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    let (cow, _, _) = SHIFT_JIS.decode(&bytes[..end]);
    cow.into_owned()
}

/// Encodes a UTF-8 string into a fixed-size NUL-padded Shift_JIS buffer.
///
/// Guarantees truncation only occurs at UTF-8 character boundaries so no partial
/// multi-byte Shift_JIS sequence is written.
pub fn encode_fixed_sjis<const N: usize>(text: &str) -> [u8; N] {
    let mut out = [0u8; N];
    let mut written = 0usize;
    for ch in text.chars() {
        let mut utf8_buf = [0u8; 4];
        let ch_str = ch.encode_utf8(&mut utf8_buf);
        let (encoded, _, _) = SHIFT_JIS.encode(ch_str);
        if written + encoded.len() > N {
            break;
        }
        out[written..written + encoded.len()].copy_from_slice(&encoded);
        written += encoded.len();
    }
    out
}

/// Decodes PMX variable-length string bytes using either UTF-16LE or UTF-8.
pub fn decode_pmx_text(bytes: &[u8], encoding: PmxTextEncoding, offset: u64) -> Result<String> {
    match encoding {
        PmxTextEncoding::Utf16Le => {
            if !bytes.len().is_multiple_of(2) {
                return Err(MmdError::Encoding {
                    encoding: "UTF-16LE",
                    offset,
                });
            }
            let units: Vec<u16> = bytes
                .as_chunks::<2>()
                .0
                .iter()
                .map(|&[lo, hi]| u16::from_le_bytes([lo, hi]))
                .collect();
            Ok(String::from_utf16_lossy(&units))
        }
        PmxTextEncoding::Utf8 => Ok(String::from_utf8_lossy(bytes).into_owned()),
    }
}

/// Auto-detects UTF-8 (with or without BOM) vs Shift_JIS for text files such as `.vpd` or `.csv`.
pub fn decode_text_auto(bytes: &[u8]) -> String {
    let stripped = bytes.strip_prefix(&[0xEF, 0xBB, 0xBF]).unwrap_or(bytes);
    if let Ok(s) = std::str::from_utf8(stripped) {
        return s.to_owned();
    }
    let (cow, _, _) = SHIFT_JIS.decode(bytes);
    cow.into_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sjis_roundtrip_and_safe_truncation() {
        let buf = encode_fixed_sjis::<15>("左足ＩＫ");
        assert_eq!(decode_fixed_sjis(&buf), "左足ＩＫ");

        // 8 Japanese chars = 16 bytes in Shift_JIS; truncating to 15 must fit 7 chars cleanly.
        let long = "あいうえおかきく";
        let truncated = encode_fixed_sjis::<15>(long);
        assert_eq!(decode_fixed_sjis(&truncated), "あいうえおかき");
        assert_eq!(truncated[14], 0);
    }

    #[test]
    fn auto_detect_utf8_and_sjis() {
        let utf8 = "センター".as_bytes();
        assert_eq!(decode_text_auto(utf8), "センター");

        let (sjis, _, _) = SHIFT_JIS.encode("左ひじ");
        assert_eq!(decode_text_auto(&sjis), "左ひじ");
    }
}
