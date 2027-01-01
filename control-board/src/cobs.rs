//! Consistent Overhead Byte Stuffing (COBS).
//!
//! Encoded frames contain no zero bytes, so a single 0x00 delimits frames on a
//! byte stream. The delimiter is not written by `encode` or expected by
//! `decode`; the caller appends or strips it.
//!
//! Pure functions with no target dependencies, so they can be tested on a host.

/// Worst-case encoded length of `len` source bytes, without the delimiter.
pub const fn max_encoded_len(len: usize) -> usize {
    len + len / 254 + 1
}

/// Encodes `src` into `dst`, returning the encoded length, or None if `dst` is
/// shorter than `max_encoded_len(src.len())`.
pub fn encode(src: &[u8], dst: &mut [u8]) -> Option<usize> {
    if dst.len() < max_encoded_len(src.len()) {
        return None;
    }

    let mut code_idx = 0;
    let mut code: u8 = 1;
    let mut out = 1;

    for &byte in src {
        if byte == 0 {
            dst[code_idx] = code;
            code_idx = out;
            out += 1;
            code = 1;
        } else {
            dst[out] = byte;
            out += 1;
            code += 1;
            if code == 0xFF {
                dst[code_idx] = code;
                code_idx = out;
                out += 1;
                code = 1;
            }
        }
    }
    dst[code_idx] = code;

    Some(out)
}

/// Decodes one frame (without its delimiter) into `dst`, returning the decoded
/// length, or None if the frame is malformed (a zero byte, or a code that
/// runs past the end) or does not fit in `dst`.
pub fn decode(src: &[u8], dst: &mut [u8]) -> Option<usize> {
    let mut i = 0;
    let mut out = 0;

    while i < src.len() {
        let code = src[i];
        if code == 0 {
            return None;
        }
        i += 1;

        for _ in 1..code {
            if i >= src.len() || out >= dst.len() {
                return None;
            }
            let byte = src[i];
            if byte == 0 {
                return None;
            }
            dst[out] = byte;
            out += 1;
            i += 1;
        }

        // every group except a full (0xFF) one and the last implies a zero
        if code != 0xFF && i < src.len() {
            if out >= dst.len() {
                return None;
            }
            dst[out] = 0;
            out += 1;
        }
    }

    Some(out)
}
