//! Raw capture layout and sample unpacking (port of `wire/*.c`).
//!
//! A raw capture is `plane_count` equal-sized planes followed by a 40-byte footer.
//! Plane `freq * 3 + tap` = fixed header (uninterpreted) + body of packed samples.

use crate::depth::mode::{FRAME_FOOTER_BYTES, ModeInfo, WireFormat};
use crate::depth::{DepthError, Result};

/// Decoded samples for one plane plus a per-sample saturation flag.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Plane {
    pub samples: Vec<i32>,
    /// 1 where the sensor reported saturation (sample value is then 0 / unusable).
    pub saturated: Vec<u8>,
}

/// Borrow the body of plane (`freq`, `tap`). `raw` may be longer than the mode's
/// raw size (e.g. USB padding); only the declared size is addressed.
pub fn plane_body<'a>(info: &ModeInfo, raw: &'a [u8], freq: u32, tap: u32) -> Result<&'a [u8]> {
    check_len(info, raw)?;
    if tap >= 3 || freq >= 3 {
        return Err(DepthError::Arg("frequency index and tap must be < 3"));
    }
    let index = (freq * 3 + tap) as usize;
    if index >= info.plane_count as usize {
        return Err(DepthError::Arg("plane index beyond mode's plane count"));
    }
    let plane = info.plane_bytes();
    let header = info.wire_format.plane_header_bytes();
    if plane <= header {
        return Err(DepthError::Frame("plane smaller than its header"));
    }
    let start = index * plane + header;
    Ok(&raw[start..start + plane - header])
}

/// Temperatures from the frame footer, in °C. These drive the calibration
/// temperature model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Footer {
    /// Device timestamp at the centre of exposure, in 90 kHz ticks.
    pub center_of_exposure_ticks: u64,
    pub sensor_temp_c: f32,
    pub laser_temp0_c: f32,
    pub laser_temp1_c: f32,
    /// USB start-of-frame tick.
    pub usb_sof_tick: u64,
}

/// Parse the trailing footer (`MRMF` magic). A missing magic means the buffer
/// is misaligned, so it is an error rather than garbage temperatures.
///
/// Layout (offsets from footer start): +0 "MRMF", +4 payload size u16,
/// +6 version u16, +8 centre of exposure u64, +16 sensor temp f32,
/// +20 laser temp 0 f32, +24 unidentified f32, +28 laser temp 1 f32, +32 USB SOF u64.
pub fn footer(info: &ModeInfo, raw: &[u8]) -> Result<Footer> {
    check_len(info, raw)?;
    let f = &raw[info.raw_frame_bytes - FRAME_FOOTER_BYTES..info.raw_frame_bytes];
    if &f[0..4] != b"MRMF" {
        return Err(DepthError::Frame("footer magic is not MRMF"));
    }
    let f32_at = |o: usize| f32::from_le_bytes(f[o..o + 4].try_into().unwrap());
    let u64_at = |o: usize| u64::from_le_bytes(f[o..o + 8].try_into().unwrap());
    Ok(Footer {
        center_of_exposure_ticks: u64_at(8),
        sensor_temp_c: f32_at(16),
        laser_temp0_c: f32_at(20),
        laser_temp1_c: f32_at(28),
        usb_sof_tick: u64_at(32),
    })
}

fn check_len(info: &ModeInfo, raw: &[u8]) -> Result<()> {
    if raw.len() < info.raw_frame_bytes {
        Err(DepthError::FrameTooShort { need: info.raw_frame_bytes, got: raw.len() })
    } else {
        Ok(())
    }
}

/// 11-bit sign-magnitude compact float: bit 10 sign, bits 9:7 exponent,
/// bits 6:0 mantissa. Exponent 0 → mantissa is the magnitude; otherwise the
/// implicit leading 1 (128) is restored and shifted by exponent − 1.
/// Code 1024 (negative zero) is the saturation sentinel.
#[inline]
fn decode_11bit(code: u32) -> (i32, bool) {
    let sign = (code >> 10) & 1;
    let exponent = (code >> 7) & 7;
    let mantissa = code & 127;
    let mag = if exponent > 0 { (128 + mantissa) << (exponent - 1) } else { mantissa } as i32;
    (if sign != 0 { -mag } else { mag }, code == 1024)
}

/// 8-bit variant: bit 7 sign, bits 6:4 exponent, bits 3:0 mantissa, implicit 16.
/// Byte 0x80 is the saturation sentinel.
#[inline]
fn decode_8bit(code: u8) -> (i32, bool) {
    let c = code as u32;
    let (sign, exponent, mantissa) = ((c >> 7) & 1, (c >> 4) & 7, c & 15);
    let mag = if exponent > 0 { (16 + mantissa) << (exponent - 1) } else { mantissa } as i32;
    (if sign != 0 { -mag } else { mag }, code == 0x80)
}

/// Decode an E12 plane body: 5 samples per 8 bytes.
///
/// Lanes 0..3 take their high 8 bits from successive bytes of word0 and their
/// low 4 bits from successive nibbles of word1 starting at bit 8. Lane 4 takes
/// its high 8 bits from word1's low byte and low 4 bits from word1 bits 27:24.
pub fn decode_e12(body: &[u8]) -> Result<Plane> {
    if !body.len().is_multiple_of(8) {
        return Err(DepthError::Frame("E12 body is not a multiple of 8 bytes"));
    }
    let n = body.len() / 8 * 5;
    let mut out = Plane { samples: Vec::with_capacity(n), saturated: Vec::with_capacity(n) };
    for g in body.chunks_exact(8) {
        let w0 = u32::from_le_bytes([g[0], g[1], g[2], g[3]]);
        let w1 = u32::from_le_bytes([g[4], g[5], g[6], g[7]]);
        let codes = [
            ((w0 & 0xff) << 4) | ((w1 >> 8) & 0xf),
            (((w0 >> 8) & 0xff) << 4) | ((w1 >> 12) & 0xf),
            (((w0 >> 16) & 0xff) << 4) | ((w1 >> 16) & 0xf),
            (((w0 >> 24) & 0xff) << 4) | ((w1 >> 20) & 0xf),
            ((w1 & 0xff) << 4) | ((w1 >> 24) & 0xf),
        ];
        for c in codes {
            let (v, s) = decode_11bit(c);
            out.samples.push(v);
            out.saturated.push(s as u8);
        }
    }
    Ok(out)
}

/// Decode an E8 DPCM plane body: each byte is a residual against the
/// reconstructed sample one row above; row 0 is the seed. A saturated byte
/// contributes 0 and its flag applies to that sample only.
pub fn decode_e8_dpcm(body: &[u8], width: u32) -> Result<Plane> {
    let w = width as usize;
    if w == 0 {
        return Err(DepthError::Arg("width must be nonzero"));
    }
    if !body.len().is_multiple_of(w) {
        return Err(DepthError::Frame("E8 body is not a whole number of rows"));
    }
    let (mut samples, saturated): (Vec<i32>, Vec<u8>) = body
        .iter()
        .map(|&b| {
            let (v, s) = decode_8bit(b);
            (v, s as u8)
        })
        .unzip();
    for i in w..samples.len() {
        samples[i] = samples[i].wrapping_add(samples[i - w]);
    }
    Ok(Plane { samples, saturated })
}

/// Sum each 2×2 block (NFOV binned). Summing, not averaging: the ×4 gain is
/// removed later by the demodulation basis. A binned sample is saturated if any
/// contributor was.
pub fn bin_2x2(p: &Plane, width: u32, height: u32) -> Result<Plane> {
    let (w, h) = (width as usize, height as usize);
    if w == 0 || h == 0 || w % 2 != 0 || h % 2 != 0 {
        return Err(DepthError::Arg("binning needs even, nonzero dimensions"));
    }
    if p.samples.len() < w * h || p.saturated.len() < w * h {
        return Err(DepthError::Arg("plane smaller than width × height"));
    }
    let (ow, oh) = (w / 2, h / 2);
    let mut out = Plane { samples: vec![0; ow * oh], saturated: vec![0; ow * oh] };
    for r in 0..oh {
        let (t, b) = (2 * r * w, (2 * r + 1) * w);
        for c in 0..ow {
            let l = 2 * c;
            let s = &p.samples;
            out.samples[r * ow + c] =
                s[t + l].wrapping_add(s[t + l + 1]).wrapping_add(s[b + l]).wrapping_add(s[b + l + 1]);
            let f = &p.saturated;
            out.saturated[r * ow + c] = (f[t + l] | f[t + l + 1] | f[b + l] | f[b + l + 1] != 0) as u8;
        }
    }
    Ok(out)
}

/// Decode plane (`freq`, `tap`) of a raw capture onto the mode's output grid,
/// trimming E12 group padding and applying host binning where the mode needs it.
pub fn decode_plane(info: &ModeInfo, raw: &[u8], freq: u32, tap: u32) -> Result<Plane> {
    let body = plane_body(info, raw, freq, tap)?;
    let mut p = match info.wire_format {
        WireFormat::E12 => decode_e12(body)?,
        WireFormat::E8Dpcm => decode_e8_dpcm(body, info.sensor_width)?,
    };
    let n = info.sensor_pixels();
    p.samples.truncate(n);
    p.saturated.truncate(n);
    if info.host_bin == 2 {
        p = bin_2x2(&p, info.sensor_width, info.sensor_height)?;
    }
    Ok(p)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compact_float_examples() {
        assert_eq!(decode_11bit(0), (0, false));
        assert_eq!(decode_11bit(127), (127, false)); // exponent 0: raw mantissa
        assert_eq!(decode_11bit(1 << 7), (128, false)); // exponent 1: implicit 1, no shift
        assert_eq!(decode_11bit((7 << 7) | 127), (255 << 6, false)); // max magnitude
        assert_eq!(decode_11bit(1024 | 5), (-5, false));
        assert_eq!(decode_11bit(1024), (0, true)); // saturation sentinel
        assert_eq!(decode_8bit(0x80), (0, true));
        assert_eq!(decode_8bit(0x7f), (31 << 6, false));
        assert_eq!(decode_8bit(0x85), (-5, false));
    }

    #[test]
    fn e8_dpcm_accumulates_down_columns() {
        // width 2: row0 = [1, 2], row1 residual [+3, -1] → [4, 1]
        let p = decode_e8_dpcm(&[1, 2, 3, 0x81], 2).unwrap();
        assert_eq!(p.samples, vec![1, 2, 4, 1]);
    }
}
