//! Shared helpers for differential tests: deterministic PRNG and synthetic
//! calibration blobs / raw frames.
#![allow(dead_code)]

use k4a::depth::calib;
use k4a::depth::mode::{FRAME_FOOTER_BYTES, MODULATION_FREQ_10KHZ, ModeInfo};

/// xorshift64*: deterministic, dependency-free.
pub struct Rng(pub u64);
impl Rng {
    pub fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in [lo, hi).
    pub fn f(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * ((self.next() >> 40) as f32 / (1u64 << 24) as f32)
    }
    pub fn d(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * ((self.next() >> 11) as f64 / (1u64 << 53) as f64)
    }
    pub fn fill(&mut self, buf: &mut [u8]) {
        for c in buf.chunks_mut(8) {
            let v = self.next().to_le_bytes();
            c.copy_from_slice(&v[..c.len()]);
        }
    }
}

pub struct BlobBuilder {
    pub bytes: Vec<u8>,
}

impl BlobBuilder {
    pub fn new() -> Self {
        let mut bytes = vec![0u8; 16];
        bytes[7] = 16; // chain starts right after the file header
        Self { bytes }
    }
    /// Append a block; `body` is the bytes after the 24-byte info record.
    pub fn block(&mut self, id: u8, version: u8, body: &[u8]) -> &mut Self {
        let size = (24 + body.len()) as u32;
        let mut info = [0u8; 24];
        info[0] = id;
        info[1] = version;
        info[4..8].copy_from_slice(&size.to_le_bytes());
        self.bytes.extend(info);
        self.bytes.extend(body);
        self
    }
}

/// Body bytes for a block, addressed with block-relative offsets (≥ 24).
pub struct Body(pub Vec<u8>);
impl Body {
    pub fn new(total_block_size: usize) -> Self {
        Self(vec![0; total_block_size - 24])
    }
    pub fn u8(&mut self, off: usize, v: u8) -> &mut Self {
        self.0[off - 24] = v;
        self
    }
    pub fn u16(&mut self, off: usize, v: u16) -> &mut Self {
        self.0[off - 24..off - 22].copy_from_slice(&v.to_le_bytes());
        self
    }
    pub fn i16(&mut self, off: usize, v: i16) -> &mut Self {
        self.u16(off, v as u16)
    }
    pub fn f32(&mut self, off: usize, v: f32) -> &mut Self {
        self.0[off - 24..off - 20].copy_from_slice(&v.to_le_bytes());
        self
    }
}

/// Azure-Kinect-like depth lens on the 1024×1024 calibration grid.
pub const LENS: [f32; 14] = [504.2, 504.4, 511.3, 514.9, 0.0, 0.0, 3.3, 2.2, 0.12, 3.6, 3.3, 0.6, 2.1e-5, -4.0e-5];

pub fn geometric_block(params: &[f32; 14]) -> Body {
    let mut b = Body::new(96);
    b.u16(0x18, 1024).u16(0x1a, 1024);
    for (i, v) in params.iter().enumerate() {
        b.f32(0x28 + i * 4, *v);
    }
    b
}

/// Depth-window origin in calibrated sensor pixels (output-grid units).
pub fn window_offset(info: &ModeInfo) -> (u16, u16) {
    let fit = |out: u32| ((1024 / info.grid_bin - out) / 2) as u16;
    (fit(info.width), fit(info.height))
}

/// A complete, self-consistent blob for one ToF mode.
pub fn realistic_blob(info: &ModeInfo, seed: u64) -> Vec<u8> {
    let mut r = Rng(seed);
    let cm = info.calibration_mode.expect("ToF mode");
    let (w, h) = (info.width as u16, info.height as u16);
    let (ox, oy) = window_offset(info);
    let mut bb = BlobBuilder::new();
    bb.block(calib::BLOCK_GEOMETRIC, 3, &geometric_block(&LENS).0);
    for f in 0..3u8 {
        for cap in [1u8, 2, 0] {
            let mut b = Body::new(96);
            b.u8(0x18, cm).u8(0x19, f).u8(0x1a, cap);
            b.f32(0x20, 1.0 + r.f(-0.05, 0.05)); // gain ≈ 1
            b.f32(0x40, r.f(-0.3, 0.3)); // phase offset (rad)
            for i in 1..8 {
                b.f32(0x20 + i * 4, r.f(-0.02, 0.02)).f32(0x40 + i * 4, r.f(-0.02, 0.02));
            }
            bb.block(calib::BLOCK_GLOBAL_TEMP, 1, &b.0);
        }
        let mut s = Body::new(0x90 + 2 * w as usize);
        s.u8(0x18, cm).u8(0x19, f).u16(0x1a, MODULATION_FREQ_10KHZ[f as usize] as u16);
        s.u16(0x20, h).u16(0x22, w).u16(0x24, oy).u16(0x26, ox);
        for i in 0..4 {
            s.f32(0x48 + i * 4, r.f(-0.05, 0.05));
        }
        for i in 0..10 {
            s.f32(0x58 + i * 4, r.f(-0.05, 0.05));
        }
        s.f32(0x80, 30.0);
        bb.block(calib::BLOCK_SPATIAL_TEMP, 1, &s.0);

        let mut p = Body::new(0x30 + 4 * (h as usize + 3 * w as usize));
        p.u8(0x18, cm).u8(0x19, f + 1).u16(0x1a, MODULATION_FREQ_10KHZ[f as usize] as u16);
        p.u8(0x1e, 1).u8(0x1f, 3).u16(0x28, h).u16(0x2a, w);
        for i in 0..(h as usize + 3 * w as usize) {
            p.f32(0x30 + i * 4, r.f(-0.5, 0.5));
        }
        bb.block(calib::BLOCK_P0_TABLE, 1, &p.0);
    }
    bb.bytes
}

/// Random raw capture with a valid footer (sensor ≈ 41 °C, lasers ≈ 38–39 °C).
pub fn random_frame(info: &ModeInfo, seed: u64) -> Vec<u8> {
    let mut raw = vec![0u8; info.raw_frame_bytes + 512]; // + USB-style padding
    Rng(seed).fill(&mut raw);
    let f = info.raw_frame_bytes - FRAME_FOOTER_BYTES;
    raw[f..f + 4].copy_from_slice(b"MRMF");
    raw[f + 8..f + 16].copy_from_slice(&123_456_789u64.to_le_bytes());
    raw[f + 16..f + 20].copy_from_slice(&41.5f32.to_le_bytes());
    raw[f + 20..f + 24].copy_from_slice(&38.25f32.to_le_bytes());
    raw[f + 28..f + 32].copy_from_slice(&39.0f32.to_le_bytes());
    raw
}
