//! Depth-engine calibration blob (NV tag 2) parsing (port of `calib/blob.c`,
//! `calib/p0_table.c`).
//!
//! The blob is a 16-byte file header followed by a chain of self-sizing blocks.
//! Every block starts with a 24-byte info record
//! (`id:u8 version:u8 calib_ver:u16 size:u32 checksum:u64 date…`); `size`
//! includes that record. **All offsets below are relative to the block start.**

use crate::depth::{DepthError, Result};

pub const BLOCK_GEOMETRIC: u8 = 71;
pub const BLOCK_P0_TABLE: u8 = 80;
pub const BLOCK_SPATIAL_TEMP: u8 = 83;
pub const BLOCK_GLOBAL_TEMP: u8 = 84;
/// Per-mode field-of-view mask: one inclusive `[first, last]` column range per output row.
pub const BLOCK_FOV_MASK: u8 = 70;

/// At most three captures share one (mode, frequency) temperature key.
pub const MAX_TEMP_CAPTURES: usize = 3;

const FILE_HEADER_BYTES: usize = 16;
const CHAIN_START_OFF: usize = 7;
const BLOCK_INFO_BYTES: usize = 24;
const BLOCK_VERSION_OFF: usize = 1;
const BLOCK_SIZE_OFF: usize = 4;

const GEOM_VERSION: u8 = 3;
const GEOM_BYTES: u32 = 96;
const GEOM_WIDTH_OFF: usize = 0x18;
const GEOM_HEIGHT_OFF: usize = 0x1a;
const GEOM_PARAMS_OFF: usize = 0x28;

const GLOBAL_BYTES: u32 = 96;
const GLOBAL_MODE_OFF: usize = 0x18;
const GLOBAL_FREQ_OFF: usize = 0x19;
const GLOBAL_CAPTURE_OFF: usize = 0x1a;
const GLOBAL_AMP_OFF: usize = 0x20;
const GLOBAL_PHASE_OFF: usize = 0x40;

const SPATIAL_MODE_OFF: usize = 0x18;
const SPATIAL_FREQ_IDX_OFF: usize = 0x19;
const SPATIAL_FREQ_OFF: usize = 0x1a;
const SPATIAL_N_ROWS_OFF: usize = 0x20;
const SPATIAL_N_COLS_OFF: usize = 0x22;
const SPATIAL_OFFSET_ROWS_OFF: usize = 0x24;
const SPATIAL_OFFSET_COLS_OFF: usize = 0x26;
const SPATIAL_ROW_COEFF_OFF: usize = 0x48;
const SPATIAL_COL_COEFF_OFF: usize = 0x58;
const SPATIAL_BASE_TEMP_OFF: usize = 0x80;
const SPATIAL_TABLE_OFF: usize = 0x90;

const FOV_MODE_OFF: usize = 0x18;
const FOV_HEIGHT_OFF: usize = 0x20;
const FOV_WIDTH_OFF: usize = 0x22;
const FOV_ROWS_OFF: usize = 0x28;
/// Row range value meaning "no valid pixel in this row".
const FOV_ROW_EMPTY: u16 = 0xFFFF;

const P0_MODE_OFF: usize = 0x18;
const P0_FREQ_IDX_OFF: usize = 0x19; // 1-based on disk, unlike every other block
const P0_FREQ_OFF: usize = 0x1a;
const P0_N_ROW_COEFFS_OFF: usize = 0x1e;
const P0_N_COL_COEFFS_OFF: usize = 0x1f;
const P0_N_ROWS_OFF: usize = 0x28;
const P0_N_COLS_OFF: usize = 0x2a;
const P0_COEFFS_OFF: usize = 0x30;

fn u8_at(b: &[u8], o: usize) -> u8 {
    b[o]
}
fn u16_at(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}
fn i16_at(b: &[u8], o: usize) -> i16 {
    u16_at(b, o) as i16
}
fn u32_at(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}
fn f32_at(b: &[u8], o: usize) -> f32 {
    f32::from_bits(u32_at(b, o))
}

/// Key to match a block by its per-mode bytes.
#[derive(Clone, Copy)]
struct Key {
    mode: u8,
    freq: u8,
    mode_off: usize,
    freq_off: usize,
}

/// A borrowed calibration blob with a validated chain start.
#[derive(Clone, Copy)]
pub struct Blob<'a> {
    bytes: &'a [u8],
    chain_start: usize,
}

impl<'a> Blob<'a> {
    pub fn new(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() < FILE_HEADER_BYTES {
            return Err(DepthError::Calibration("blob shorter than its file header"));
        }
        Ok(Self { bytes, chain_start: bytes[CHAIN_START_OFF] as usize })
    }

    pub fn bytes(&self) -> &'a [u8] {
        self.bytes
    }

    /// Iterate `(offset, id, size)` over the block chain, stopping (like the C)
    /// at a zero-size or overrunning block.
    pub fn blocks(&self) -> impl Iterator<Item = (usize, u8, u32)> + 'a {
        let b = self.bytes;
        let mut off = self.chain_start;
        std::iter::from_fn(move || {
            if off + BLOCK_INFO_BYTES > b.len() {
                return None;
            }
            let (id, size) = (b[off], u32_at(b, off + BLOCK_SIZE_OFF));
            if size == 0 || off + size as usize > b.len() {
                return None;
            }
            let here = off;
            off += size as usize;
            Some((here, id, size))
        })
    }

    /// `kinect_calib_find_block`, as an iterator over all matches in chain order.
    fn find(&self, id: u8, key: Option<Key>) -> impl Iterator<Item = (usize, u32)> + 'a {
        let b = self.bytes;
        self.blocks().filter_map(move |(off, bid, size)| {
            if bid != id {
                return None;
            }
            match key {
                None => Some((off, size)),
                Some(k) => {
                    let far = off + k.mode_off.max(k.freq_off);
                    (far < b.len() && b[off + k.mode_off] == k.mode && b[off + k.freq_off] == k.freq)
                        .then_some((off, size))
                }
            }
        })
    }

    pub fn geometry(&self) -> Result<Geometry> {
        let (off, size) =
            self.find(BLOCK_GEOMETRIC, None).next().ok_or(DepthError::Calibration("no GEOMETRIC block"))?;
        let b = self.bytes;
        // A later version adds a skew field that shifts every parameter; refuse rather than misparse.
        if b[off + BLOCK_VERSION_OFF] != GEOM_VERSION {
            return Err(DepthError::Unsupported("GEOMETRIC block version"));
        }
        if size != GEOM_BYTES {
            return Err(DepthError::Calibration("GEOMETRIC block size"));
        }
        let p = off + GEOM_PARAMS_OFF;
        let g = Geometry {
            fx: f32_at(b, p),
            fy: f32_at(b, p + 4),
            cx: f32_at(b, p + 8),
            cy: f32_at(b, p + 12),
            codx: f32_at(b, p + 16),
            cody: f32_at(b, p + 20),
            k: std::array::from_fn(|i| f32_at(b, p + 24 + i * 4)),
            p1: f32_at(b, p + 48),
            p2: f32_at(b, p + 52),
            calib_width: u16_at(b, off + GEOM_WIDTH_OFF),
            calib_height: u16_at(b, off + GEOM_HEIGHT_OFF),
        };
        // Negated comparisons on purpose: NaN focal lengths must fail too.
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        let implausible = !(g.fx > 1.0) || !(g.fy > 1.0);
        if implausible || g.calib_width == 0 || g.calib_height == 0 {
            return Err(DepthError::Calibration("implausible GEOMETRIC intrinsics"));
        }
        Ok(g)
    }

    /// All GLOBAL_TEMP blocks for (calibration mode, frequency index), sorted by capture number.
    pub fn global_temp(&self, calibration_mode: u8, freq: u8) -> Result<Vec<GlobalTemp>> {
        let key = Key { mode: calibration_mode, freq, mode_off: GLOBAL_MODE_OFF, freq_off: GLOBAL_FREQ_OFF };
        let b = self.bytes;
        let mut found = Vec::new();
        for (off, size) in self.find(BLOCK_GLOBAL_TEMP, Some(key)) {
            if found.len() == MAX_TEMP_CAPTURES {
                return Err(DepthError::Calibration("more GLOBAL_TEMP captures than any device has"));
            }
            if size < GLOBAL_BYTES {
                return Err(DepthError::Calibration("GLOBAL_TEMP block too small"));
            }
            found.push(GlobalTemp {
                mode: b[off + GLOBAL_MODE_OFF],
                frequency_index: b[off + GLOBAL_FREQ_OFF],
                capture_num: b[off + GLOBAL_CAPTURE_OFF],
                amplitude_coeff: std::array::from_fn(|i| f32_at(b, off + GLOBAL_AMP_OFF + i * 4)),
                phase_coeff: std::array::from_fn(|i| f32_at(b, off + GLOBAL_PHASE_OFF + i * 4)),
            });
        }
        if found.is_empty() {
            return Err(DepthError::Calibration("no GLOBAL_TEMP block for mode/frequency"));
        }
        found.sort_by_key(|g| g.capture_num); // stable, like the C insertion sort
        Ok(found)
    }

    pub fn spatial_temp(&self, calibration_mode: u8, freq: u8) -> Result<SpatialTemp> {
        let key = Key { mode: calibration_mode, freq, mode_off: SPATIAL_MODE_OFF, freq_off: SPATIAL_FREQ_IDX_OFF };
        let (off, size) = self
            .find(BLOCK_SPATIAL_TEMP, Some(key))
            .next()
            .ok_or(DepthError::Calibration("no SPATIAL_TEMP block for mode/frequency"))?;
        let b = self.bytes;
        if (size as usize) < SPATIAL_TABLE_OFF {
            return Err(DepthError::Calibration("SPATIAL_TEMP block too small"));
        }
        let n_cols = u16_at(b, off + SPATIAL_N_COLS_OFF);
        if size as usize - SPATIAL_TABLE_OFF != n_cols as usize * 2 {
            return Err(DepthError::Calibration("SPATIAL_TEMP size disagrees with n_cols"));
        }
        let t = off + SPATIAL_TABLE_OFF;
        Ok(SpatialTemp {
            mode: u8_at(b, off + SPATIAL_MODE_OFF),
            frequency_index: u8_at(b, off + SPATIAL_FREQ_IDX_OFF),
            frequency_raw_10khz: u16_at(b, off + SPATIAL_FREQ_OFF),
            n_rows: u16_at(b, off + SPATIAL_N_ROWS_OFF),
            n_cols,
            offset_rows: u16_at(b, off + SPATIAL_OFFSET_ROWS_OFF),
            offset_cols: u16_at(b, off + SPATIAL_OFFSET_COLS_OFF),
            row_temp_coeff: std::array::from_fn(|i| f32_at(b, off + SPATIAL_ROW_COEFF_OFF + i * 4)),
            column_temp_coeff: std::array::from_fn(|i| f32_at(b, off + SPATIAL_COL_COEFF_OFF + i * 4)),
            base_cal_temperature: std::array::from_fn(|i| f32_at(b, off + SPATIAL_BASE_TEMP_OFF + i * 4)),
            column_offsets: (0..n_cols as usize).map(|c| i16_at(b, t + c * 2)).collect(),
        })
    }

    /// The field-of-view mask for a calibration mode, if the blob has one.
    ///
    /// Microsoft's engine outputs nothing (depth or IR) outside it: the NFOV
    /// hexagon and the WFOV circle.
    pub fn fov_mask(&self, calibration_mode: u8) -> Result<Option<FovMask>> {
        let b = self.bytes;
        let Some((off, size)) = self
            .find(BLOCK_FOV_MASK, None)
            .find(|&(off, size)| size as usize > FOV_ROWS_OFF && b[off + FOV_MODE_OFF] == calibration_mode)
        else {
            return Ok(None);
        };
        let (height, width) = (u16_at(b, off + FOV_HEIGHT_OFF), u16_at(b, off + FOV_WIDTH_OFF));
        if size as usize != FOV_ROWS_OFF + 4 * height as usize {
            return Err(DepthError::Calibration("FOV mask block size disagrees with its height"));
        }
        let rows = (0..height as usize)
            .map(|r| {
                let o = off + FOV_ROWS_OFF + r * 4;
                let (first, last) = (u16_at(b, o), u16_at(b, o + 2));
                if first == FOV_ROW_EMPTY || last == FOV_ROW_EMPTY {
                    Ok(None)
                } else if first > last || last >= width {
                    Err(DepthError::Calibration("FOV mask row range out of bounds"))
                } else {
                    Ok(Some((first, last)))
                }
            })
            .collect::<Result<_>>()?;
        Ok(Some(FovMask { width, height, rows }))
    }

    /// Expand the P0 phase-offset table for (calibration mode, 0-based frequency index).
    pub fn p0_table(&self, calibration_mode: u8, freq: u8) -> Result<P0Table> {
        if freq > 2 {
            return Err(DepthError::Arg("frequency index > 2"));
        }
        let key = Key { mode: calibration_mode, freq: freq + 1, mode_off: P0_MODE_OFF, freq_off: P0_FREQ_IDX_OFF };
        let (off, size) = self
            .find(BLOCK_P0_TABLE, Some(key))
            .next()
            .ok_or(DepthError::Calibration("no P0 block for mode/frequency"))?;
        let b = self.bytes;
        if (size as usize) < P0_COEFFS_OFF {
            return Err(DepthError::Calibration("P0 block too small"));
        }
        if b[off + P0_N_ROW_COEFFS_OFF] != 1 || b[off + P0_N_COL_COEFFS_OFF] != 3 {
            return Err(DepthError::Unsupported("P0 coefficient shape"));
        }
        let (n_rows, n_cols) = (u16_at(b, off + P0_N_ROWS_OFF), u16_at(b, off + P0_N_COLS_OFF));
        if n_rows == 0 || n_cols == 0 {
            return Err(DepthError::Calibration("P0 table has an empty dimension"));
        }
        if size as usize != P0_COEFFS_OFF + 4 * (n_rows as usize + 3 * n_cols as usize) {
            return Err(DepthError::Calibration("P0 block size disagrees with its dimensions"));
        }
        let rows = off + P0_COEFFS_OFF;
        let cols = rows + n_rows as usize * 4;
        let phase_rad = expand_p0(n_rows, n_cols, |r| f32_at(b, rows + r * 4), |c, i| f32_at(b, cols + c * 12 + i * 4));
        Ok(P0Table {
            mode: b[off + P0_MODE_OFF],
            frequency_index: freq,
            frequency_raw_10khz: u16_at(b, off + P0_FREQ_OFF),
            n_rows,
            n_cols,
            phase_rad,
        })
    }
}

/// The P0 polynomial is evaluated in counts of a 16-bit modulus, not radians,
/// which is what makes the wrap meaningful.
fn expand_p0(n_rows: u16, n_cols: u16, row: impl Fn(usize) -> f32, col: impl Fn(usize, usize) -> f32) -> Vec<f32> {
    const YN_NORM: f64 = 0.5;
    const K_SCALE: f64 = 9.58738019107841e-05;
    const MODULUS: f64 = 65536.0;
    const FINAL_DIVISOR: f64 = 65535.0;
    const TWO_PI: f64 = std::f64::consts::TAU;
    let mut out = Vec::with_capacity(n_rows as usize * n_cols as usize);
    for r in 0..n_rows as usize {
        let yn = (r as f64 + YN_NORM) / n_rows as f64 - YN_NORM;
        let yn2 = yn * yn;
        let row_counts = row(r) as f64 / K_SCALE;
        for c in 0..n_cols as usize {
            let (a, b, cc) = (col(c, 0) as f64, col(c, 1) as f64, col(c, 2) as f64);
            let mut counts = (row_counts + (a * yn2 + b * yn + cc) / K_SCALE) % MODULUS; // C fmod
            if counts < 0.0 {
                counts += MODULUS;
            }
            let whole = (counts.round() as i64 as u32) & 0xffff; // llround: half away from zero
            out.push((whole as f64 * TWO_PI / FINAL_DIVISOR) as f32);
        }
    }
    out
}

/// Field-of-view mask (block 70) at a mode's output resolution.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FovMask {
    pub width: u16,
    pub height: u16,
    /// Inclusive valid column range per row; `None` = the whole row is outside.
    pub rows: Vec<Option<(u16, u16)>>,
}

impl FovMask {
    /// Row-major `width × height` map: 1 outside the field of view, 0 inside.
    pub fn outside_map(&self) -> Vec<u8> {
        let w = self.width as usize;
        let mut m = vec![1u8; w * self.height as usize];
        for (r, range) in self.rows.iter().enumerate() {
            if let Some((first, last)) = *range {
                m[r * w + first as usize..=r * w + last as usize].fill(0);
            }
        }
        m
    }
}

/// Pinhole + Brown–Conrady intrinsics on the calibration grid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Geometry {
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
    pub codx: f32,
    pub cody: f32,
    pub k: [f32; 6],
    pub p1: f32,
    pub p2: f32,
    pub calib_width: u16,
    pub calib_height: u16,
}

/// Whole-frame temperature correction for one capture.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlobalTemp {
    pub mode: u8,
    pub frequency_index: u8,
    pub capture_num: u8,
    pub amplitude_coeff: [f32; 8],
    pub phase_coeff: [f32; 8],
}

/// Per-row/column temperature correction.
#[derive(Debug, Clone, PartialEq)]
pub struct SpatialTemp {
    pub mode: u8,
    pub frequency_index: u8,
    pub frequency_raw_10khz: u16,
    pub n_rows: u16,
    pub n_cols: u16,
    pub offset_rows: u16,
    pub offset_cols: u16,
    /// Entries `[1]` and `[3]` are used.
    pub row_temp_coeff: [f32; 4],
    /// Entries [5..10] are a quartic c0..c4.
    pub column_temp_coeff: [f32; 10],
    pub base_cal_temperature: [f32; 3],
    pub column_offsets: Vec<i16>,
}

/// Per-pixel phase offsets in radians, row-major.
#[derive(Debug, Clone, PartialEq)]
pub struct P0Table {
    pub mode: u8,
    pub frequency_index: u8,
    pub frequency_raw_10khz: u16,
    pub n_rows: u16,
    pub n_cols: u16,
    pub phase_rad: Vec<f32>,
}
