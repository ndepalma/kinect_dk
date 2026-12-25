//! Whole-frame depth engine (port of `pipeline.c`).

use crate::calib::{Blob, GlobalTemp, SpatialTemp};
use crate::mode::{MODULATION_FREQ_10KHZ, ModeInfo};
use crate::stages::{self, AB_SCALE, DemodBasis, FilterParams, FilterScratch};
use crate::wire::{self, Footer};
use crate::{DepthError, Result};
use k4a_proto::DepthMode;

/// Passive-IR samples are signed counts: negatives clamp to 0, saturation reads 32767.
pub const PASSIVE_IR_MAX: u16 = 32767;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DepthOptions {
    /// Joint-bilateral phase smoothing before unwrapping (keeps wrong-wrap rate low).
    pub enable_filter: bool,
    /// Zero depth at pixels the filter judged to straddle an edge. Needs `enable_filter`.
    pub enable_edge_mask: bool,
}

impl Default for DepthOptions {
    fn default() -> Self {
        Self { enable_filter: true, enable_edge_mask: true }
    }
}

struct FrequencyCal {
    captures: [GlobalTemp; 3],
    spatial: SpatialTemp,
    p0: Vec<f32>,
}

/// Per-mode depth engine: create once per stream (it precomputes calibration
/// tables and the lens cos-map), then call [`process`](Self::process) per capture.
pub struct DepthEngine {
    info: ModeInfo,
    options: DepthOptions,
    binning_shift: u32,
    freq: Vec<FrequencyCal>, // empty for passive IR
    filter: Option<FilterParams>,
    cos_map: Vec<f64>,
    // reusable buffers
    taps: [Vec<i32>; 3],
    invalid: Vec<u8>,
    r: Vec<f64>,
    im: Vec<f64>,
    amplitude: Vec<f64>,
    amplitude_sum: Vec<f64>,
    phase: [Vec<f64>; 3],
    scratch: FilterScratch,
}

impl DepthEngine {
    /// Build an engine from the device's NV calibration blob (ignored for passive IR).
    pub fn new(blob: &[u8], mode: DepthMode, options: DepthOptions) -> Result<Self> {
        let info = ModeInfo::of(mode);
        let n = (info.width * info.height) as usize;
        let mut e = Self {
            info,
            options,
            binning_shift: if info.host_bin == 2 { 2 } else { 0 },
            freq: Vec::new(),
            filter: FilterParams::for_mode(mode),
            cos_map: Vec::new(),
            taps: Default::default(),
            invalid: vec![0; n],
            r: Vec::new(),
            im: Vec::new(),
            amplitude: Vec::new(),
            amplitude_sum: Vec::new(),
            phase: Default::default(),
            scratch: FilterScratch::default(),
        };
        let Some(cal_mode) = info.calibration_mode else { return Ok(e) };

        let blob = Blob::new(blob)?;
        let geometry = blob.geometry()?;
        let (w, h) = (info.width as u16, info.height as u16);
        let mut offsets = None;
        for f in 0..3u8 {
            let spatial = blob.spatial_temp(cal_mode, f)?;
            if spatial.n_rows != h || spatial.n_cols != w {
                return Err(DepthError::Calibration("SPATIAL_TEMP grid does not match mode"));
            }
            if spatial.frequency_raw_10khz as u32 != MODULATION_FREQ_10KHZ[f as usize] {
                return Err(DepthError::Calibration("SPATIAL_TEMP frequency does not match"));
            }
            // One cos-map serves all three frequencies, so their windows must agree.
            let o = (spatial.offset_cols, spatial.offset_rows);
            if *offsets.get_or_insert(o) != o {
                return Err(DepthError::Calibration("frequencies disagree on depth window offset"));
            }
            let caps = blob.global_temp(cal_mode, f)?;
            let captures: [GlobalTemp; 3] =
                caps.try_into().map_err(|_| DepthError::Calibration("need exactly one GLOBAL_TEMP capture per tap"))?;
            let p0 = blob.p0_table(cal_mode, f)?;
            if p0.n_rows != h || p0.n_cols != w {
                return Err(DepthError::Calibration("P0 grid does not match mode"));
            }
            e.freq.push(FrequencyCal { captures, spatial, p0: p0.phase_rad });
        }
        let (ox, oy) = offsets.expect("three frequencies loaded");
        e.cos_map = stages::lens_cos_map(&geometry, (ox as u32, oy as u32), info.grid_bin, (info.width, info.height))?;
        for v in [&mut e.r, &mut e.im, &mut e.amplitude, &mut e.amplitude_sum] {
            *v = vec![0.0; n];
        }
        e.phase = std::array::from_fn(|_| vec![0.0; n]);
        Ok(e)
    }

    pub fn mode_info(&self) -> &ModeInfo {
        &self.info
    }

    pub fn pixel_count(&self) -> usize {
        (self.info.width * self.info.height) as usize
    }

    fn load_tap(&mut self, raw: &[u8], f: u32, t: usize) -> Result<()> {
        let p = wire::decode_plane(&self.info, raw, f, t as u32)?;
        for (inv, &s) in self.invalid.iter_mut().zip(&p.saturated) {
            *inv |= s;
        }
        self.taps[t] = p.samples;
        Ok(())
    }

    /// Decode one raw capture. Depth (mm) and IR are `width × height` u16
    /// row-major. Returns the frame footer (timestamp, temperatures).
    ///
    /// For passive IR, `depth_mm` must be `None`.
    pub fn process(&mut self, raw: &[u8], depth_mm: Option<&mut [u16]>, ir: Option<&mut [u16]>) -> Result<Footer> {
        let n = self.pixel_count();
        if depth_mm.as_ref().is_some_and(|d| d.len() < n) || ir.as_ref().is_some_and(|d| d.len() < n) {
            return Err(DepthError::Arg("output buffer smaller than frame"));
        }
        if depth_mm.is_none() && ir.is_none() {
            return Err(DepthError::Arg("no output requested"));
        }
        let footer = wire::footer(&self.info, raw);
        self.invalid.fill(0);

        if self.info.calibration_mode.is_none() {
            if depth_mm.is_some() {
                return Err(DepthError::Arg("passive IR has no depth"));
            }
            self.load_tap(raw, 0, 0)?;
            let out = ir.expect("checked above");
            for ((o, &inv), &s) in out[..n].iter_mut().zip(&self.invalid).zip(&self.taps[0]) {
                *o = if inv != 0 { PASSIVE_IR_MAX } else { to_u16(s as f64, PASSIVE_IR_MAX as f64) };
            }
            // Passive frames may lack a ToF footer layout; report what we can.
            return footer.or(Ok(Footer {
                center_of_exposure_ticks: 0,
                sensor_temp_c: f32::NAN,
                laser_temp0_c: f32::NAN,
                laser_temp1_c: f32::NAN,
                usb_sof_tick: 0,
            }));
        }

        let temps = footer?;
        self.amplitude_sum.fill(0.0);
        let dims = (self.info.width, self.info.height);
        for f in 0..3usize {
            for t in 0..3 {
                self.load_tap(raw, f as u32, t)?;
            }
            let cal = &self.freq[f];
            let gain = cal.captures.each_ref().map(|c| stages::temp_poly(&c.amplitude_coeff, &temps));
            let off = cal.captures.each_ref().map(|c| stages::temp_poly(&c.phase_coeff, &temps));
            let basis: DemodBasis = stages::demod_basis(&gain, &off, self.binning_shift)?;
            stages::demodulate(
                &basis,
                [&self.taps[0], &self.taps[1], &self.taps[2]],
                &mut self.r[..n],
                &mut self.im[..n],
            );
            stages::calibrate(
                &cal.spatial,
                &cal.p0,
                temps.sensor_temp_c as f64,
                dims,
                &self.r,
                &self.im,
                &mut self.phase[f],
                &mut self.amplitude,
            )?;
            if self.options.enable_filter
                && let Some(fp) = &self.filter
            {
                let inv = self.options.enable_edge_mask.then_some(&mut self.invalid[..]);
                stages::filter(fp, &mut self.phase[f], &self.amplitude, dims, inv, &mut self.scratch)?;
            }
            for (s, a) in self.amplitude_sum.iter_mut().zip(&self.amplitude) {
                *s += a;
            }
        }

        let radial = &mut self.r;
        stages::unwrap([&self.phase[0], &self.phase[1], &self.phase[2]], &MODULATION_FREQ_10KHZ, radial)?;
        stages::project(radial, &self.cos_map);

        if let Some(d) = depth_mm {
            for ((o, &inv), &r) in d[..n].iter_mut().zip(&self.invalid).zip(radial.iter()) {
                *o = if inv != 0 { 0 } else { to_u16(r, 65535.0) };
            }
        }
        if let Some(out) = ir {
            for (o, &a) in out[..n].iter_mut().zip(&self.amplitude_sum) {
                *o = to_u16(a / 3.0 * AB_SCALE, 65535.0);
            }
        }
        Ok(temps)
    }
}

/// Round half up and saturate; non-positive (and NaN) → 0.
#[allow(clippy::neg_cmp_op_on_partial_ord)] // NaN must map to 0
fn to_u16(v: f64, max: f64) -> u16 {
    if !(v > 0.0) {
        return 0;
    }
    let r = (v + 0.5).floor();
    if r >= max { max as u16 } else { r as u16 }
}
