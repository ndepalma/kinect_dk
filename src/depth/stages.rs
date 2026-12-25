//! The depth pipeline's individual stages (port of `stages/*.c`).
//!
//! Each stage is a pure function over caller-owned slices. Floating-point
//! expressions deliberately keep the reference's evaluation order so the
//! differential tests can compare bit-for-bit (the C oracle is built with
//! `-ffp-contract=off`; Rust never fuses multiply-adds).

use crate::depth::calib::{Geometry, SpatialTemp};
use crate::depth::wire::Footer;
use crate::depth::{DepthError, Result};
use crate::proto::DepthMode;
use rayon::prelude::*;
use std::f64::consts::TAU;

/// Pixels per parallel work item for flat (non-row) loops.
const PAR_CHUNK: usize = 4096;

/// Wrap an angle into [0, 2π). `%` is C `fmod`: negatives stay negative.
#[inline]
pub fn wrap_two_pi(angle: f64) -> f64 {
    let w = angle % TAU;
    if w < 0.0 { w + TAU } else { w }
}

// ------------------------------------------------------------------ demodulate

/// GLOBAL_TEMP polynomial coefficients are expressed against °C / 100.
pub const TEMP_POLY_SCALE: f64 = 0.01;
/// Tap t's reference waveform sits at −(offset + t·120°).
const TAP_STEP_RAD: f64 = TAU / 3.0;

/// Evaluate a GLOBAL_TEMP polynomial at this frame's temperatures. Coefficients:
/// constant, sensor linear, laser0 linear, laser1 linear, laser0², laser1², laser0³, laser1³.
pub fn temp_poly(c: &[f32; 8], t: &Footer) -> f64 {
    let s = t.sensor_temp_c as f64 * TEMP_POLY_SCALE;
    let a = t.laser_temp0_c as f64 * TEMP_POLY_SCALE;
    let b = t.laser_temp1_c as f64 * TEMP_POLY_SCALE;
    c[0] as f64
        + c[1] as f64 * s
        + c[2] as f64 * a
        + c[3] as f64 * b
        + c[4] as f64 * a * a
        + c[5] as f64 * b * b
        + c[6] as f64 * a * a * a
        + c[7] as f64 * b * b * b
}

/// Row-major 2×3 map from three taps to (R, I).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DemodBasis {
    pub r: [f64; 3],
    pub i: [f64; 3],
    /// The pseudo-inverse scale the basis was renormalised by. Microsoft's IR
    /// normalises every frequency by frequency 0's value instead of its own.
    pub ab_scale: f64,
}

/// Least-squares demodulation basis (renormalised pseudo-inverse) for one
/// frequency. `binning_shift` cancels the ×4 gain of host 2×2 summing.
pub fn demod_basis(gain: &[f64; 3], phase_off: &[f64; 3], binning_shift: u32) -> Result<DemodBasis> {
    let mut a = [[0.0f64; 2]; 3];
    for t in 0..3 {
        let rf = -(phase_off[t] + t as f64 * TAP_STEP_RAD);
        a[t] = [gain[t] * rf.cos(), gain[t] * rf.sin()];
    }
    let (mut m00, mut m01, mut m11) = (0.0, 0.0, 0.0);
    for row in &a {
        m00 += row[0] * row[0];
        m01 += row[0] * row[1];
        m11 += row[1] * row[1];
    }
    let det = m00 * m11 - m01 * m01;
    if !det.is_finite() || det.abs() < 1e-12 {
        return Err(DepthError::Calibration("demodulation basis is singular"));
    }
    let (inv00, inv01, inv11) = (m11 / det, -m01 / det, m00 / det);
    let mut pinv = [[0.0f64; 3]; 2];
    for t in 0..3 {
        pinv[0][t] = inv00 * a[t][0] + inv01 * a[t][1];
        pinv[1][t] = inv01 * a[t][0] + inv11 * a[t][1];
    }
    let ab_scale = pinv[0][0].hypot(pinv[1][0]);
    if !ab_scale.is_finite() || ab_scale < 1e-12 {
        return Err(DepthError::Calibration("demodulation basis has no scale"));
    }
    let scale = 1.0 / (ab_scale * (1u32 << binning_shift) as f64);
    Ok(DemodBasis { r: pinv[0].map(|v| v * scale), i: pinv[1].map(|v| v * scale), ab_scale })
}

/// Project three tap planes onto (R, I) pixel by pixel.
pub fn demodulate(b: &DemodBasis, taps: [&[i32]; 3], out_r: &mut [f64], out_i: &mut [f64]) {
    let n = out_r.len();
    let (t0, t1, t2) = (&taps[0][..n], &taps[1][..n], &taps[2][..n]);
    out_r.par_chunks_mut(PAR_CHUNK).zip(out_i.par_chunks_mut(PAR_CHUNK)).enumerate().for_each(|(ci, (or, oi))| {
        let base = ci * PAR_CHUNK;
        for j in 0..or.len() {
            let k = base + j;
            let (a, bb, c) = (t0[k] as f64, t1[k] as f64, t2[k] as f64);
            or[j] = a * b.r[0] + bb * b.r[1] + c * b.r[2];
            oi[j] = a * b.i[0] + bb * b.i[1] + c * b.i[2];
        }
    });
}

// ------------------------------------------------------------------- calibrate

/// SPATIAL_TEMP coefficients are expressed against °C / 100.
pub const SPATIAL_TEMP_SCALE: f64 = 0.01;

fn spatial_row_coeff(s: &SpatialTemp) -> f64 {
    s.row_temp_coeff[3] as f64 / s.n_cols as f64
}

fn spatial_col_coeff(s: &SpatialTemp, row: u32) -> f64 {
    let t = (row + 1) as f64 / s.n_rows as f64;
    let c = &s.column_temp_coeff[5..10];
    let quartic =
        c[0] as f64 + c[1] as f64 * t + c[2] as f64 * t * t + c[3] as f64 * t * t * t + c[4] as f64 * t * t * t * t;
    quartic + spatial_row_coeff(s) + s.row_temp_coeff[1] as f64
}

/// Total per-pixel phase correction in radians (P0 + temperature skew).
pub fn spatial_theta(s: &SpatialTemp, sensor_temp_c: f64, p0: f64, row: u32, col: u32) -> f64 {
    if s.n_rows == 0 || s.n_cols == 0 {
        return 0.0;
    }
    let tf = (sensor_temp_c - s.base_cal_temperature[0] as f64) * SPATIAL_TEMP_SCALE;
    p0 + tf * (col as f64 * spatial_row_coeff(s) + spatial_col_coeff(s, row))
}

/// Rotate (R, I) by each pixel's correction and read out phase ∈ [0, 2π) and amplitude.
#[allow(clippy::too_many_arguments)] // mirrors the reference stage signature
pub fn calibrate(
    s: &SpatialTemp,
    p0: &[f32],
    sensor_temp_c: f64,
    (width, height): (u32, u32),
    in_r: &[f64],
    in_i: &[f64],
    out_phase: &mut [f64],
    out_amp: &mut [f64],
) -> Result<()> {
    if s.n_cols as u32 != width || s.n_rows as u32 != height {
        return Err(DepthError::Arg("spatial grid does not match frame"));
    }
    let tf = (sensor_temp_c - s.base_cal_temperature[0] as f64) * SPATIAL_TEMP_SCALE;
    let slope = spatial_row_coeff(s);
    let w = width as usize;
    let n = w * height as usize;
    out_phase[..n].par_chunks_mut(w).zip(out_amp[..n].par_chunks_mut(w)).enumerate().for_each(|(row, (op, oa))| {
        let intercept = spatial_col_coeff(s, row as u32);
        let base = row * w;
        for col in 0..w {
            let k = base + col;
            let theta = p0[k] as f64 + tf * (col as f64 * slope + intercept);
            let (c, sn) = (theta.cos(), theta.sin());
            let (r0, i0) = (in_r[k], in_i[k]);
            let r = r0 * c - i0 * sn;
            let i = r0 * sn + i0 * c;
            op[col] = wrap_two_pi(i.atan2(r));
            oa[col] = r.hypot(i);
        }
    });
    Ok(())
}

// ---------------------------------------------------------------------- filter

/// Amplitude → confidence scale; also the IR output scale.
pub const AB_SCALE: f64 = 1.9248;
pub const FILTER_MAX_WINDOW: u32 = 9;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FilterParams {
    pub window: u32,
    pub gaussian_sigma: f64,
    pub exp_term: f64,
    pub edge_threshold: f64,
    pub low_ab: f64,
    pub ab_scale: f64,
}

impl FilterParams {
    /// The device's filter parameters for a ToF mode (`None` for passive IR).
    pub fn for_mode(mode: DepthMode) -> Option<Self> {
        let ab_sum_threshold = match mode {
            DepthMode::NfovBinned => 4.0,
            DepthMode::NfovUnbinned => 8.0,
            DepthMode::WfovBinned => 7.0,
            DepthMode::WfovUnbinned => 9.0,
            DepthMode::PassiveIr => return None,
        };
        Some(Self {
            window: 5,
            gaussian_sigma: 10.0,
            exp_term: 5.0,
            edge_threshold: 5.0,
            low_ab: 2.0 * ab_sum_threshold,
            ab_scale: AB_SCALE,
        })
    }
}

/// Reusable buffers for [`filter`] (unit phase vector + scaled amplitude).
#[derive(Debug, Default)]
pub struct FilterScratch {
    ux: Vec<f64>,
    uy: Vec<f64>,
    ab: Vec<f64>,
}

/// Joint-bilateral filter on the unit phase vector. Neighbours are weighted by
/// spatial distance and by phase agreement with the centre, preserving real
/// depth edges. `phase` is filtered in place. Edge pixels are OR-ed into
/// `invalid` (bits are only ever set) so masks accumulate across frequencies.
pub fn filter(
    p: &FilterParams,
    phase: &mut [f64],
    amplitude: &[f64],
    (width, height): (u32, u32),
    invalid: Option<&mut [u8]>,
    scratch: &mut FilterScratch,
) -> Result<()> {
    if p.window == 0 || p.window.is_multiple_of(2) || p.window > FILTER_MAX_WINDOW {
        return Err(DepthError::Arg("filter window must be odd and ≤ 9"));
    }
    let (w, h) = (width as usize, height as usize);
    let n = w * h;
    let FilterScratch { ux, uy, ab } = scratch;
    ux.resize(n, 0.0);
    uy.resize(n, 0.0);
    ab.resize(n, 0.0);
    (&mut ux[..n], &mut uy[..n], &mut ab[..n]).into_par_iter().enumerate().for_each(|(k, (x, y, a))| {
        // No signal → zero vector: contributes nothing to any neighbour.
        (*x, *y) = if amplitude[k] > 0.0 { (phase[k].cos(), phase[k].sin()) } else { (0.0, 0.0) };
        *a = amplitude[k] * p.ab_scale;
    });
    let (ux, uy, ab) = (&ux[..n], &uy[..n], &ab[..n]);

    let half = (p.window / 2) as i64;
    let win = p.window as usize;
    let mut kernel = [[0.0f64; FILTER_MAX_WINDOW as usize]; FILTER_MAX_WINDOW as usize];
    let mut kernel_sum = 0.0;
    let two_sigma_sq = 2.0 * p.gaussian_sigma * p.gaussian_sigma;
    for dy in -half..=half {
        for dx in -half..=half {
            let r2 = (dx * dx + dy * dy) as f64;
            let kw = (-r2 / two_sigma_sq).exp();
            kernel[(dy + half) as usize][(dx + half) as usize] = kw;
            kernel_sum += kw;
        }
    }
    for row in kernel.iter_mut().take(win) {
        for v in row.iter_mut().take(win) {
            *v /= kernel_sum;
        }
    }

    let falloff = -0.5 * p.exp_term;
    let edge_sum_threshold = p.edge_threshold - 1.0; // centre's self-agreement folded in
    // One row of output. Reads neighbours only from the scratch planes, and
    // `phase_row[x]` only for its own pixel, so rows are independent.
    let do_row = |y: usize, phase_row: &mut [f64], mut inv_row: Option<&mut [u8]>| {
        for x in 0..w {
            let c = y * w + x;
            let (camp, cx, cy) = (ab[c], ux[c], uy[c]);
            // An unconfident centre stops suppressing disagreeing neighbours.
            let a = if camp <= p.low_ab { 0.0 } else { falloff };
            let (mut sx, mut sy, mut agreement) = (0.0f64, 0.0f64, 1.0f64);
            for dy in -half..=half {
                for dx in -half..=half {
                    let kw = kernel[(dy + half) as usize][(dx + half) as usize];
                    if dx == 0 && dy == 0 {
                        sx += cx * camp * kw;
                        sy += cy * camp * kw;
                        continue;
                    }
                    let inner = (-1..=1).contains(&dx) && (-1..=1).contains(&dy);
                    let (nx, ny) = (x as i64 + dx, y as i64 + dy);
                    if nx < 0 || nx >= w as i64 || ny < 0 || ny >= h as i64 {
                        // Outside the frame: no weight, full agreement (a border is not an edge).
                        if inner {
                            agreement += 1.0;
                        }
                        continue;
                    }
                    let nidx = ny as usize * w + nx as usize;
                    let (nux, nuy, namp) = (ux[nidx], uy[nidx], ab[nidx]);
                    let cosd = cx * nux + cy * nuy;
                    if inner {
                        agreement += cosd;
                    }
                    // An unconfident neighbour isn't evidence of disagreement.
                    let wt = if a == 0.0 || namp <= p.low_ab { 1.0 } else { (a * (1.0 - cosd)).exp() };
                    sx += nux * namp * kw * wt;
                    sy += nuy * namp * kw * wt;
                }
            }
            phase_row[x] = if sx == 0.0 && sy == 0.0 { wrap_two_pi(phase_row[x]) } else { wrap_two_pi(sy.atan2(sx)) };
            if let Some(inv) = inv_row.as_deref_mut()
                && agreement < edge_sum_threshold
                && camp > p.low_ab
            {
                inv[x] = 1;
            }
        }
    };
    match invalid {
        Some(inv) => phase[..n]
            .par_chunks_mut(w)
            .zip(inv[..n].par_chunks_mut(w))
            .enumerate()
            .for_each(|(y, (pr, ir))| do_row(y, pr, Some(ir))),
        None => phase[..n].par_chunks_mut(w).enumerate().for_each(|(y, pr)| do_row(y, pr, None)),
    }
    Ok(())
}

// ---------------------------------------------------------------------- unwrap

/// Speed of light in air (m/s); the device calibration is expressed against it.
pub const SPEED_OF_LIGHT_IN_AIR: f64 = 299_714_112.0;

/// Distance at which a modulation frequency's phase repeats (round trip), in mm.
pub fn unambiguous_range_mm(freq_raw_10khz: u32) -> f64 {
    if freq_raw_10khz == 0 {
        return 0.0;
    }
    let hz = freq_raw_10khz as f64 * 10000.0;
    (SPEED_OF_LIGHT_IN_AIR / (2.0 * hz)) * 1000.0
}

fn gcd(mut a: u32, mut b: u32) -> u32 {
    while b != 0 {
        (a, b) = (b, a % b);
    }
    a
}

/// Wrap counts of the coarsest frequency to search (where the three ladders realign).
pub fn wrap_search_count(f: &[u32; 3]) -> u32 {
    let g = gcd(gcd(f[0], f[1]), f[2]);
    f[2].checked_div(g).unwrap_or(0)
}

/// Combine three wrapped phase fields into radial distance (along the pixel ray),
/// averaging the three per-frequency estimates equally (the clean-room C reference).
pub fn unwrap(phase: [&[f64]; 3], freqs: &[u32; 3], out_radial_mm: &mut [f64]) -> Result<()> {
    unwrap_with(phase, freqs, out_radial_mm, |cand, d0, d1| (cand + d0 + d1) / 3.0)
}

/// Like [`unwrap`], but the distance comes from the two high frequencies only,
/// weighted by inverse phase-noise variance (∝ f²); the low frequency only picks
/// the wrap. This matches Microsoft's engine: against its output the low
/// frequency's estimate gets ~0 weight, and including it biases depth by
/// 5–11 mm (`golden_probe`).
pub fn unwrap_high_freq(phase: [&[f64]; 3], freqs: &[u32; 3], out_radial_mm: &mut [f64]) -> Result<()> {
    let (w0, w1) = ((freqs[0] as f64).powi(2), (freqs[1] as f64).powi(2));
    unwrap_with(phase, freqs, out_radial_mm, move |_cand, d0, d1| (w0 * d0 + w1 * d1) / (w0 + w1))
}

/// Wrap search shared by the unwrap variants; `combine(d2, d0, d1)` turns the
/// chosen wrap's three per-frequency distances into the output.
fn unwrap_with(
    phase: [&[f64]; 3],
    freqs: &[u32; 3],
    out_radial_mm: &mut [f64],
    combine: impl Fn(f64, f64, f64) -> f64 + Sync,
) -> Result<()> {
    let range = freqs.map(unambiguous_range_mm);
    if range.iter().any(|&r| r <= 0.0) {
        return Err(DepthError::Arg("zero modulation frequency"));
    }
    let search = wrap_search_count(freqs);
    if search == 0 {
        return Err(DepthError::Arg("degenerate frequency set"));
    }
    out_radial_mm.par_iter_mut().with_min_len(PAR_CHUNK).enumerate().for_each(|(k, out)| {
        let w0 = phase[0][k] / TAU * range[0];
        let w1 = phase[1][k] / TAU * range[1];
        let w2 = phase[2][k] / TAU * range[2];
        let (mut best, mut best_res) = (w2, -1.0f64);
        for n2 in 0..search {
            let cand = w2 + n2 as f64 * range[2];
            let d0 = w0 + ((cand - w0) / range[0]).round() * range[0];
            let d1 = w1 + ((cand - w1) / range[1]).round() * range[1];
            let (e0, e1) = (cand - d0, cand - d1);
            let res = e0 * e0 + e1 * e1;
            if best_res < 0.0 || res < best_res {
                best_res = res;
                best = combine(cand, d0, d1);
            }
        }
        *out = best;
    });
    Ok(())
}

// ------------------------------------------------------------------ confidence

/// Thresholds for [`unwrap_confidence`] and [`outlier_mask`], fitted to
/// Microsoft's valid mask on real captures: with them, our mask's
/// disagreement with Microsoft's drops to about Microsoft's own frame-to-frame
/// mask variation. One set fits all four ToF modes within 0.2 points.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ConfidenceParams {
    /// Max |d(198 MHz) − d(189 MHz)| at the chosen wrap, mm: larger means the
    /// two precise frequencies disagree, so the wrap choice is unreliable.
    pub max_high_freq_disagreement_mm: f64,
    /// Min calibrated amplitude over the three frequencies.
    pub min_amplitude: f64,
    /// Outlier test against the valid 8-neighbours' depth range: invalid if the
    /// mean of |z − min| and |z − max| exceeds `outlier_avg_mm` and
    /// |z − min| exceeds `outlier_min_mm` (flying pixels, isolated noise).
    pub outlier_avg_mm: f64,
    pub outlier_min_mm: f64,
}

impl Default for ConfidenceParams {
    fn default() -> Self {
        Self { max_high_freq_disagreement_mm: 60.0, min_amplitude: 2.0, outlier_avg_mm: 80.0, outlier_min_mm: 20.0 }
    }
}

/// Stage 1 of the confidence mask, run on radial distance before projection:
/// marks pixels whose two high frequencies disagree, or whose weakest
/// frequency has too little signal. Bits are only ever set.
pub fn unwrap_confidence(
    p: &ConfidenceParams,
    phase: [&[f64]; 2],
    freqs: [u32; 2],
    radial_mm: &[f64],
    amplitude_min: &[f64],
    invalid: &mut [u8],
) {
    let range = freqs.map(unambiguous_range_mm);
    invalid.par_iter_mut().with_min_len(PAR_CHUNK).enumerate().for_each(|(k, inv)| {
        let r = radial_mm[k];
        let d: [f64; 2] = std::array::from_fn(|f| {
            let w = phase[f][k] / TAU * range[f];
            w + ((r - w) / range[f]).round() * range[f]
        });
        if (d[0] - d[1]).abs() > p.max_high_freq_disagreement_mm || amplitude_min[k] < p.min_amplitude {
            *inv |= 1;
        }
    });
}

/// Stage 2 of the confidence mask, run on projected depth after every other
/// invalidation: marks valid pixels that sit far from the depth range of their
/// valid 8-neighbours. Pixels without valid neighbours are kept.
pub fn outlier_mask(p: &ConfidenceParams, depth_mm: &[f64], invalid: &mut [u8], (width, height): (u32, u32)) {
    let (w, h) = (width as usize, height as usize);
    let snapshot: Vec<bool> = invalid.iter().map(|&v| v != 0).collect();
    invalid.par_chunks_mut(w).enumerate().for_each(|(y, row)| {
        for (x, cell) in row.iter_mut().enumerate() {
            let c = y * w + x;
            if snapshot[c] {
                continue;
            }
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for ny in y.saturating_sub(1)..=(y + 1).min(h - 1) {
                for nx in x.saturating_sub(1)..=(x + 1).min(w - 1) {
                    let k = ny * w + nx;
                    if k != c && !snapshot[k] {
                        lo = lo.min(depth_mm[k]);
                        hi = hi.max(depth_mm[k]);
                    }
                }
            }
            if lo > hi {
                continue; // no valid neighbour
            }
            let z = depth_mm[c];
            let (dmin, dmax) = ((z - lo).abs(), (z - hi).abs());
            if (dmin + dmax) / 2.0 > p.outlier_avg_mm && dmin > p.outlier_min_mm {
                *cell |= 1;
            }
        }
    });
}

// ------------------------------------------------------------------------ lens

pub const UNPROJECT_MAX_ITERS: u32 = 150;
pub const UNPROJECT_TOLERANCE: f64 = 1e-10;
pub const UNPROJECT_FORWARD_TOLERANCE: f64 = 1e-7;
const BRANCH_SCAN_MAX_R2: f64 = 400.0;
const BRANCH_SCAN_STEP_R2: f64 = 0.05;
const BRANCH_BISECTIONS: u32 = 60;

#[inline]
fn cubic_in_r2(c0: f64, c1: f64, c2: f64, r2: f64) -> f64 {
    1.0 + c0 * r2 + c1 * r2 * r2 + c2 * r2 * r2 * r2
}
fn radial_num(g: &Geometry, r2: f64) -> f64 {
    cubic_in_r2(g.k[0] as f64, g.k[1] as f64, g.k[2] as f64, r2)
}
fn radial_den(g: &Geometry, r2: f64) -> f64 {
    cubic_in_r2(g.k[3] as f64, g.k[4] as f64, g.k[5] as f64, r2)
}

/// Squared radius past which the rational radial term stops being a function.
pub fn lens_branch_limit_r2(g: &Geometry) -> f64 {
    let bad = |r2: f64| radial_num(g, r2) <= 0.0 || radial_den(g, r2) <= 0.0;
    let mut prev = 0.0;
    let mut r2 = BRANCH_SCAN_STEP_R2;
    while r2 <= BRANCH_SCAN_MAX_R2 {
        if bad(r2) {
            let (mut lo, mut hi) = (prev, r2);
            for _ in 0..BRANCH_BISECTIONS {
                let mid = 0.5 * (lo + hi);
                if bad(mid) { hi = mid } else { lo = mid }
            }
            return 0.5 * (lo + hi);
        }
        prev = r2;
        r2 += BRANCH_SCAN_STEP_R2; // accumulated, exactly like the reference loop
    }
    BRANCH_SCAN_MAX_R2
}

/// Normalised ray (x, y) = (X/Z, Y/Z) → pixel (u, v).
pub fn lens_project(g: &Geometry, x: f64, y: f64) -> Result<(f64, f64)> {
    let r2 = x * x + y * y;
    let den = radial_den(g, r2);
    if !den.is_finite() || den.abs() < 1e-12 {
        return Err(DepthError::Calibration("radial denominator vanishes"));
    }
    let d = radial_num(g, r2) / den;
    let (p1, p2) = (g.p1 as f64, g.p2 as f64);
    let xd = x * d + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x) + g.codx as f64;
    let yd = y * d + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y + g.cody as f64;
    Ok((g.fx as f64 * xd + g.cx as f64, g.fy as f64 * yd + g.cy as f64))
}

/// Pixel (u, v) → normalised ray, by fixed-point iteration with a branch guard
/// and a re-projection check.
pub fn lens_unproject_with_limit(g: &Geometry, u: f64, v: f64, limit_r2: f64) -> Result<(f64, f64)> {
    const OUTSIDE: DepthError = DepthError::Calibration("pixel outside the lens model");
    if g.fx as f64 == 0.0 || g.fy as f64 == 0.0 {
        return Err(DepthError::Calibration("zero focal length"));
    }
    let xd = (u - g.cx as f64) / g.fx as f64 - g.codx as f64;
    let yd = (v - g.cy as f64) / g.fy as f64 - g.cody as f64;
    let (p1, p2) = (g.p1 as f64, g.p2 as f64);
    let (mut x, mut y) = (xd, yd);
    let mut converged = false;
    for _ in 0..UNPROJECT_MAX_ITERS {
        let mut r2 = x * x + y * y;
        if r2 > limit_r2 && r2 > 0.0 {
            let pull = (limit_r2 / r2).sqrt();
            x *= pull;
            y *= pull;
            r2 = limit_r2;
        }
        let den = radial_den(g, r2);
        if !den.is_finite() || den.abs() < 1e-12 {
            return Err(OUTSIDE);
        }
        let d = radial_num(g, r2) / den;
        if !d.is_finite() || d.abs() < 1e-12 {
            return Err(OUTSIDE);
        }
        let tx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        let ty = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        let (nx, ny) = ((xd - tx) / d, (yd - ty) / d);
        let moved = (nx - x).abs() + (ny - y).abs();
        (x, y) = (nx, ny);
        if moved < UNPROJECT_TOLERANCE {
            converged = true;
            break;
        }
    }
    if !converged || !x.is_finite() || !y.is_finite() {
        return Err(OUTSIDE);
    }
    let (cu, cv) = lens_project(g, x, y)?;
    if ((cu - u) / g.fx as f64).abs() > UNPROJECT_FORWARD_TOLERANCE
        || ((cv - v) / g.fy as f64).abs() > UNPROJECT_FORWARD_TOLERANCE
    {
        return Err(OUTSIDE);
    }
    Ok((x, y))
}

pub fn lens_unproject(g: &Geometry, u: f64, v: f64) -> Result<(f64, f64)> {
    lens_unproject_with_limit(g, u, v, lens_branch_limit_r2(g))
}

/// Per-pixel cos(α) between each pixel's ray and the optical axis, for a depth
/// window at `offset` (calibrated sensor pixels) with `grid_bin` 1 or 2.
/// Pixels outside the lens model get 0.
pub fn lens_cos_map(g: &Geometry, offset: (u32, u32), grid_bin: u32, (width, height): (u32, u32)) -> Result<Vec<f64>> {
    if width == 0 || height == 0 || grid_bin == 0 {
        return Err(DepthError::Arg("zero window or bin"));
    }
    let (ox, oy) = offset;
    if grid_bin as u64 * (width as u64 + ox as u64) > g.calib_width as u64
        || grid_bin as u64 * (height as u64 + oy as u64) > g.calib_height as u64
    {
        return Err(DepthError::Calibration("depth window exceeds calibrated sensor"));
    }
    let half_bin = (grid_bin as f64 - 1.0) / 2.0;
    let limit = lens_branch_limit_r2(g);
    let mut out = vec![0.0; width as usize * height as usize];
    out.par_chunks_mut(width as usize).enumerate().for_each(|(row, out_row)| {
        let v = (row as f64 + oy as f64) * grid_bin as f64 + half_bin;
        for (col, o) in out_row.iter_mut().enumerate() {
            let u = (col as f64 + ox as f64) * grid_bin as f64 + half_bin;
            *o = match lens_unproject_with_limit(g, u, v, limit) {
                Ok((x, y)) => 1.0 / (1.0 + x * x + y * y).sqrt(),
                Err(_) => 0.0,
            };
        }
    });
    Ok(out)
}

/// Radial distance → Z along the optical axis (in place). cos ≤ 0 → 0.
pub fn project(radial_mm: &mut [f64], cos_alpha: &[f64]) {
    for (r, &c) in radial_mm.iter_mut().zip(cos_alpha) {
        *r = if c > 0.0 { *r * c } else { 0.0 };
    }
}
