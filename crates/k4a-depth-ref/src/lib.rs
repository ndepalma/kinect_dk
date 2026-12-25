//! Raw FFI to the vendored C reference decoder. Test-only; see
//! `third_party/azure-kinect-macos/README.md`.

#![allow(non_camel_case_types)]

use std::os::raw::c_int;

pub type kinect_result_t = c_int;
pub const KINECT_OK: kinect_result_t = 0;

#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct kinect_frame_temps_t {
    pub sensor_temp_c: f64,
    pub laser_temp0_c: f64,
    pub laser_temp1_c: f64,
}

unsafe extern "C" {
    pub fn kinect_wire_decode_e12(
        body: *const u8,
        body_len: usize,
        out_samples: *mut i32,
        out_saturated: *mut u8,
        out_capacity: usize,
        out_count: *mut usize,
    ) -> kinect_result_t;

    pub fn kinect_wire_decode_e8_dpcm(
        body: *const u8,
        body_len: usize,
        width: u32,
        out_samples: *mut i32,
        out_saturated: *mut u8,
        out_capacity: usize,
        out_count: *mut usize,
    ) -> kinect_result_t;

    pub fn kinect_frame_plane(
        mode: c_int,
        raw: *const u8,
        raw_len: usize,
        frequency_index: u32,
        tap: u32,
        out_body: *mut *const u8,
        out_body_len: *mut usize,
    ) -> kinect_result_t;

    pub fn kinect_frame_temps(
        mode: c_int,
        raw: *const u8,
        raw_len: usize,
        out_temps: *mut kinect_frame_temps_t,
    ) -> kinect_result_t;

    pub fn kinect_wire_bin_2x2(
        in_samples: *const i32,
        in_saturated: *const u8,
        width: u32,
        height: u32,
        out_samples: *mut i32,
        out_saturated: *mut u8,
        out_capacity: usize,
    ) -> kinect_result_t;
}

/// Safe wrappers returning owned vectors, for use in differential tests.
pub mod safe {
    use super::*;

    pub fn decode_e12(body: &[u8]) -> Option<(Vec<i32>, Vec<u8>)> {
        let cap = body.len() / 8 * 5;
        let (mut s, mut sat, mut n) = (vec![0i32; cap], vec![0u8; cap], 0usize);
        let r =
            unsafe { kinect_wire_decode_e12(body.as_ptr(), body.len(), s.as_mut_ptr(), sat.as_mut_ptr(), cap, &mut n) };
        (r == KINECT_OK).then(|| (s[..n].to_vec(), sat[..n].to_vec()))
    }

    pub fn decode_e8(body: &[u8], width: u32) -> Option<(Vec<i32>, Vec<u8>)> {
        let cap = body.len();
        let (mut s, mut sat, mut n) = (vec![0i32; cap], vec![0u8; cap], 0usize);
        let r = unsafe {
            kinect_wire_decode_e8_dpcm(body.as_ptr(), body.len(), width, s.as_mut_ptr(), sat.as_mut_ptr(), cap, &mut n)
        };
        (r == KINECT_OK).then(|| (s[..n].to_vec(), sat[..n].to_vec()))
    }

    /// Returns (offset into raw, length).
    pub fn frame_plane(mode: i32, raw: &[u8], freq: u32, tap: u32) -> Option<(usize, usize)> {
        let (mut p, mut len) = (std::ptr::null(), 0usize);
        let r = unsafe { kinect_frame_plane(mode, raw.as_ptr(), raw.len(), freq, tap, &mut p, &mut len) };
        (r == KINECT_OK).then(|| (p as usize - raw.as_ptr() as usize, len))
    }

    pub fn frame_temps(mode: i32, raw: &[u8]) -> Option<kinect_frame_temps_t> {
        let mut t = kinect_frame_temps_t::default();
        let r = unsafe { kinect_frame_temps(mode, raw.as_ptr(), raw.len(), &mut t) };
        (r == KINECT_OK).then_some(t)
    }

    pub fn bin_2x2(s: &[i32], sat: &[u8], w: u32, h: u32) -> Option<(Vec<i32>, Vec<u8>)> {
        let cap = (w as usize / 2) * (h as usize / 2);
        let (mut o, mut os) = (vec![0i32; cap], vec![0u8; cap]);
        let r = unsafe { kinect_wire_bin_2x2(s.as_ptr(), sat.as_ptr(), w, h, o.as_mut_ptr(), os.as_mut_ptr(), cap) };
        (r == KINECT_OK).then_some((o, os))
    }
}

// ---- calibration blob ----

#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct kinect_calib_geometry_t {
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

#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct kinect_calib_global_temp_t {
    pub mode: u8,
    pub frequency_index: u8,
    pub capture_num: u8,
    pub amplitude_coeff: [f32; 8],
    pub phase_coeff: [f32; 8],
}

#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct kinect_calib_spatial_temp_t {
    pub mode: u8,
    pub frequency_index: u8,
    pub frequency_raw_10khz: u16,
    pub n_rows: u16,
    pub n_cols: u16,
    pub offset_rows: u16,
    pub offset_cols: u16,
    pub row_temp_coeff: [f32; 4],
    pub column_temp_coeff: [f32; 10],
    pub base_cal_temperature: [f32; 3],
}

#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct kinect_calib_p0_header_t {
    pub mode: u8,
    pub frequency_index: u8,
    pub frequency_raw_10khz: u16,
    pub n_rows: u16,
    pub n_cols: u16,
}

unsafe extern "C" {
    pub fn kinect_calib_geometry(blob: *const u8, len: usize, out: *mut kinect_calib_geometry_t) -> kinect_result_t;
    pub fn kinect_calib_global_temp(
        blob: *const u8,
        len: usize,
        calibration_mode: i32,
        frequency_index: u32,
        out_blocks: *mut kinect_calib_global_temp_t,
        out_capacity: usize,
        out_count: *mut usize,
    ) -> kinect_result_t;
    pub fn kinect_calib_spatial_temp(
        blob: *const u8,
        len: usize,
        calibration_mode: i32,
        frequency_index: u32,
        out_header: *mut kinect_calib_spatial_temp_t,
        out_column_offsets: *mut i16,
        out_capacity: usize,
    ) -> kinect_result_t;
    pub fn kinect_calib_p0_table(
        blob: *const u8,
        len: usize,
        calibration_mode: i32,
        frequency_index: u32,
        out_header: *mut kinect_calib_p0_header_t,
        out_phase_rad: *mut f32,
        out_capacity: usize,
    ) -> kinect_result_t;
}

pub mod calib {
    use super::*;

    pub fn geometry(blob: &[u8]) -> Result<kinect_calib_geometry_t, kinect_result_t> {
        let mut g = kinect_calib_geometry_t::default();
        match unsafe { kinect_calib_geometry(blob.as_ptr(), blob.len(), &mut g) } {
            KINECT_OK => Ok(g),
            e => Err(e),
        }
    }

    pub fn global_temp(blob: &[u8], mode: i32, freq: u32) -> Result<Vec<kinect_calib_global_temp_t>, kinect_result_t> {
        let mut out = [kinect_calib_global_temp_t::default(); 8];
        let mut n = 0;
        match unsafe { kinect_calib_global_temp(blob.as_ptr(), blob.len(), mode, freq, out.as_mut_ptr(), 8, &mut n) } {
            KINECT_OK => Ok(out[..n].to_vec()),
            e => Err(e),
        }
    }

    pub fn spatial_temp(
        blob: &[u8],
        mode: i32,
        freq: u32,
    ) -> Result<(kinect_calib_spatial_temp_t, Vec<i16>), kinect_result_t> {
        let mut h = kinect_calib_spatial_temp_t::default();
        let r = unsafe {
            kinect_calib_spatial_temp(blob.as_ptr(), blob.len(), mode, freq, &mut h, std::ptr::null_mut(), 0)
        };
        if r != KINECT_OK {
            return Err(r);
        }
        let mut t = vec![0i16; h.n_cols as usize];
        match unsafe {
            kinect_calib_spatial_temp(blob.as_ptr(), blob.len(), mode, freq, &mut h, t.as_mut_ptr(), t.len())
        } {
            KINECT_OK => Ok((h, t)),
            e => Err(e),
        }
    }

    pub fn p0_table(
        blob: &[u8],
        mode: i32,
        freq: u32,
    ) -> Result<(kinect_calib_p0_header_t, Vec<f32>), kinect_result_t> {
        let mut h = kinect_calib_p0_header_t::default();
        let r =
            unsafe { kinect_calib_p0_table(blob.as_ptr(), blob.len(), mode, freq, &mut h, std::ptr::null_mut(), 0) };
        if r != KINECT_OK {
            return Err(r);
        }
        let mut t = vec![0f32; h.n_rows as usize * h.n_cols as usize];
        match unsafe { kinect_calib_p0_table(blob.as_ptr(), blob.len(), mode, freq, &mut h, t.as_mut_ptr(), t.len()) } {
            KINECT_OK => Ok((h, t)),
            e => Err(e),
        }
    }
}

// ---- stages ----

#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct kinect_demod_basis_t {
    pub r: [f64; 3],
    pub i: [f64; 3],
}

#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct kinect_filter_params_t {
    pub window: u32,
    pub gaussian_sigma: f64,
    pub exp_term: f64,
    pub edge_threshold: f64,
    pub low_ab: f64,
    pub ab_scale: f64,
}

unsafe extern "C" {
    pub fn kinect_demod_basis(
        gain: *const f64,
        off: *const f64,
        shift: u32,
        out: *mut kinect_demod_basis_t,
    ) -> kinect_result_t;
    pub fn kinect_stage_demodulate(
        b: *const kinect_demod_basis_t,
        t0: *const i32,
        t1: *const i32,
        t2: *const i32,
        count: usize,
        out_r: *mut f64,
        out_i: *mut f64,
    ) -> kinect_result_t;
    pub fn kinect_filter_default_params(mode: c_int, out: *mut kinect_filter_params_t) -> kinect_result_t;
    pub fn kinect_stage_filter(
        p: *const kinect_filter_params_t,
        phase: *const f64,
        amp: *const f64,
        w: u32,
        h: u32,
        out_phase: *mut f64,
        inout_invalid: *mut u8,
        scratch: *mut f64,
        scratch_count: usize,
    ) -> kinect_result_t;
    pub fn kinect_stage_unwrap(
        p0: *const f64,
        p1: *const f64,
        p2: *const f64,
        freqs: *const u32,
        count: usize,
        out: *mut f64,
    ) -> kinect_result_t;
    pub fn kinect_lens_branch_limit_r2(g: *const kinect_calib_geometry_t) -> f64;
    pub fn kinect_lens_cos_map(
        g: *const kinect_calib_geometry_t,
        ox: u32,
        oy: u32,
        bin: u32,
        w: u32,
        h: u32,
        out: *mut f64,
        cap: usize,
    ) -> kinect_result_t;
}

// ---- pipeline ----

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct kinect_depth_options_t {
    pub enable_filter: bool,
    pub enable_edge_mask: bool,
    pub backend: c_int,
}

#[repr(C)]
pub struct kinect_depth_t {
    _private: [u8; 0],
}

unsafe extern "C" {
    pub fn kinect_depth_create(
        cal: *const u8,
        cal_len: usize,
        mode: c_int,
        options: *const kinect_depth_options_t,
        out: *mut *mut kinect_depth_t,
    ) -> kinect_result_t;
    pub fn kinect_depth_destroy(e: *mut kinect_depth_t);
    pub fn kinect_depth_process(
        e: *mut kinect_depth_t,
        raw: *const u8,
        raw_len: usize,
        depth: *mut u16,
        amp: *mut u16,
        cap: usize,
    ) -> kinect_result_t;
}

/// Owned C engine.
pub struct RefEngine(*mut kinect_depth_t);

impl RefEngine {
    pub fn new(blob: &[u8], mode: i32, enable_filter: bool, enable_edge_mask: bool) -> Result<Self, kinect_result_t> {
        let o = kinect_depth_options_t { enable_filter, enable_edge_mask, backend: 1 };
        let mut e = std::ptr::null_mut();
        let blob_ptr = if blob.is_empty() { std::ptr::null() } else { blob.as_ptr() };
        match unsafe { kinect_depth_create(blob_ptr, blob.len(), mode, &o, &mut e) } {
            KINECT_OK => Ok(Self(e)),
            r => Err(r),
        }
    }

    /// (depth, amplitude); depth is None for passive IR.
    pub fn process(
        &mut self,
        raw: &[u8],
        n: usize,
        want_depth: bool,
    ) -> Result<(Option<Vec<u16>>, Vec<u16>), kinect_result_t> {
        let mut d = vec![0u16; n];
        let mut a = vec![0u16; n];
        let dp = if want_depth { d.as_mut_ptr() } else { std::ptr::null_mut() };
        match unsafe { kinect_depth_process(self.0, raw.as_ptr(), raw.len(), dp, a.as_mut_ptr(), n) } {
            KINECT_OK => Ok((want_depth.then_some(d), a)),
            r => Err(r),
        }
    }
}

impl Drop for RefEngine {
    fn drop(&mut self) {
        unsafe { kinect_depth_destroy(self.0) }
    }
}
