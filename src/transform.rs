//! Camera geometry for the Azure Kinect: a port of libk4a's
//! `src/transformation/{mode_specific_calibration,intrinsic_transformation,extrinsic_transformation}.c`,
//! the point conversions in `transformation.c`, and the depth → point cloud
//! path in `rgbz.c` (MIT).
//!
//! [`Transformation`] ties a depth mode and a color resolution together and
//! converts points between the two cameras.
//!
//! The factory calibration JSON stores *normalised* intrinsics for the full
//! sensor (1024×1024 for depth): principal point and focal length divided by
//! the image size, with (0,0) at the top-left *corner*. Each depth mode crops
//! and/or bins that sensor, so the first step is always
//! [`depth_mode_calibration`], which yields pixel-unit intrinsics in the OpenCV
//! convention ((0,0) = centre of the top-left pixel).
//!
//! Arithmetic is `f32` in the same order as the C code, so results should
//! match libk4a closely (Rust does not fuse multiply-adds).

use crate::calib::{Calibration, CameraCalibration, DistortionModel, Extrinsics};
use crate::color::ColorResolution;
use crate::proto::DepthMode;
use rayon::prelude::*;
use std::sync::OnceLock;

#[derive(Debug, thiserror::Error, PartialEq)]
#[non_exhaustive]
pub enum TransformError {
    #[error("unsupported lens model {0:?} (need Brown-Conrady or Rational 6KT with ≥ 14 parameters)")]
    UnsupportedModel(DistortionModel),
    #[error("depth calibration is {0}x{1}, expected the raw 1024x1024 sensor")]
    UnexpectedRawResolution(u32, u32),
    #[error("focal length must be positive (fx {0}, fy {1})")]
    BadFocalLength(f32, f32),
    #[error("depth image has {got} pixels, the table expects {expected}")]
    SizeMismatch { got: usize, expected: usize },
    #[error("color calibration is {0}x{1}, expected a 4:3 or 16:9 sensor")]
    UnexpectedColorAspect(u32, u32),
}

pub type Result<T, E = TransformError> = std::result::Result<T, E>;

/// `k4a_camera_calibration_mode_info_t`: how a mode's image relates to the
/// calibrated sensor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct ModeInfo {
    /// Calibration image size after binning.
    binned: [u32; 2],
    /// Top-left of the output crop within the binned image.
    crop_offset: [i32; 2],
    /// Output image size.
    output: [u32; 2],
}

fn depth_mode_info(mode: DepthMode) -> ModeInfo {
    match mode {
        DepthMode::NfovBinned => ModeInfo { binned: [512, 512], crop_offset: [96, 90], output: [320, 288] },
        DepthMode::NfovUnbinned => ModeInfo { binned: [1024, 1024], crop_offset: [192, 180], output: [640, 576] },
        DepthMode::WfovBinned => ModeInfo { binned: [512, 512], crop_offset: [0, 0], output: [512, 512] },
        DepthMode::WfovUnbinned | DepthMode::PassiveIr => {
            ModeInfo { binned: [1024, 1024], crop_offset: [0, 0], output: [1024, 1024] }
        }
    }
}

fn color_resolution_info(resolution: ColorResolution) -> ModeInfo {
    // Every mode is a centred crop of the 4:3 sensor, scaled to the output width.
    let (w, h, crop_y) = match resolution {
        ColorResolution::R720p => (1280, 960, 120),
        ColorResolution::R1080p => (1920, 1440, 180),
        ColorResolution::R1440p => (2560, 1920, 240),
        ColorResolution::R1536p => (2048, 1536, 0),
        ColorResolution::R2160p => (3840, 2880, 360),
        ColorResolution::R3072p => (4096, 3072, 0),
    };
    ModeInfo { binned: [w, h], crop_offset: [0, crop_y], output: [w, h - 2 * crop_y as u32] }
}

/// `transformation_get_mode_specific_camera_calibration`. With `pixelized` the
/// result is in pixels with (0,0) at the centre of the top-left pixel (OpenCV);
/// without, it stays normalised and 0-cornered like the factory calibration.
fn mode_specific(raw: &CameraCalibration, m: ModeInfo, pixelized: bool) -> CameraCalibration {
    let mut c = raw.clone();
    let p = &mut c.intrinsics;
    let cx = p.cx * m.binned[0] as f32 - m.crop_offset[0] as f32;
    let cy = p.cy * m.binned[1] as f32 - m.crop_offset[1] as f32;
    let fx = p.fx * m.binned[0] as f32;
    let fy = p.fy * m.binned[1] as f32;
    if pixelized {
        p.cx = cx - 0.5;
        p.cy = cy - 0.5;
        p.fx = fx;
        p.fy = fy;
    } else {
        p.cx = cx / m.output[0] as f32;
        p.cy = cy / m.output[1] as f32;
        p.fx = fx / m.output[0] as f32;
        p.fy = fy / m.output[1] as f32;
    }
    c.width = m.output[0];
    c.height = m.output[1];
    c
}

/// Pixel-unit depth-camera intrinsics for `mode`, from the raw factory
/// calibration (`Calibration::depth`).
pub fn depth_mode_calibration(raw: &CameraCalibration, mode: DepthMode) -> Result<CameraCalibration> {
    if (raw.width, raw.height) != (1024, 1024) {
        return Err(TransformError::UnexpectedRawResolution(raw.width, raw.height));
    }
    Ok(mode_specific(raw, depth_mode_info(mode), true))
}

/// Pixel-unit color-camera intrinsics for `resolution`, from the raw factory
/// calibration (`Calibration::color`)
/// (`transformation_get_mode_specific_color_camera_calibration`).
///
/// Current devices are calibrated on the full 4:3 sensor; early ones were
/// calibrated in 16:9, which is converted to 4:3 first, as libk4a does.
pub fn color_resolution_calibration(raw: &CameraCalibration, resolution: ColorResolution) -> Result<CameraCalibration> {
    let sensor = if raw.width * 9 / 16 == raw.height {
        let legacy = ModeInfo { binned: [4096, 2304], crop_offset: [0, -384], output: [4096, 3072] };
        mode_specific(raw, legacy, false)
    } else if raw.width * 3 / 4 == raw.height {
        raw.clone()
    } else {
        return Err(TransformError::UnexpectedColorAspect(raw.width, raw.height));
    };
    Ok(mode_specific(&sensor, color_resolution_info(resolution), true))
}

fn check_model(cam: &CameraCalibration) -> Result<()> {
    let ok =
        matches!(cam.model, DistortionModel::BrownConrady | DistortionModel::Rational6KT) && cam.parameter_count >= 14;
    if !ok {
        return Err(TransformError::UnsupportedModel(cam.model));
    }
    let p = &cam.intrinsics;
    if !(p.fx > 0.0 && p.fy > 0.0) {
        return Err(TransformError::BadFocalLength(p.fx, p.fy));
    }
    Ok(())
}

/// Result of projecting a normalised ray through the lens model.
struct Projected {
    uv: [f32; 2],
    /// d(uv)/d(xy), row-major.
    jacobian: [f32; 4],
}

/// `transformation_project_internal`: normalised image-plane point `xy`
/// (x/z, y/z) → pixel `uv`. `None` outside the calibrated metric radius.
fn project_internal(cam: &CameraCalibration, xy: [f32; 2]) -> Option<Projected> {
    let p = &cam.intrinsics;
    let (k1, k2, k3, k4, k5, k6) = (p.k1, p.k2, p.k3, p.k4, p.k5, p.k6);
    let (p1, p2) = (p.p1, p.p2);
    let rational = cam.model == DistortionModel::Rational6KT;
    let max_r = cam.metric_radius;

    let xp = xy[0] - p.codx;
    let yp = xy[1] - p.cody;
    let xp2 = xp * xp;
    let yp2 = yp * yp;
    let xyp = xp * yp;
    let rs = xp2 + yp2;
    if rs > max_r * max_r {
        return None;
    }
    let rss = rs * rs;
    let rsc = rss * rs;
    let a = 1.0 + k1 * rs + k2 * rss + k3 * rsc;
    let b = 1.0 + k4 * rs + k5 * rss + k6 * rsc;
    let bi = if b != 0.0 { 1.0 / b } else { 1.0 };
    let d = a * bi;

    let mut xp_d = xp * d;
    let mut yp_d = yp * d;
    let rs_2xp2 = rs + 2.0 * xp2;
    let rs_2yp2 = rs + 2.0 * yp2;
    // Brown-Conrady differs from Rational 6KT only by the factor 2 on xyp·p.
    let t = if rational { 1.0 } else { 2.0 };
    xp_d += rs_2xp2 * p2 + t * xyp * p1;
    yp_d += rs_2yp2 * p1 + t * xyp * p2;

    let uv = [(xp_d + p.codx) * p.fx + p.cx, (yp_d + p.cody) * p.fy + p.cy];

    let dudrs = k1 + 2.0 * k2 * rs + 3.0 * k3 * rss;
    let dvdrs = k4 + 2.0 * k5 * rs + 3.0 * k6 * rss;
    let bis = bi * bi;
    let dddrs = (dudrs * b - a * dvdrs) * bis;
    let dddrs_2 = dddrs * 2.0;
    let xp_dddrs_2 = xp * dddrs_2;
    let yp_xp_dddrs_2 = yp * xp_dddrs_2;
    let jacobian = [
        p.fx * (d + xp * xp_dddrs_2 + 6.0 * xp * p2 + t * yp * p1),
        p.fx * (yp_xp_dddrs_2 + 2.0 * yp * p2 + t * xp * p1),
        p.fy * (yp_xp_dddrs_2 + 2.0 * xp * p1 + t * yp * p2),
        p.fy * (d + yp * yp * dddrs_2 + 6.0 * yp * p1 + t * xp * p2),
    ];
    Some(Projected { uv, jacobian })
}

/// Pixel → normalised ray (x/z, y/z). `None` if the pixel is outside the
/// lens model's valid region or Newton's method does not converge
/// (`transformation_unproject_internal` + `transformation_iterative_unproject`).
pub fn unproject(cam: &CameraCalibration, uv: [f32; 2]) -> Result<Option<[f32; 2]>> {
    check_model(cam)?;
    Ok(unproject_unchecked(cam, uv))
}

fn unproject_unchecked(cam: &CameraCalibration, uv: [f32; 2]) -> Option<[f32; 2]> {
    let p = &cam.intrinsics;
    // Initial guess: invert the radial part, then approximately the tangential part.
    let xp_d = (uv[0] - p.cx) / p.fx - p.codx;
    let yp_d = (uv[1] - p.cy) / p.fy - p.cody;
    let rs = xp_d * xp_d + yp_d * yp_d;
    let rss = rs * rs;
    let rsc = rss * rs;
    let a = 1.0 + p.k1 * rs + p.k2 * rss + p.k3 * rsc;
    let b = 1.0 + p.k4 * rs + p.k5 * rss + p.k6 * rsc;
    let ai = if a != 0.0 { 1.0 / a } else { 1.0 };
    let di = ai * b;
    let mut xy = [xp_d * di, yp_d * di];
    let two_xy = 2.0 * xy[0] * xy[1];
    let xx = xy[0] * xy[0];
    let yy = xy[1] * xy[1];
    xy[0] -= (yy + 3.0 * xx) * p.p2 + two_xy * p.p1;
    xy[1] -= (xx + 3.0 * yy) * p.p1 + two_xy * p.p2;
    xy[0] += p.codx;
    xy[1] += p.cody;

    // Newton refinement, keeping the best iterate (20 passes, as libk4a).
    const MAX_PASSES: u32 = 20;
    let mut best_xy = [0.0f32; 2];
    let mut best_err = f32::MAX;
    for pass in 0..MAX_PASSES {
        let pr = project_internal(cam, xy)?;
        let ex = uv[0] - pr.uv[0];
        let ey = uv[1] - pr.uv[1];
        let err = ex * ex + ey * ey;
        if err >= best_err {
            xy = best_xy;
            break;
        }
        best_err = err;
        best_xy = xy;
        let j = pr.jacobian;
        let inv_det = 1.0 / (j[0] * j[3] - j[1] * j[2]);
        let jinv = [inv_det * j[3], -inv_det * j[1], -inv_det * j[2], inv_det * j[0]];
        if pass + 1 == MAX_PASSES || best_err < 1e-22 {
            break;
        }
        xy[0] += jinv[0] * ex + jinv[1] * ey;
        xy[1] += jinv[2] * ex + jinv[3] * ey;
    }
    (best_err <= 1e-6).then_some(xy)
}

/// 3D point in the camera frame (mm) → pixel. `None` behind the camera or
/// outside the lens model (`transformation_project`).
pub fn project(cam: &CameraCalibration, point_mm: [f32; 3]) -> Result<Option<[f32; 2]>> {
    check_model(cam)?;
    if point_mm[2] <= 0.0 {
        return Ok(None);
    }
    let xy = [point_mm[0] / point_mm[2], point_mm[1] / point_mm[2]];
    Ok(project_internal(cam, xy).map(|p| p.uv))
}

/// Per-pixel normalised rays for one camera mode, computed once; a point cloud
/// is then just `(x·z, y·z, z)` per pixel (libk4a's `xy_tables`).
#[derive(Debug, Clone)]
pub struct XyTable {
    pub width: u32,
    pub height: u32,
    /// x/z per pixel; NaN where the pixel has no valid ray.
    pub x: Vec<f32>,
    /// y/z per pixel; 0 where invalid.
    pub y: Vec<f32>,
}

impl XyTable {
    /// Build from **mode-specific** intrinsics (see [`depth_mode_calibration`]).
    pub fn new(cam: &CameraCalibration) -> Result<Self> {
        check_model(cam)?;
        let (w, h) = (cam.width as usize, cam.height as usize);
        let rays: Vec<[f32; 2]> = (0..w * h)
            .into_par_iter()
            .map(|i| unproject_unchecked(cam, [(i % w) as f32, (i / w) as f32]).unwrap_or([f32::NAN, 0.0]))
            .collect();
        Ok(Self {
            width: cam.width,
            height: cam.height,
            x: rays.iter().map(|r| r[0]).collect(),
            y: rays.iter().map(|r| r[1]).collect(),
        })
    }

    /// Convenience: table for a depth mode straight from the raw factory calibration.
    pub fn for_depth_mode(raw_depth: &CameraCalibration, mode: DepthMode) -> Result<Self> {
        Self::new(&depth_mode_calibration(raw_depth, mode)?)
    }

    fn check(&self, n: usize) -> Result<()> {
        let expected = self.x.len();
        if n != expected {
            return Err(TransformError::SizeMismatch { got: n, expected });
        }
        Ok(())
    }

    /// libk4a-compatible point cloud (`k4a_transformation_depth_image_to_point_cloud`):
    /// interleaved `[x, y, z]` int16 millimetres per pixel, zeros where invalid.
    pub fn point_cloud_i16(&self, depth_mm: &[u16]) -> Result<Vec<[i16; 3]>> {
        self.check(depth_mm.len())?;
        Ok(depth_mm
            .par_iter()
            .zip(self.x.par_iter().zip(&self.y))
            .map(|(&d, (&xt, &yt))| {
                if xt.is_nan() {
                    return [0; 3];
                }
                let z = d as i16; // same reinterpretation as libk4a
                let zf = z as f32;
                [(xt * zf + 0.5).floor() as i16, (yt * zf + 0.5).floor() as i16, z]
            })
            .collect())
    }

    /// Valid points only, as `f32` millimetres, with the source pixel index
    /// (useful for colouring by IR). Pixels with zero depth are skipped.
    pub fn points(&self, depth_mm: &[u16]) -> Result<Vec<(usize, [f32; 3])>> {
        self.check(depth_mm.len())?;
        Ok(depth_mm
            .iter()
            .enumerate()
            .filter(|&(i, &d)| d > 0 && !self.x[i].is_nan())
            .map(|(i, &d)| {
                let z = d as f32;
                (i, [self.x[i] * z, self.y[i] * z, z])
            })
            .collect())
    }
}

fn dot3(a: &[f32], b: &[f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Rigid-transform algebra, in the same `f32` operation order as libk4a's
/// `extrinsic_transformation.c` / `math.c`.
impl Extrinsics {
    pub const IDENTITY: Self = Self { rotation: [1., 0., 0., 0., 1., 0., 0., 0., 1.], translation_mm: [0.0; 3] };

    /// The reverse transform.
    pub fn inverse(&self) -> Self {
        let r = &self.rotation;
        let rotation = [r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]];
        let t = &self.translation_mm;
        let translation_mm = [-dot3(&rotation[0..3], t), -dot3(&rotation[3..6], t), -dot3(&rotation[6..9], t)];
        Self { rotation, translation_mm }
    }

    /// `self ∘ first`: apply `first`, then `self`.
    pub fn after(&self, first: &Self) -> Self {
        let (a, b) = (&self.rotation, &first.rotation);
        let rt = [
            dot3(&a[0..3], &first.translation_mm),
            dot3(&a[3..6], &first.translation_mm),
            dot3(&a[6..9], &first.translation_mm),
        ];
        let t = &self.translation_mm;
        let mut rotation = [0.0f32; 9];
        for i in 0..3 {
            for j in 0..3 {
                // math_mult_AB_3x3x3: row i of A times B, accumulated row by row of B.
                rotation[i * 3 + j] = b[j] * a[i * 3] + b[3 + j] * a[i * 3 + 1] + b[6 + j] * a[i * 3 + 2];
            }
        }
        Self { rotation, translation_mm: [rt[0] + t[0], rt[1] + t[1], rt[2] + t[2]] }
    }

    /// Transform a point (mm).
    pub fn apply(&self, p: [f32; 3]) -> [f32; 3] {
        let (r, t) = (&self.rotation, &self.translation_mm);
        [
            r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + t[0],
            r[3] * p[0] + r[4] * p[1] + r[5] * p[2] + t[1],
            r[6] * p[0] + r[7] * p[1] + r[8] * p[2] + t[2],
        ]
    }
}

/// How [`Transformation::depth_image_to_color_camera_custom`] resamples the
/// custom image (depth itself is always interpolated linearly).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Interpolation {
    /// Take the value of the nearest depth pixel: right for labels and masks.
    Nearest,
    /// Blend the neighbouring depth pixels' values: right for IR and other intensities.
    #[default]
    Linear,
}

mod sealed {
    pub trait Sealed {}
    impl Sealed for u8 {}
    impl Sealed for u16 {}
}

/// Pixel types a custom image can have (libk4a's `CUSTOM8` / `CUSTOM16`).
pub trait CustomPixel: sealed::Sealed + Copy + Send + Sync + 'static {
    #[doc(hidden)]
    fn to_u16(self) -> u16;
    #[doc(hidden)]
    fn from_interpolated(v: f32) -> Self;
}

impl CustomPixel for u8 {
    fn to_u16(self) -> u16 {
        u16::from(self)
    }
    fn from_interpolated(v: f32) -> Self {
        (v + 0.5) as u8
    }
}

impl CustomPixel for u16 {
    fn to_u16(self) -> u16 {
        self
    }
    fn from_interpolated(v: f32) -> Self {
        (v + 0.5) as u16
    }
}

/// A depth pixel's position in the color image and its depth in the color
/// frame (`k4a_correspondence_t`); all zero when invalid.
#[derive(Debug, Clone, Copy, Default)]
struct Vertex {
    uv: [f32; 2],
    depth: f32,
    valid: bool,
}

impl Vertex {
    /// `transformation_interpolate_correspondences`.
    fn mid(a: &Self, b: &Self) -> Self {
        Self {
            uv: [(a.uv[0] + b.uv[0]) * 0.5, (a.uv[1] + b.uv[1]) * 0.5],
            depth: (a.depth + b.depth) * 0.5,
            valid: a.valid & b.valid,
        }
    }
}

fn min2(a: f32, b: f32) -> f32 {
    if a < b { a } else { b }
}

fn max2(a: f32, b: f32) -> f32 {
    if a > b { a } else { b }
}

/// `transformation_interpolate_custom`.
fn mid_custom(c1: u16, c2: u16, nearest: u16, linear: bool) -> u16 {
    if linear { ((u32::from(c1) + u32::from(c2)) / 2) as u16 } else { nearest }
}

/// `transformation_area_function`: twice the signed area of (a, b, c).
fn area(a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> f32 {
    (c[1] - a[1]) * (b[0] - a[0]) - (c[0] - a[0]) * (b[1] - a[1])
}

/// One quad of four neighbouring depth pixels, in clockwise order
/// tl, tr, br, bl, after `transformation_check_valid_correspondences` has
/// patched a single invalid corner.
struct Quad {
    v: [Vertex; 4],
    c: [u16; 4],
}

impl Quad {
    const TL: usize = 0;
    const TR: usize = 1;
    const BR: usize = 2;
    const BL: usize = 3;

    /// `transformation_check_valid_correspondences`: `None` if two or more
    /// corners are invalid or the quad spans a depth discontinuity.
    fn new(v: [Vertex; 4], c: [u16; 4], linear: bool) -> Option<Self> {
        let (o, oc) = (v, c);
        let (mut v, mut c) = (v, c);
        let mut invalid = 0;
        if !o[Self::TL].valid {
            invalid += 1;
            v[Self::TL] = Vertex::mid(&o[Self::TR], &o[Self::BL]);
            c[Self::TL] = mid_custom(oc[Self::TR], oc[Self::BL], oc[Self::BR], linear);
        }
        if !o[Self::TR].valid {
            invalid += 1;
            v[Self::TR] = o[Self::BR];
            v[Self::BR] = Vertex::mid(&o[Self::BR], &o[Self::BL]);
            c[Self::TR] = oc[Self::BR];
            c[Self::BR] = mid_custom(oc[Self::BR], oc[Self::BL], oc[Self::BL], linear);
        }
        if !o[Self::BR].valid {
            invalid += 1;
            v[Self::BR] = Vertex::mid(&o[Self::TR], &o[Self::BL]);
            c[Self::BR] = mid_custom(c[Self::TR], c[Self::BL], c[Self::TL], linear);
        }
        if !o[Self::BL].valid {
            invalid += 1;
            v[Self::BL] = o[Self::BR];
            v[Self::BR] = Vertex::mid(&o[Self::TR], &o[Self::BR]);
            c[Self::BL] = c[Self::BR];
            c[Self::BR] = mid_custom(c[Self::TR], c[Self::BR], c[Self::TR], linear);
        }
        if invalid >= 2 {
            return None;
        }
        // Skip quads across a depth edge, while keeping steeply slanted surfaces:
        // sin(120°/512) / cos(85°), see rgbz.c.
        const SKIP_INTERPOLATION_RATIO: f32 = 0.046_934_42; // 0.04693441759f in rgbz.c (same f32)
        let d = v.map(|x| x.depth);
        let lo = min2(min2(d[0], d[1]), min2(d[2], d[3]));
        let hi = max2(max2(d[0], d[1]), max2(d[2], d[3]));
        (hi - lo <= SKIP_INTERPOLATION_RATIO * lo).then_some(Self { v, c })
    }

    /// `transformation_point_inside_quad` + `_triangle`: interpolated
    /// (depth, custom) at `p`, or `None` outside. The quad is split along
    /// tl–br; top/left edges are inclusive, bottom/right exclusive.
    fn sample(&self, p: [f32; 2], linear: bool) -> Option<(f32, f32)> {
        let (tl, br) = (&self.v[Self::TL], &self.v[Self::BR]);
        let mut a_mid = area(tl.uv, br.uv, p);
        let ccw = a_mid >= 0.0;
        let k = if ccw { Self::BL } else { Self::TR };
        let mid = &self.v[k];
        let mut a_tl = area(mid.uv, tl.uv, p);
        let mut a_br = area(br.uv, mid.uv, p);
        if !ccw {
            a_tl = -a_tl;
            a_br = -a_br;
            a_mid = -a_mid;
        }
        if !(a_tl >= 0.0 && a_br > 0.0) {
            return None;
        }
        let mut w = a_tl + a_mid + a_br;
        if w != 0.0 {
            w = 1.0 / w;
        }
        let depth = (a_tl * br.depth + a_mid * mid.depth + a_br * tl.depth) * w;
        let (c_tl, c_mid, c_br) = (self.c[Self::TL], self.c[k], self.c[Self::BR]);
        let custom = if linear {
            (a_tl * c_br as f32 + a_mid * c_mid as f32 + a_br * c_tl as f32) * w
        } else if a_tl > a_mid {
            if a_tl > a_br { c_br as f32 } else { c_tl as f32 }
        } else if a_mid > a_br {
            c_mid as f32
        } else {
            c_tl as f32
        };
        Some((depth, custom))
    }
}

/// Which camera a point or pixel is expressed in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Camera {
    Depth,
    Color,
}

/// Geometry for one depth mode + color resolution pair: libk4a's
/// `k4a_calibration_t` as returned by `k4a_device_get_calibration`, and the
/// `k4a_calibration_*_to_*` conversions on it.
///
/// 3D points are in millimetres in the named camera's frame; 2D points are
/// pixels in that camera's image ((0,0) = centre of the top-left pixel).
/// Conversions return `None` where libk4a reports `valid = 0`: behind the
/// camera, outside the lens model, or zero depth.
///
/// The image conversions ([`Transformation::color_image_to_depth_camera`])
/// need a per-pixel ray table for the depth mode, built on first use.
#[derive(Debug, Clone)]
pub struct Transformation {
    depth_mode: DepthMode,
    color_resolution: ColorResolution,
    depth: CameraCalibration,
    color: CameraCalibration,
    depth_to_color: Extrinsics,
    color_to_depth: Extrinsics,
    depth_xy: OnceLock<XyTable>,
}

impl Transformation {
    /// From the device's factory calibration (`Device::calibration`).
    pub fn new(calibration: &Calibration, depth_mode: DepthMode, color_resolution: ColorResolution) -> Result<Self> {
        let depth = depth_mode_calibration(&calibration.depth, depth_mode)?;
        let color = color_resolution_calibration(&calibration.color, color_resolution)?;
        check_model(&depth)?;
        check_model(&color)?;
        // Each camera's extrinsics map the shared reference frame into that camera
        // (`transformation_get_extrinsic_transformation`).
        let depth_to_color = color.extrinsics.after(&depth.extrinsics.inverse());
        let color_to_depth = depth.extrinsics.after(&color.extrinsics.inverse());
        Ok(Self {
            depth_mode,
            color_resolution,
            depth,
            color,
            depth_to_color,
            color_to_depth,
            depth_xy: OnceLock::new(),
        })
    }

    /// Per-pixel rays of the depth camera (libk4a's depth `xy_tables`).
    pub fn depth_xy_table(&self) -> &XyTable {
        // `new` validated the lens model, so building the table cannot fail.
        self.depth_xy.get_or_init(|| XyTable::new(&self.depth).expect("lens model checked in Transformation::new"))
    }

    /// Where depth pixel `index` with depth `depth_mm` lands in the color image,
    /// and its depth in the color camera's frame
    /// (`transformation_compute_correspondence`).
    fn correspondence(&self, xy: &XyTable, index: usize, depth_mm: u16) -> Option<([f32; 2], f32)> {
        let x = xy.x[index];
        if depth_mm == 0 || x.is_nan() {
            return None;
        }
        let z = depth_mm as f32;
        let p = self.depth_to_color.apply([x * z, xy.y[index] * z, z]);
        if p[2] <= 0.0 {
            return None;
        }
        let uv = project_internal(&self.color, [p[0] / p[2], p[1] / p[2]])?.uv;
        Some((uv, p[2]))
    }

    fn check_len(got: usize, expected: usize) -> Result<()> {
        if got != expected {
            return Err(TransformError::SizeMismatch { got, expected });
        }
        Ok(())
    }

    /// The color image resampled into the depth camera's geometry
    /// (`k4a_transformation_color_image_to_depth_camera`): for each depth pixel,
    /// the color it sees, so the result lines up pixel for pixel with
    /// `depth_mm`.
    ///
    /// `depth_mm` is a depth image for this transformation's depth mode;
    /// `color_bgra` a tightly packed BGRA image at its color resolution (as in
    /// `ColorFrame::data`). Returns BGRA in the depth geometry. Pixels with no
    /// depth, or that fall outside the color image, are `[0, 0, 0, 0]`; a real
    /// black pixel is returned as `[1, 0, 0, 0]` so the two stay distinct.
    pub fn color_image_to_depth_camera(&self, depth_mm: &[u16], color_bgra: &[u8]) -> Result<Vec<u8>> {
        let xy = self.depth_xy_table();
        Self::check_len(depth_mm.len(), xy.x.len())?;
        let (cw, ch) = (self.color.width as usize, self.color.height as usize);
        Self::check_len(color_bgra.len(), cw * ch * 4)?;
        let stride = cw * 4;
        let mut out = vec![0u8; depth_mm.len() * 4];
        out.par_chunks_mut(4).zip(depth_mm.par_iter()).enumerate().for_each(|(i, (px, &d))| {
            let Some((uv, _)) = self.correspondence(xy, i, d) else { return };
            let (u0, v0) = (uv[0].floor() as i32, uv[1].floor() as i32);
            if u0 < 0 || v0 < 0 || u0 + 1 >= cw as i32 || v0 + 1 >= ch as i32 {
                return;
            }
            // transformation_bilinear_interpolation, per channel.
            let (fx, fy) = (uv[0] - u0 as f32, uv[1] - v0 as f32);
            let top = v0 as usize * stride + 4 * u0 as usize;
            for (c, out) in px.iter_mut().enumerate() {
                let at = |i: usize| color_bgra[i + c] as f32;
                let x0 = (1.0 - fx) * at(top) + fx * at(top + 4);
                let x1 = (1.0 - fx) * at(top + stride) + fx * at(top + stride + 4);
                *out = ((1.0 - fy) * x0 + fy * x1 + 0.5) as u8;
            }
            if px == [0, 0, 0, 0] {
                px[0] = 1;
            }
        });
        Ok(out)
    }

    pub fn depth_mode(&self) -> DepthMode {
        self.depth_mode
    }

    pub fn color_resolution(&self) -> ColorResolution {
        self.color_resolution
    }

    /// Mode-specific intrinsics (pixels) and image size of `camera`.
    pub fn camera(&self, camera: Camera) -> &CameraCalibration {
        match camera {
            Camera::Depth => &self.depth,
            Camera::Color => &self.color,
        }
    }

    /// The rigid transform taking points in `from` into `to`.
    pub fn extrinsics(&self, from: Camera, to: Camera) -> Extrinsics {
        match (from, to) {
            (Camera::Depth, Camera::Color) => self.depth_to_color,
            (Camera::Color, Camera::Depth) => self.color_to_depth,
            _ => Extrinsics::IDENTITY,
        }
    }

    /// The depth image re-rendered from the color camera's viewpoint
    /// (`k4a_transformation_depth_image_to_color_camera`): an image at the color
    /// resolution whose pixels hold depth in millimetres (along the color
    /// camera's axis), 0 where nothing was seen.
    ///
    /// Neighbouring depth pixels are drawn as small triangles and interpolated,
    /// so the sparser depth grid fills the color grid without holes; where
    /// surfaces overlap the nearest wins, and quads spanning a depth edge are
    /// left empty rather than smeared across it.
    pub fn depth_image_to_color_camera(&self, depth_mm: &[u16]) -> Result<Vec<u16>> {
        Ok(self.depth_to_color::<u16>(depth_mm, None, Interpolation::Linear, 0)?.0)
    }

    /// [`Transformation::depth_image_to_color_camera`] that also carries a
    /// per-depth-pixel image along (`k4a_transformation_depth_image_to_color_camera_custom`),
    /// e.g. IR (`u16`) or a segmentation mask (`u8`). Returns (depth, custom),
    /// both at the color resolution; custom pixels nothing landed on are `invalid`.
    pub fn depth_image_to_color_camera_custom<T: CustomPixel>(
        &self,
        depth_mm: &[u16],
        custom: &[T],
        interpolation: Interpolation,
        invalid: T,
    ) -> Result<(Vec<u16>, Vec<T>)> {
        Self::check_len(custom.len(), depth_mm.len())?;
        self.depth_to_color(depth_mm, Some(custom), interpolation, invalid)
    }

    /// `transformation_depth_to_color`.
    fn depth_to_color<T: CustomPixel>(
        &self,
        depth_mm: &[u16],
        custom: Option<&[T]>,
        interpolation: Interpolation,
        invalid: T,
    ) -> Result<(Vec<u16>, Vec<T>)> {
        let xy = self.depth_xy_table();
        Self::check_len(depth_mm.len(), xy.x.len())?;
        let (dw, dh) = (xy.width as usize, xy.height as usize);
        let (cw, ch) = (self.color.width as usize, self.color.height as usize);
        let linear = interpolation == Interpolation::Linear;

        // Every depth pixel's correspondence is independent: compute them in parallel.
        let verts: Vec<Vertex> = depth_mm
            .par_iter()
            .enumerate()
            .map(|(i, &d)| {
                self.correspondence(xy, i, d).map_or_else(Vertex::default, |(uv, depth)| Vertex {
                    uv,
                    depth,
                    valid: true,
                })
            })
            .collect();

        let mut out = vec![0u16; cw * ch];
        let mut out_custom = vec![invalid; if custom.is_some() { cw * ch } else { 0 }];
        // Drawing is order-dependent (on equal depth the first quad wins), so it
        // stays serial and in libk4a's order.
        for y in 1..dh {
            for x in 1..dw {
                let idx = [(y - 1) * dw + x - 1, (y - 1) * dw + x, y * dw + x, y * dw + x - 1];
                let c = custom.map_or([0; 4], |cu| idx.map(|i| cu[i].to_u16()));
                let Some(q) = Quad::new(idx.map(|i| verts[i]), c, linear) else { continue };
                let us = q.v.map(|v| v.uv[0]);
                let vs = q.v.map(|v| v.uv[1]);
                let x0 = (min2(min2(us[0], us[1]), min2(us[2], us[3])).ceil() as i32).max(0) as usize;
                let y0 = (min2(min2(vs[0], vs[1]), min2(vs[2], vs[3])).ceil() as i32).max(0) as usize;
                let x1 = (max2(max2(us[0], us[1]), max2(us[2], us[3])).ceil() as i32).clamp(0, cw as i32) as usize;
                let y1 = (max2(max2(vs[0], vs[1]), max2(vs[2], vs[3])).ceil() as i32).clamp(0, ch as i32) as usize;
                for py in y0..y1 {
                    for px in x0..x1 {
                        let Some((d, cv)) = q.sample([px as f32, py as f32], linear) else { continue };
                        let d = (d + 0.5) as u16;
                        let o = &mut out[py * cw + px];
                        if *o == 0 || d < *o {
                            *o = d;
                            if custom.is_some() {
                                out_custom[py * cw + px] = T::from_interpolated(cv);
                            }
                        }
                    }
                }
            }
        }
        Ok((out, out_custom))
    }

    /// `k4a_calibration_3d_to_3d`.
    pub fn point_3d_to_3d(&self, point_mm: [f32; 3], from: Camera, to: Camera) -> [f32; 3] {
        if from == to { point_mm } else { self.extrinsics(from, to).apply(point_mm) }
    }

    /// `k4a_calibration_2d_to_3d`: a pixel in `from` at `depth_mm` along its
    /// optical axis, as a 3D point in `to`.
    pub fn point_2d_to_3d(&self, pixel: [f32; 2], depth_mm: f32, from: Camera, to: Camera) -> Option<[f32; 3]> {
        if depth_mm == 0.0 {
            return None;
        }
        let xy = unproject_unchecked(self.camera(from), pixel)?;
        let p = [xy[0] * depth_mm, xy[1] * depth_mm, depth_mm];
        Some(self.point_3d_to_3d(p, from, to))
    }

    /// `k4a_calibration_3d_to_2d`: a 3D point in `from`, projected into `to`'s image.
    pub fn point_3d_to_2d(&self, point_mm: [f32; 3], from: Camera, to: Camera) -> Option<[f32; 2]> {
        let p = self.point_3d_to_3d(point_mm, from, to);
        if p[2] <= 0.0 {
            return None;
        }
        project_internal(self.camera(to), [p[0] / p[2], p[1] / p[2]]).map(|pr| pr.uv)
    }

    /// `k4a_calibration_2d_to_2d`: where a pixel in `from`, seen at `depth_mm`,
    /// lands in `to`'s image.
    pub fn point_2d_to_2d(&self, pixel: [f32; 2], depth_mm: f32, from: Camera, to: Camera) -> Option<[f32; 2]> {
        if from == to {
            return Some(pixel);
        }
        let p = self.point_2d_to_3d(pixel, depth_mm, from, to)?;
        self.point_3d_to_2d(p, to, to)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::calib::{Extrinsics, IntrinsicParams};

    /// Intrinsics from a retail unit's depth camera (normalised, 1024x1024).
    fn retail_depth() -> CameraCalibration {
        CameraCalibration {
            width: 1024,
            height: 1024,
            metric_radius: 1.74,
            model: DistortionModel::BrownConrady,
            parameter_count: 14,
            intrinsics: IntrinsicParams::from_slice(&[
                0.5035, 0.5038, 0.4927, 0.4929, 0.5331, -0.0054, -0.0014, 0.8768, 0.0983, -0.008, 0.0, 0.0, -0.0001,
                0.00005,
            ]),
            extrinsics: Extrinsics { rotation: [1., 0., 0., 0., 1., 0., 0., 0., 1.], translation_mm: [0.0; 3] },
        }
    }

    #[test]
    fn nfov_mode_specific_intrinsics() {
        let c = depth_mode_calibration(&retail_depth(), DepthMode::NfovUnbinned).unwrap();
        assert_eq!((c.width, c.height), (640, 576));
        let p = c.intrinsics;
        assert!((p.cx - (0.5035 * 1024.0 - 192.0 - 0.5)).abs() < 1e-3);
        assert!((p.cy - (0.5038 * 1024.0 - 180.0 - 0.5)).abs() < 1e-3);
        assert!((p.fx - 0.4927 * 1024.0).abs() < 1e-3);
        let b = depth_mode_calibration(&retail_depth(), DepthMode::NfovBinned).unwrap();
        assert!((b.intrinsics.fx - 0.4927 * 512.0).abs() < 1e-3);
        assert!((b.intrinsics.cx - (0.5035 * 512.0 - 96.0 - 0.5)).abs() < 1e-3);
    }

    #[test]
    fn principal_point_unprojects_to_optical_axis() {
        let c = depth_mode_calibration(&retail_depth(), DepthMode::NfovUnbinned).unwrap();
        let xy = unproject(&c, [c.intrinsics.cx, c.intrinsics.cy]).unwrap().unwrap();
        assert!(xy[0].abs() < 1e-6 && xy[1].abs() < 1e-6, "{xy:?}");
    }

    #[test]
    fn unproject_then_project_round_trips() {
        for mode in DepthMode::ALL {
            let c = depth_mode_calibration(&retail_depth(), mode).unwrap();
            let t = XyTable::new(&c).unwrap();
            let (w, h) = (c.width as usize, c.height as usize);
            let mut checked = 0;
            for v in (0..h).step_by(7) {
                for u in (0..w).step_by(7) {
                    let i = v * w + u;
                    if t.x[i].is_nan() {
                        continue;
                    }
                    let z = 1500.0;
                    let uv = project(&c, [t.x[i] * z, t.y[i] * z, z]).unwrap().unwrap();
                    assert!(
                        (uv[0] - u as f32).abs() < 2e-3 && (uv[1] - v as f32).abs() < 2e-3,
                        "{mode:?} ({u},{v}) → {uv:?}"
                    );
                    checked += 1;
                }
            }
            // NFOV is fully inside the lens's valid radius; WFOV loses only the far corners.
            let valid = t.x.iter().filter(|x| !x.is_nan()).count() as f64 / t.x.len() as f64;
            assert!(valid > 0.75, "{mode:?}: only {:.1}% valid", valid * 100.0);
            assert!(checked > 100);
        }
    }

    #[test]
    fn color_modes_have_their_output_size_and_round_trip() {
        let cal = Calibration::from_json(include_bytes!("../tests/fixtures/TestCalibration.json")).unwrap();
        for res in ColorResolution::ALL {
            let t = Transformation::new(&cal, DepthMode::NfovUnbinned, res).unwrap();
            let c = t.camera(Camera::Color);
            assert_eq!((c.width, c.height), res.size(), "{res:?}");
            // Depth pixel at 1.5 m → color pixel → back to depth at the color-frame depth.
            let px = [320.0, 288.0];
            let p = t.point_2d_to_3d(px, 1500.0, Camera::Depth, Camera::Color).unwrap();
            let uv = t.point_3d_to_2d(p, Camera::Color, Camera::Color).unwrap();
            let back = t.point_2d_to_2d(uv, p[2], Camera::Color, Camera::Depth).unwrap();
            assert!((back[0] - px[0]).abs() < 0.01 && (back[1] - px[1]).abs() < 0.01, "{res:?}: {back:?}");
        }
        let e = Transformation::new(&cal, DepthMode::WfovBinned, ColorResolution::R720p).unwrap();
        let id = e.extrinsics(Camera::Depth, Camera::Color).after(&e.extrinsics(Camera::Color, Camera::Depth));
        for (a, b) in id.rotation.iter().zip(Extrinsics::IDENTITY.rotation) {
            assert!((a - b).abs() < 1e-6);
        }
        assert!(id.translation_mm.iter().all(|t| t.abs() < 1e-3), "{id:?}");
    }

    #[test]
    fn point_cloud_matches_libk4a_rounding() {
        let c = depth_mode_calibration(&retail_depth(), DepthMode::NfovBinned).unwrap();
        let t = XyTable::new(&c).unwrap();
        let n = t.x.len();
        let mut depth = vec![0u16; n];
        let centre = (c.height as usize / 2) * c.width as usize + c.width as usize / 2;
        depth[centre] = 2000;
        let pc = t.point_cloud_i16(&depth).unwrap();
        assert_eq!(pc[centre][2], 2000);
        assert_eq!(pc[centre][0], (t.x[centre] * 2000.0 + 0.5).floor() as i16);
        assert_eq!(pc[0], [0, 0, 0]);
        assert_eq!(t.points(&depth).unwrap().len(), 1);
        assert!(t.point_cloud_i16(&depth[1..]).is_err());
    }
}
