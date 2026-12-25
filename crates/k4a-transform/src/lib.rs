//! Camera geometry for the Azure Kinect: a port of libk4a's
//! `src/transformation/{mode_specific_calibration,intrinsic_transformation}.c`
//! and the depth → point cloud path in `rgbz.c` / `transformation.c` (MIT).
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

#![forbid(unsafe_code)]

use k4a_calib::{CameraCalibration, DistortionModel};
use k4a_proto::DepthMode;
use rayon::prelude::*;

#[derive(Debug, thiserror::Error, PartialEq)]
pub enum TransformError {
    #[error("unsupported lens model {0:?} (need Brown-Conrady or Rational 6KT with ≥ 14 parameters)")]
    UnsupportedModel(DistortionModel),
    #[error("depth calibration is {0}x{1}, expected the raw 1024x1024 sensor")]
    UnexpectedRawResolution(u32, u32),
    #[error("focal length must be positive (fx {0}, fy {1})")]
    BadFocalLength(f32, f32),
    #[error("depth image has {got} pixels, the table expects {expected}")]
    SizeMismatch { got: usize, expected: usize },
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

/// `transformation_get_mode_specific_camera_calibration` with
/// `pixelized_zero_centered_output = true`.
fn mode_specific(raw: &CameraCalibration, m: ModeInfo) -> CameraCalibration {
    let mut c = raw.clone();
    let p = &mut c.intrinsics;
    let cx = p.cx * m.binned[0] as f32 - m.crop_offset[0] as f32;
    let cy = p.cy * m.binned[1] as f32 - m.crop_offset[1] as f32;
    p.fx *= m.binned[0] as f32;
    p.fy *= m.binned[1] as f32;
    // 0-cornered → 0-centred (OpenCV convention).
    p.cx = cx - 0.5;
    p.cy = cy - 0.5;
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
    Ok(mode_specific(raw, depth_mode_info(mode)))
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

#[cfg(test)]
mod tests {
    use super::*;
    use k4a_calib::{Extrinsics, IntrinsicParams};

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
