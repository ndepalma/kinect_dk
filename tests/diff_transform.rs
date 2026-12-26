//! Differential tests: `k4a::transform` vs libk4a's own transformation code
//! (vendored C, `dev/k4a-transform-ref`).
//!
//! Calibrations: the SDK's test fixture (pre-production, Rational 6KT), a
//! retail-like Brown-Conrady variant, and a legacy 16:9 color calibration. Set
//! `K4A_CALIBRATION_JSON=/path/to/calibration.json` to add a real device's
//! (e.g. saved with `cargo run --example info -- --save-calibration`).

mod common;

use common::Rng;
use k4a::ColorResolution;
use k4a::calib::{Calibration, CameraCalibration, DistortionModel, IntrinsicParams};
use k4a::proto::DepthMode;
use k4a::transform::{Camera, Transformation};
use k4a_transform_ref as c;
use std::os::raw::c_int;

const FIXTURE: &[u8] = include_bytes!("fixtures/TestCalibration.json");

fn c_camera(cam: &CameraCalibration) -> c::k4a_calibration_camera_t {
    let p = &cam.intrinsics;
    c::k4a_calibration_camera_t {
        extrinsics: c::k4a_calibration_extrinsics_t {
            rotation: cam.extrinsics.rotation,
            translation: cam.extrinsics.translation_mm,
        },
        intrinsics: c::k4a_calibration_intrinsics_t {
            model_type: match cam.model {
                DistortionModel::Theta => 1,
                DistortionModel::Polynomial3K => 2,
                DistortionModel::Rational6KT => c::LENS_RATIONAL_6KT,
                DistortionModel::BrownConrady => c::LENS_BROWN_CONRADY,
            },
            parameter_count: cam.parameter_count as u32,
            parameters: [
                p.cx,
                p.cy,
                p.fx,
                p.fy,
                p.k1,
                p.k2,
                p.k3,
                p.k4,
                p.k5,
                p.k6,
                p.codx,
                p.cody,
                p.p2,
                p.p1,
                p.metric_radius,
            ],
        },
        resolution_width: cam.width as c_int,
        resolution_height: cam.height as c_int,
        metric_radius: cam.metric_radius,
    }
}

fn depth_mode_c(mode: DepthMode) -> c_int {
    DepthMode::ALL.iter().position(|&m| m == mode).unwrap() as c_int + 1
}

fn color_resolution_c(res: ColorResolution) -> c_int {
    ColorResolution::ALL.iter().position(|&r| r == res).unwrap() as c_int + 1
}

fn camera_c(cam: Camera) -> c_int {
    match cam {
        Camera::Depth => c::CAL_DEPTH,
        Camera::Color => c::CAL_COLOR,
    }
}

/// A retail unit uses Brown-Conrady for both cameras (14 parameters).
fn brown_conrady(mut cal: Calibration) -> Calibration {
    cal.depth.model = DistortionModel::BrownConrady;
    cal.depth.parameter_count = 14;
    cal.depth.intrinsics = IntrinsicParams::from_slice(&[
        0.5035, 0.5038, 0.4927, 0.4929, 0.5331, -0.0054, -0.0014, 0.8768, 0.0983, -0.008, 0.0, 0.0, -0.0001, 0.00005,
    ]);
    cal.color.model = DistortionModel::BrownConrady;
    cal.color.parameter_count = 14;
    cal.color.intrinsics = IntrinsicParams::from_slice(&[
        0.4993, 0.5047, 0.4776, 0.6368, 0.0714, -0.0565, 0.0179, 0.0, 0.0, 0.0, 0.0, 0.0, 0.00031, -0.00021,
    ]);
    cal
}

/// Early devices calibrated the color camera in 16:9 (4096x2304).
fn legacy_16_9(mut cal: Calibration) -> Calibration {
    cal.color.height = 2304;
    cal
}

fn calibrations() -> Vec<(String, Calibration)> {
    let fixture = Calibration::from_json(FIXTURE).unwrap();
    let mut v = vec![
        ("fixture (Rational 6KT)".to_owned(), fixture.clone()),
        ("Brown-Conrady".to_owned(), brown_conrady(fixture.clone())),
        ("legacy 16:9 color".to_owned(), legacy_16_9(brown_conrady(fixture))),
    ];
    if let Ok(path) = std::env::var("K4A_CALIBRATION_JSON") {
        let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"));
        v.push((format!("device ({path})"), Calibration::from_json(&bytes).unwrap()));
    }
    v
}

fn c_calibration(cal: &Calibration, mode: DepthMode, res: ColorResolution) -> c::k4a_calibration_t {
    c::mode_specific_calibration(
        &c_camera(&cal.depth),
        &c_camera(&cal.color),
        depth_mode_c(mode),
        color_resolution_c(res),
    )
    .expect("libk4a accepts the calibration")
}

fn bits<const N: usize>(v: [f32; N]) -> [u32; N] {
    v.map(f32::to_bits)
}

#[test]
fn ffi_layout_matches_c() {
    assert!(c::layout_matches());
}

#[test]
fn mode_specific_calibration_matches() {
    for (name, cal) in calibrations() {
        for mode in DepthMode::ALL {
            for res in ColorResolution::ALL {
                let ours = Transformation::new(&cal, mode, res).unwrap();
                let theirs = c_calibration(&cal, mode, res);
                for (cam, tc) in [
                    (Camera::Depth, &theirs.depth_camera_calibration),
                    (Camera::Color, &theirs.color_camera_calibration),
                ] {
                    let oc = c_camera(ours.camera(cam));
                    let what = format!("{name}, {mode:?}, {res:?}, {cam:?}");
                    assert_eq!(
                        (oc.resolution_width, oc.resolution_height),
                        (tc.resolution_width, tc.resolution_height),
                        "{what}"
                    );
                    assert_eq!(bits(oc.intrinsics.parameters), bits(tc.intrinsics.parameters), "{what}");
                }
                for (from, to) in [(Camera::Depth, Camera::Color), (Camera::Color, Camera::Depth)] {
                    let e = ours.extrinsics(from, to);
                    let te = theirs.extrinsics[camera_c(from) as usize][camera_c(to) as usize];
                    let what = format!("{name}, {from:?}→{to:?}");
                    assert_eq!(bits(e.rotation), bits(te.rotation), "{what}");
                    assert_eq!(bits(e.translation_mm), bits(te.translation), "{what}");
                }
            }
        }
    }
}

/// Outcome of one point conversion: `None` = invalid.
type Out<const N: usize> = Option<[u32; N]>;

fn c_2d_to_3d(cal: &c::k4a_calibration_t, p: [f32; 2], d: f32, from: Camera, to: Camera) -> Out<3> {
    let (mut out, mut valid) = ([0f32; 3], 0);
    // SAFETY: pointers to live arrays of the sizes libk4a reads/writes.
    let r = unsafe {
        c::transformation_2d_to_3d(cal, p.as_ptr(), d, camera_c(from), camera_c(to), out.as_mut_ptr(), &mut valid)
    };
    assert_eq!(r, c::K4A_RESULT_SUCCEEDED);
    (valid != 0).then(|| bits(out))
}

fn c_3d_to_2d(cal: &c::k4a_calibration_t, p: [f32; 3], from: Camera, to: Camera) -> Out<2> {
    let (mut out, mut valid) = ([0f32; 2], 0);
    // SAFETY: as above.
    let r = unsafe {
        c::transformation_3d_to_2d(cal, p.as_ptr(), camera_c(from), camera_c(to), out.as_mut_ptr(), &mut valid)
    };
    assert_eq!(r, c::K4A_RESULT_SUCCEEDED);
    (valid != 0).then(|| bits(out))
}

fn c_2d_to_2d(cal: &c::k4a_calibration_t, p: [f32; 2], d: f32, from: Camera, to: Camera) -> Out<2> {
    let (mut out, mut valid) = ([0f32; 2], 0);
    // SAFETY: as above.
    let r = unsafe {
        c::transformation_2d_to_2d(cal, p.as_ptr(), d, camera_c(from), camera_c(to), out.as_mut_ptr(), &mut valid)
    };
    assert_eq!(r, c::K4A_RESULT_SUCCEEDED);
    (valid != 0).then(|| bits(out))
}

fn c_3d_to_3d(cal: &c::k4a_calibration_t, p: [f32; 3], from: Camera, to: Camera) -> [u32; 3] {
    let mut out = [0f32; 3];
    // SAFETY: as above.
    let r = unsafe { c::transformation_3d_to_3d(cal, p.as_ptr(), camera_c(from), camera_c(to), out.as_mut_ptr()) };
    assert_eq!(r, c::K4A_RESULT_SUCCEEDED);
    bits(out)
}

#[test]
fn point_conversions_match() {
    let pairs = [(Camera::Depth, Camera::Color), (Camera::Color, Camera::Depth), (Camera::Depth, Camera::Depth)];
    let mut r = Rng(0x5eed);
    let mut counts = [0usize; 2]; // [valid, invalid] 2d→2d outcomes, to show both paths ran
    for (name, cal) in calibrations() {
        for mode in DepthMode::ALL {
            for res in ColorResolution::ALL {
                let ours = Transformation::new(&cal, mode, res).unwrap();
                let theirs = c_calibration(&cal, mode, res);
                for _ in 0..200 {
                    for (from, to) in pairs {
                        let src = ours.camera(from);
                        // Pixels a little beyond the image, so edge/invalid cases are exercised.
                        let px = [r.f(-20.0, src.width as f32 + 20.0), r.f(-20.0, src.height as f32 + 20.0)];
                        let d = if r.next().is_multiple_of(16) { 0.0 } else { r.f(200.0, 6000.0) };
                        let p3 = [r.f(-3000.0, 3000.0), r.f(-3000.0, 3000.0), r.f(-500.0, 6000.0)];
                        let what = format!("{name}, {mode:?}, {res:?}, {from:?}→{to:?}, px {px:?}, d {d}, p3 {p3:?}");

                        assert_eq!(
                            bits(ours.point_3d_to_3d(p3, from, to)),
                            c_3d_to_3d(&theirs, p3, from, to),
                            "3d→3d {what}"
                        );
                        assert_eq!(
                            ours.point_2d_to_3d(px, d, from, to).map(bits),
                            c_2d_to_3d(&theirs, px, d, from, to),
                            "2d→3d {what}"
                        );
                        assert_eq!(
                            ours.point_3d_to_2d(p3, from, to).map(bits),
                            c_3d_to_2d(&theirs, p3, from, to),
                            "3d→2d {what}"
                        );
                        let o = ours.point_2d_to_2d(px, d, from, to).map(bits);
                        assert_eq!(o, c_2d_to_2d(&theirs, px, d, from, to), "2d→2d {what}");
                        counts[o.is_none() as usize] += 1;
                    }
                }
            }
        }
    }
    assert!(counts[0] > 1000 && counts[1] > 100, "valid/invalid 2d→2d: {counts:?}");
}

/// A plausible depth image: a tilted plane with a box in front, speckle noise
/// and dropouts, so neighbouring pixels map to nearby but distinct color pixels.
fn synthetic_depth(r: &mut Rng, w: usize, h: usize) -> Vec<u16> {
    let (base, tilt) = (r.f(800.0, 3000.0), r.f(-1.5, 1.5));
    (0..w * h)
        .map(|i| {
            let (x, y) = ((i % w) as f32, (i / w) as f32);
            if r.next().is_multiple_of(20) {
                return 0;
            }
            let in_box = (x - w as f32 / 2.0).abs() < w as f32 / 6.0 && (y - h as f32 / 2.0).abs() < h as f32 / 6.0;
            let d = if in_box { base * 0.6 } else { base + tilt * (x - y) };
            (d + r.f(-4.0, 4.0)).max(0.0) as u16
        })
        .collect()
}

/// (depth mode, color resolution) pairs: every mode at one resolution, and
/// every resolution at one mode, which covers all code paths without 30 full runs.
fn image_cases() -> Vec<(DepthMode, ColorResolution)> {
    let mut v: Vec<_> = DepthMode::ALL.iter().map(|&m| (m, ColorResolution::R720p)).collect();
    v.extend(ColorResolution::ALL.iter().skip(1).map(|&r| (DepthMode::NfovUnbinned, r)));
    v
}

#[test]
fn color_image_to_depth_camera_matches() {
    let mut r = Rng(0xc010);
    for (name, cal) in calibrations() {
        for (mode, res) in image_cases() {
            let ours = Transformation::new(&cal, mode, res).unwrap();
            let theirs = c::RefTransformation::new(&c_calibration(&cal, mode, res)).unwrap();
            let d = ours.camera(Camera::Depth);
            let col = ours.camera(Camera::Color);
            let depth = synthetic_depth(&mut r, d.width as usize, d.height as usize);
            let mut bgra = vec![0u8; (col.width * col.height * 4) as usize];
            r.fill(&mut bgra);
            // A patch of true black, which must come back as (1,0,0,0).
            bgra[..col.width as usize * 4 * 8].fill(0);

            let a = ours.color_image_to_depth_camera(&depth, &bgra).unwrap();
            let b = theirs.color_image_to_depth_camera(&depth, &bgra).unwrap();
            let what = format!("{name}, {mode:?}, {res:?}");
            let differ = a.chunks(4).zip(b.chunks(4)).filter(|(x, y)| x != y).count();
            assert_eq!(differ, 0, "{what}: {differ} of {} pixels differ", a.len() / 4);
            let filled = a.chunks(4).filter(|p| p != &[0, 0, 0, 0]).count();
            assert!(filled > a.len() / 4 / 4, "{what}: only {filled} pixels got a color");
        }
    }
}

fn count_diff<T: PartialEq>(a: &[T], b: &[T]) -> usize {
    a.iter().zip(b).filter(|(x, y)| x != y).count()
}

#[test]
fn depth_image_to_color_camera_matches() {
    use k4a::transform::Interpolation;
    let mut r = Rng(0xde97);
    let mut filled_total = 0usize;
    for (name, cal) in calibrations() {
        for (mode, res) in image_cases() {
            let ours = Transformation::new(&cal, mode, res).unwrap();
            let theirs = c::RefTransformation::new(&c_calibration(&cal, mode, res)).unwrap();
            let d = ours.camera(Camera::Depth);
            let depth = synthetic_depth(&mut r, d.width as usize, d.height as usize);
            let what = format!("{name}, {mode:?}, {res:?}");

            let a = ours.depth_image_to_color_camera(&depth).unwrap();
            let b = theirs.depth_image_to_color_camera(&depth).unwrap();
            assert_eq!(count_diff(&a, &b), 0, "{what}: depth differs");
            let filled = a.iter().filter(|&&v| v > 0).count();
            assert!(filled > a.len() / 8, "{what}: only {filled} color pixels got depth");
            filled_total += filled;

            // IR-like 16-bit custom image, both interpolations, with an unusual invalid value.
            let ir: Vec<u16> = (0..depth.len()).map(|_| (r.next() >> 50) as u16).collect();
            for (interp, ci) in [(Interpolation::Linear, c::INTERP_LINEAR), (Interpolation::Nearest, c::INTERP_NEAREST)]
            {
                let (ad, ac) = ours.depth_image_to_color_camera_custom(&depth, &ir, interp, 0xBEEF).unwrap();
                let (bd, bc) = theirs.depth_image_to_color_camera_custom16(&depth, &ir, ci, 0xBEEF).unwrap();
                assert_eq!(count_diff(&ad, &bd), 0, "{what}, {interp:?}: depth differs");
                assert_eq!(count_diff(&ac, &bc), 0, "{what}, {interp:?}: custom16 differs");
            }

            // 8-bit labels (e.g. a segmentation mask) with nearest-neighbour.
            let labels: Vec<u8> = (0..depth.len()).map(|i| (i / 997 % 7) as u8 * 30).collect();
            let (ad, ac) =
                ours.depth_image_to_color_camera_custom(&depth, &labels, Interpolation::Nearest, 255).unwrap();
            let (bd, bc) = theirs.depth_image_to_color_camera_custom8(&depth, &labels, c::INTERP_NEAREST, 255).unwrap();
            assert_eq!(count_diff(&ad, &bd), 0, "{what}: depth differs (custom8)");
            assert_eq!(count_diff(&ac, &bc), 0, "{what}: custom8 differs");
        }
    }
    assert!(filled_total > 0);
}
