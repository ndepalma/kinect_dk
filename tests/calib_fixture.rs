//! `fixtures/TestCalibration.json` is copied from the MIT-licensed Azure Kinect
//! Sensor SDK (`src/csharp/Tests/UnitTests/TestCalibration.json`).

use k4a::calib::{Calibration, DistortionModel};

const FIXTURE: &[u8] = include_bytes!("fixtures/TestCalibration.json");

#[test]
fn parses_sdk_fixture() {
    let c = Calibration::from_json(FIXTURE).expect("fixture parses");
    assert_eq!(c.serial.as_deref(), Some("000263385112"));

    assert_eq!((c.depth.width, c.depth.height), (1024, 1024));
    assert_eq!((c.color.width, c.color.height), (4096, 3072));
    // This fixture is from a pre-production "Eden-EV2" unit; retail units report BrownConrady.
    assert_eq!(c.depth.model, DistortionModel::Rational6KT);
    assert_eq!(c.depth.parameter_count, 15);
    // Depth camera is the reference frame.
    assert_eq!(c.depth.extrinsics.rotation, [1., 0., 0., 0., 1., 0., 0., 0., 1.]);
    assert_eq!(c.depth.extrinsics.translation_mm, [0., 0., 0.]);
    // Color metric radius of 0 is replaced with libk4a's default.
    assert_eq!(c.color.metric_radius, 1.7);
    // Color sits a few cm from depth; translation must be in mm, not m.
    let t = c.color.extrinsics.translation_mm;
    let dist = (t[0] * t[0] + t[1] * t[1] + t[2] * t[2]).sqrt();
    assert!((10.0..100.0).contains(&dist), "depth→color baseline {dist} mm");

    assert_eq!(c.gyro.model_type_mask, 16.0);
    assert_eq!(c.accel.model_type_mask, 56.0);
}

#[test]
fn tolerates_trailing_nuls_like_the_device_sends() {
    let mut buf = FIXTURE.to_vec();
    buf.extend([0u8; 64]);
    Calibration::from_json(&buf).unwrap();
}

#[test]
fn imu_temperature_model_is_cubic() {
    let c = Calibration::from_json(FIXTURE).unwrap();
    let (b0, m0) = c.accel.at_temperature(0.0);
    assert_eq!(b0[0], c.accel.bias_temperature_model[0]);
    assert_eq!(m0[0], c.accel.mixing_matrix_temperature_model[0]);
}
