//! Factory calibration stored on the device and returned by the depth MCU's
//! `DEPTH_READ_CALIBRATION_DATA` command (port of libk4a `src/calibration/calibration.c`).
//!
//! Two layers:
//! * [`raw`]: serde mirror of the JSON exactly as the device sends it.
//! * [`Calibration`]: typed view with the same conventions as libk4a's
//!   `k4a_calibration_camera_t` / `k4a_calibration_imu_t` (extrinsic translations in **mm**).
//!
//! Intrinsics here are the *factory* (sensor-native, normalized) values. Mode-specific
//! intrinsics (per depth mode / color resolution) are derived later by the transform crate.

use serde::Deserialize;

#[derive(Debug, thiserror::Error)]
pub enum CalibError {
    #[error("calibration JSON is invalid: {0}")]
    Json(#[from] serde_json::Error),
    #[error("calibration JSON has no {0}")]
    Missing(&'static str),
    #[error("unknown lens distortion model {0:?}")]
    UnknownModel(String),
    #[error("{what} has {got} values, expected {expected}")]
    BadLength { what: &'static str, got: usize, expected: usize },
}

pub mod raw {
    use super::*;

    #[derive(Debug, Clone, Deserialize)]
    pub struct Root {
        #[serde(rename = "CalibrationInformation")]
        pub calibration_information: Information,
    }

    #[derive(Debug, Clone, Deserialize)]
    #[serde(rename_all = "PascalCase")]
    pub struct Information {
        pub cameras: Vec<Camera>,
        #[serde(default)]
        pub inertial_sensors: Vec<InertialSensor>,
        pub metadata: Option<Metadata>,
    }

    #[derive(Debug, Clone, Deserialize)]
    #[serde(rename_all = "PascalCase")]
    pub struct Camera {
        pub intrinsics: Intrinsics,
        pub location: String,
        pub purpose: Option<String>,
        pub metric_radius: f32,
        pub rt: Rt,
        pub sensor_height: u32,
        pub sensor_width: u32,
        pub shutter: Option<String>,
        pub thermal_adjustment_params: Option<ThermalAdjustment>,
    }

    #[derive(Debug, Clone, Deserialize)]
    #[serde(rename_all = "PascalCase")]
    pub struct Intrinsics {
        pub model_parameter_count: usize,
        pub model_parameters: Vec<f32>,
        pub model_type: String,
    }

    #[derive(Debug, Clone, Deserialize)]
    #[serde(rename_all = "PascalCase")]
    pub struct ThermalAdjustment {
        pub params: Vec<f32>,
    }

    #[derive(Debug, Clone, Deserialize)]
    #[serde(rename_all = "PascalCase")]
    pub struct Rt {
        pub rotation: Vec<f32>,
        pub translation: Vec<f32>,
    }

    #[derive(Debug, Clone, Deserialize)]
    #[serde(rename_all = "PascalCase")]
    pub struct InertialSensor {
        pub bias_temperature_model: Vec<f32>,
        pub bias_uncertainty: Vec<f32>,
        pub id: Option<String>,
        pub mixing_matrix_temperature_model: Vec<f32>,
        pub model_type_mask: f64,
        pub noise: Vec<f32>,
        pub rt: Rt,
        pub second_order_scaling: Vec<f32>,
        pub sensor_type: String,
        pub temperature_bounds: Vec<f32>,
        #[serde(rename = "TemperatureC")]
        pub temperature_c: f32,
    }

    #[derive(Debug, Clone, Deserialize)]
    #[serde(rename_all = "PascalCase")]
    pub struct Metadata {
        pub serial_id: Option<String>,
        pub factory_cal_date: Option<String>,
        pub device_name: Option<String>,
        pub notes: Option<String>,
    }
}

const LOC_DEPTH: &str = "CALIBRATION_CameraLocationD0";
const LOC_COLOR: &str = "CALIBRATION_CameraLocationPV0";
const IMU_GYRO: &str = "CALIBRATION_InertialSensorType_Gyro";
const IMU_ACCEL: &str = "CALIBRATION_InertialSensorType_Accelerometer";
/// libk4a substitutes this when the factory metric radius is ~0 ("~120 degree FoV").
const DEFAULT_METRIC_RADIUS: f32 = 1.7;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DistortionModel {
    Theta,
    Polynomial3K,
    Rational6KT,
    BrownConrady,
}

impl DistortionModel {
    fn from_json(s: &str) -> Result<Self, CalibError> {
        Ok(match s {
            "CALIBRATION_LensDistortionModelTheta" => Self::Theta,
            "CALIBRATION_LensDistortionModelPolynomial3K" => Self::Polynomial3K,
            "CALIBRATION_LensDistortionModelRational6KT" => Self::Rational6KT,
            "CALIBRATION_LensDistortionModelBrownConrady" => Self::BrownConrady,
            other => return Err(CalibError::UnknownModel(other.to_owned())),
        })
    }
}

/// `k4a_calibration_intrinsic_parameters_t` field order.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct IntrinsicParams {
    pub cx: f32,
    pub cy: f32,
    pub fx: f32,
    pub fy: f32,
    pub k1: f32,
    pub k2: f32,
    pub k3: f32,
    pub k4: f32,
    pub k5: f32,
    pub k6: f32,
    pub codx: f32,
    pub cody: f32,
    pub p2: f32,
    pub p1: f32,
    pub metric_radius: f32,
}

impl IntrinsicParams {
    /// Build from the JSON array (`v[15]` in libk4a); missing trailing values are zero.
    pub fn from_slice(v: &[f32]) -> Self {
        let g = |i: usize| v.get(i).copied().unwrap_or(0.0);
        Self {
            cx: g(0),
            cy: g(1),
            fx: g(2),
            fy: g(3),
            k1: g(4),
            k2: g(5),
            k3: g(6),
            k4: g(7),
            k5: g(8),
            k6: g(9),
            codx: g(10),
            cody: g(11),
            p2: g(12),
            p1: g(13),
            metric_radius: g(14),
        }
    }
}

/// Rigid transform. `rotation` is row-major 3x3; `translation_mm` in millimetres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Extrinsics {
    pub rotation: [f32; 9],
    pub translation_mm: [f32; 3],
}

impl Extrinsics {
    fn from_raw(rt: &raw::Rt) -> Result<Self, CalibError> {
        Ok(Self {
            rotation: fixed("Rt.Rotation", &rt.rotation)?,
            // "raw calibration stores extrinsics in meters. convert to mm"
            translation_mm: fixed::<3>("Rt.Translation", &rt.translation)?.map(|m| m * 1000.0),
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct CameraCalibration {
    pub width: u32,
    pub height: u32,
    pub metric_radius: f32,
    pub model: DistortionModel,
    pub parameter_count: usize,
    pub intrinsics: IntrinsicParams,
    /// Transform from the depth camera (D0) into this camera.
    pub extrinsics: Extrinsics,
}

impl CameraCalibration {
    fn from_raw(c: &raw::Camera) -> Result<Self, CalibError> {
        let count = c.intrinsics.model_parameter_count.min(15);
        if c.intrinsics.model_parameters.len() < count {
            return Err(CalibError::BadLength {
                what: "Intrinsics.ModelParameters",
                got: c.intrinsics.model_parameters.len(),
                expected: count,
            });
        }
        Ok(Self {
            width: c.sensor_width,
            height: c.sensor_height,
            metric_radius: if c.metric_radius <= 0.0001 { DEFAULT_METRIC_RADIUS } else { c.metric_radius },
            model: DistortionModel::from_json(&c.intrinsics.model_type)?,
            parameter_count: count,
            intrinsics: IntrinsicParams::from_slice(&c.intrinsics.model_parameters[..count]),
            extrinsics: Extrinsics::from_raw(&c.rt)?,
        })
    }
}

/// `k4a_calibration_imu_t`.
#[derive(Debug, Clone, PartialEq)]
pub struct ImuCalibration {
    /// Transform from the depth camera into this IMU sensor.
    pub depth_to_imu: Extrinsics,
    pub model_type_mask: f64,
    pub noise: [f32; 6],
    pub temperature_c: f32,
    /// 3 axes x 4 cubic-polynomial coefficients (low order first).
    pub bias_temperature_model: [f32; 12],
    pub bias_uncertainty: [f32; 3],
    /// 3x3 matrix, each entry a cubic polynomial of temperature (4 coeffs), row-major.
    pub mixing_matrix_temperature_model: [f32; 36],
    pub second_order_scaling: [f32; 9],
    pub temperature_bounds: [f32; 2],
}

impl ImuCalibration {
    fn from_raw(s: &raw::InertialSensor) -> Result<Self, CalibError> {
        Ok(Self {
            depth_to_imu: Extrinsics::from_raw(&s.rt)?,
            model_type_mask: s.model_type_mask,
            noise: fixed("Noise", &s.noise)?,
            temperature_c: s.temperature_c,
            bias_temperature_model: fixed("BiasTemperatureModel", &s.bias_temperature_model)?,
            bias_uncertainty: fixed("BiasUncertainty", &s.bias_uncertainty)?,
            mixing_matrix_temperature_model: fixed("MixingMatrixTemperatureModel", &s.mixing_matrix_temperature_model)?,
            second_order_scaling: fixed("SecondOrderScaling", &s.second_order_scaling)?,
            temperature_bounds: fixed("TemperatureBounds", &s.temperature_bounds)?,
        })
    }

    /// Evaluate the temperature-dependent bias and mixing matrix
    /// (`imu_refresh_bias_and_mixing_matrix`). Calibrated = M * raw + b.
    pub fn at_temperature(&self, t: f32) -> ([f32; 3], [f32; 9]) {
        let poly = |c: &[f32]| c[0] + t * (c[1] + t * (c[2] + t * c[3]));
        let bias = std::array::from_fn(|i| poly(&self.bias_temperature_model[i * 4..i * 4 + 4]));
        let mix = std::array::from_fn(|i| poly(&self.mixing_matrix_temperature_model[i * 4..i * 4 + 4]));
        (bias, mix)
    }
}

/// Typed factory calibration for one device.
#[derive(Debug, Clone, PartialEq)]
pub struct Calibration {
    pub depth: CameraCalibration,
    pub color: CameraCalibration,
    pub gyro: ImuCalibration,
    pub accel: ImuCalibration,
    pub serial: Option<String>,
}

impl Calibration {
    /// Parse the JSON blob as returned by the device. Tolerates a UTF-8 BOM and
    /// trailing NUL padding, both of which occur in practice.
    pub fn from_json(bytes: &[u8]) -> Result<Self, CalibError> {
        let raw = parse_raw(bytes)?;
        let info = &raw.calibration_information;
        let cam = |loc: &'static str| info.cameras.iter().find(|c| c.location == loc).ok_or(CalibError::Missing(loc));
        let imu = |ty: &'static str| {
            info.inertial_sensors.iter().find(|s| s.sensor_type == ty).ok_or(CalibError::Missing(ty))
        };
        Ok(Self {
            depth: CameraCalibration::from_raw(cam(LOC_DEPTH)?)?,
            color: CameraCalibration::from_raw(cam(LOC_COLOR)?)?,
            gyro: ImuCalibration::from_raw(imu(IMU_GYRO)?)?,
            accel: ImuCalibration::from_raw(imu(IMU_ACCEL)?)?,
            serial: info.metadata.as_ref().and_then(|m| m.serial_id.clone()),
        })
    }
}

/// Parse into the raw serde mirror (useful for fields the typed view drops).
pub fn parse_raw(bytes: &[u8]) -> Result<raw::Root, CalibError> {
    let bytes = bytes.strip_prefix(b"\xEF\xBB\xBF").unwrap_or(bytes);
    let end = bytes.iter().rposition(|&b| b != 0 && !b.is_ascii_whitespace()).map_or(0, |i| i + 1);
    Ok(serde_json::from_slice(&bytes[..end])?)
}

fn fixed<const N: usize>(what: &'static str, v: &[f32]) -> Result<[f32; N], CalibError> {
    v.try_into().map_err(|_| CalibError::BadLength { what, got: v.len(), expected: N })
}
