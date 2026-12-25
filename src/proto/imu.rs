//! IMU stream payloads (libk4a `color_mcu.h` structs, `imu.c` conversion).
//!
//! Each bulk transfer on the IMU stream endpoint carries a 28-byte metadata
//! header followed by `gyro.sample_count` gyro vectors and then
//! `accel.sample_count` accelerometer vectors, each 14 bytes
//! (`u64` 90 kHz PTS + three `i16`).

use crate::proto::{ProtoError, bytes::Reader, ticks_to_usec};

pub const METADATA_LEN: usize = 28;
pub const VECTOR_LEN: usize = 14;
pub const MAX_SAMPLES_PER_PAYLOAD: usize = 8;
/// `IMU_MAX_PAYLOAD_SIZE`.
pub const MAX_PAYLOAD_SIZE: usize = METADATA_LEN + 2 * MAX_SAMPLES_PER_PAYLOAD * VECTOR_LEN;

const SCALE_NORMALIZATION: f32 = 1_000_000.0;
const GRAVITY: f32 = 9.81;
const TEMPERATURE_DIVISOR: f32 = 256.0;
/// Upstream's offset (`IMU_TEMPERATURE_CONSTANT`), kept verbatim for parity with libk4a.
const TEMPERATURE_CONSTANT: f32 = 15.0;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RawVector {
    pub pts: u64,
    pub xyz: [i16; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorMeta {
    /// Micro-dps per LSB for the gyro, micro-g per LSB for the accelerometer.
    pub sensitivity: u16,
    pub sample_rate_us: u32,
    pub sample_count: u32,
}

/// One decoded IMU stream packet, still in raw units.
#[derive(Debug, Clone, PartialEq)]
pub struct ImuPayload {
    pub temperature_raw: i16,
    pub temperature_report_rate_us: u32,
    pub gyro_meta: SensorMeta,
    pub accel_meta: SensorMeta,
    pub gyro: Vec<RawVector>,
    pub accel: Vec<RawVector>,
}

/// A calibrated-units sample, as `k4a_imu_sample_t` (before factory IMU calibration is applied).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    /// Degrees Celsius.
    pub temperature: f32,
    /// m/s².
    pub accel: [f32; 3],
    pub accel_timestamp_usec: u64,
    /// rad/s.
    pub gyro: [f32; 3],
    pub gyro_timestamp_usec: u64,
}

impl ImuPayload {
    pub fn parse(buf: &[u8]) -> Result<Self, ProtoError> {
        Reader::require(buf, METADATA_LEN)?;
        let mut r = Reader::new(buf);
        let temperature_report_rate_us = r.u32();
        let _temperature_sensitivity = r.u16();
        let temperature_raw = r.i16();
        let mut meta = || SensorMeta { sensitivity: r.u16(), sample_rate_us: r.u32(), sample_count: r.u32() };
        let gyro_meta = meta();
        let accel_meta = meta();

        let (ng, na) = (gyro_meta.sample_count as usize, accel_meta.sample_count as usize);
        if ng > MAX_SAMPLES_PER_PAYLOAD || na > MAX_SAMPLES_PER_PAYLOAD {
            return Err(ProtoError::Invalid("IMU sample count exceeds payload maximum"));
        }
        Reader::require(buf, METADATA_LEN + (ng + na) * VECTOR_LEN)?;
        let mut vec = || RawVector { pts: r.u64(), xyz: [r.i16(), r.i16(), r.i16()] };
        let gyro = (0..ng).map(|_| vec()).collect();
        let accel = (0..na).map(|_| vec()).collect();
        Ok(Self { temperature_raw, temperature_report_rate_us, gyro_meta, accel_meta, gyro, accel })
    }

    pub fn temperature_c(&self) -> f32 {
        self.temperature_raw as f32 / TEMPERATURE_DIVISOR + TEMPERATURE_CONSTANT
    }

    /// Pair gyro and accel samples (as libk4a does) and convert to SI units.
    pub fn samples(&self) -> impl Iterator<Item = ImuSample> + '_ {
        let t = self.temperature_c();
        let g_scale = self.gyro_meta.sensitivity as f32 * (std::f32::consts::PI / 180.0) / SCALE_NORMALIZATION;
        let a_scale = self.accel_meta.sensitivity as f32 * GRAVITY / SCALE_NORMALIZATION;
        self.gyro.iter().zip(&self.accel).map(move |(g, a)| ImuSample {
            temperature: t,
            gyro: g.xyz.map(|v| v as f32 * g_scale),
            gyro_timestamp_usec: ticks_to_usec(g.pts),
            accel: a.xyz.map(|v| v as f32 * a_scale),
            accel_timestamp_usec: ticks_to_usec(a.pts),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build(gyro: &[(u64, [i16; 3])], accel: &[(u64, [i16; 3])]) -> Vec<u8> {
        let mut b = Vec::new();
        b.extend(19230u32.to_le_bytes()); // temp report rate
        b.extend(1u16.to_le_bytes()); // temp sensitivity
        b.extend((10i16 * 256).to_le_bytes()); // +10 C over the constant
        for n in [gyro.len(), accel.len()] {
            b.extend(4000u16.to_le_bytes()); // sensitivity
            b.extend(625u32.to_le_bytes());
            b.extend((n as u32).to_le_bytes());
        }
        for (pts, xyz) in gyro.iter().chain(accel) {
            b.extend(pts.to_le_bytes());
            for v in xyz {
                b.extend(v.to_le_bytes());
            }
        }
        b
    }

    #[test]
    fn parses_and_converts() {
        let buf = build(&[(90_000, [1, -1, 0])], &[(90_009, [100, 0, -100])]);
        assert_eq!(buf.len(), METADATA_LEN + 2 * VECTOR_LEN);
        let p = ImuPayload::parse(&buf).unwrap();
        assert_eq!(p.gyro.len(), 1);
        assert_eq!(p.accel[0].xyz, [100, 0, -100]);
        let s: Vec<_> = p.samples().collect();
        assert_eq!(s.len(), 1);
        assert_eq!(s[0].temperature, 25.0);
        assert_eq!(s[0].gyro_timestamp_usec, 1_000_000);
        assert_eq!(s[0].accel_timestamp_usec, 1_000_100);
        let a_scale = p.accel_meta.sensitivity as f32 * GRAVITY / SCALE_NORMALIZATION;
        assert!((s[0].accel[0] - 100.0 * a_scale).abs() < 1e-6);
        assert!(s[0].gyro[0] > 0.0 && s[0].gyro[1] < 0.0);
    }

    #[test]
    fn rejects_truncated_and_oversized() {
        let buf = build(&[(0, [0; 3]); 2], &[(0, [0; 3]); 2]);
        assert!(ImuPayload::parse(&buf[..buf.len() - 1]).is_err());
        let mut bad = build(&[], &[]);
        bad[14..18].copy_from_slice(&9u32.to_le_bytes()); // gyro.sample_count = 9
        assert!(ImuPayload::parse(&bad).is_err());
        assert_eq!(MAX_PAYLOAD_SIZE, 252);
    }
}
