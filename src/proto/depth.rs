//! Depth MCU commands, sensor modes and raw frame sizes
//! (libk4a `src/depth_mcu/depthcommands.h`, `depth_mcu.c`).

/// Depth MCU command opcodes (`device_commands_t`).
pub mod cmd {
    pub const RESET: u32 = 0x0000_0000;
    pub const VERSION_GET: u32 = 0x0000_0002;
    pub const DEPTH_START: u32 = 0x0000_0009;
    pub const DEPTH_STOP: u32 = 0x0000_000A;
    pub const NV_DATA_GET: u32 = 0x0000_0022;
    pub const DEPTH_MODE_SET: u32 = 0x0000_00E1;
    pub const DEPTH_POWER_OFF: u32 = 0x0000_00EF;
    pub const DEPTH_POWER_ON: u32 = 0x0000_00F0;
    pub const DEPTH_STREAM_START: u32 = 0x0000_00F1;
    pub const DEPTH_STREAM_STOP: u32 = 0x0000_00F2;
    pub const DEPTH_FPS_SET: u32 = 0x0000_0103;
    /// Returns the factory calibration JSON (intrinsics/extrinsics/IMU).
    pub const DEPTH_READ_CALIBRATION_DATA: u32 = 0x0000_0111;
    pub const DEPTH_READ_PRODUCT_SN: u32 = 0x0000_0115;
    pub const COMPONENT_VERSION_GET: u32 = 0x0000_0201;
    pub const DOWNLOAD_FIRMWARE: u32 = 0x0000_0202;
    pub const GET_FIRMWARE_UPDATE_STATUS: u32 = 0x0000_0203;
}

/// Tags for [`cmd::NV_DATA_GET`] (`DEV_CMD_NV_TAG`).
pub mod nv_tag {
    pub const SERIAL_NUMBER: u32 = 1;
    /// The depth-engine calibration blob (~0.5 MB). Read after `DEPTH_MODE_SET`.
    pub const IR_SENSOR_CALIBRATION: u32 = 2;
    pub const IR_LENS_DISTORTION_CORRECTION: u32 = 3;
    pub const IR_RGB_IR_REGISTRATION_CORRECTION: u32 = 4;
    pub const LASER_POWER: u32 = 6;
    pub const ACCELEROMETER: u32 = 10;
    pub const IR_DAC_VALUES: u32 = 12;
    pub const IR_SHUTTERGAIN_VALUES: u32 = 14;
    pub const HOME_CALIBRATION: u32 = 15;
    pub const IR_P0_HW_CORRECTION: u32 = 16;
}

/// libk4a allocates this much for the NV calibration blob (`DEPTH_CALIBRATION_DATA_SIZE`).
pub const CALIBRATION_BLOB_MAX: usize = 2_000_000;

/// Firmware-level sensor modes sent with [`cmd::DEPTH_MODE_SET`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u32)]
pub enum SensorMode {
    PseudoCommon = 3,
    LongThrowNative = 4,
    MegaPixel = 5,
    QuarterMegaPixel = 7,
}

impl SensorMode {
    /// Exact size in bytes of one raw capture for this mode.
    pub const fn raw_size(self) -> usize {
        match self {
            SensorMode::PseudoCommon => 1_678_024,
            SensorMode::LongThrowNative => 5_310_760,
            SensorMode::MegaPixel => 9_438_664,
            SensorMode::QuarterMegaPixel => 3_777_232,
        }
    }

    /// Bulk transfer size: the raw size rounded up to 1024 (a USB 3 max-packet multiple).
    pub const fn payload_size(self) -> usize {
        self.raw_size().div_ceil(1024) * 1024
    }
}

/// User-facing depth modes (`k4a_depth_mode_t`, minus `OFF`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DepthMode {
    NfovBinned,
    NfovUnbinned,
    WfovBinned,
    WfovUnbinned,
    PassiveIr,
}

impl DepthMode {
    pub const ALL: [DepthMode; 5] = [
        DepthMode::NfovBinned,
        DepthMode::NfovUnbinned,
        DepthMode::WfovBinned,
        DepthMode::WfovUnbinned,
        DepthMode::PassiveIr,
    ];

    /// Note both NFOV modes use the same sensor mode: 2x2 binning of NFOV is
    /// done on the host by the depth engine.
    pub const fn sensor_mode(self) -> SensorMode {
        match self {
            DepthMode::NfovBinned | DepthMode::NfovUnbinned => SensorMode::LongThrowNative,
            DepthMode::WfovBinned => SensorMode::QuarterMegaPixel,
            DepthMode::WfovUnbinned => SensorMode::MegaPixel,
            DepthMode::PassiveIr => SensorMode::PseudoCommon,
        }
    }

    /// Output depth/IR image resolution (width, height).
    pub const fn resolution(self) -> (u32, u32) {
        match self {
            DepthMode::NfovBinned => (320, 288),
            DepthMode::NfovUnbinned => (640, 576),
            DepthMode::WfovBinned => (512, 512),
            DepthMode::WfovUnbinned | DepthMode::PassiveIr => (1024, 1024),
        }
    }

    /// Valid operating range in millimetres (from the Azure Kinect hardware spec).
    pub const fn range_mm(self) -> Option<(u16, u16)> {
        match self {
            DepthMode::NfovBinned => Some((500, 5460)),
            DepthMode::NfovUnbinned => Some((500, 3860)),
            DepthMode::WfovBinned => Some((250, 2880)),
            DepthMode::WfovUnbinned => Some((250, 2210)),
            DepthMode::PassiveIr => None,
        }
    }

    pub const fn max_fps(self) -> Fps {
        match self {
            DepthMode::WfovUnbinned => Fps::F15,
            _ => Fps::F30,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Fps {
    F5,
    F15,
    F30,
}

impl Fps {
    pub const fn as_u32(self) -> u32 {
        match self {
            Fps::F5 => 5,
            Fps::F15 => 15,
            Fps::F30 => 30,
        }
    }
}

/// Parse the product serial number returned by [`cmd::DEPTH_READ_PRODUCT_SN`].
///
/// Mirrors `depthmcu_get_serialnum`: stops at the first NUL and rejects anything
/// that is not printable ASCII.
pub fn parse_serial(buf: &[u8]) -> Result<String, crate::proto::ProtoError> {
    let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
    let s = &buf[..end];
    if s.iter().all(|b| b.is_ascii_graphic()) {
        Ok(String::from_utf8(s.to_vec()).expect("ascii"))
    } else {
        Err(crate::proto::ProtoError::Invalid("serial number contains non-printable characters"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn payload_sizes_are_rounded_to_1024() {
        for m in DepthMode::ALL {
            let s = m.sensor_mode();
            assert_eq!(s.payload_size() % 1024, 0);
            assert!(s.payload_size() >= s.raw_size());
            assert!(s.payload_size() - s.raw_size() < 1024);
        }
        assert_eq!(SensorMode::LongThrowNative.payload_size(), 5_311_488);
    }

    #[test]
    fn serial_parsing() {
        assert_eq!(parse_serial(b"000263385112\0\0junk").unwrap(), "000263385112");
        assert!(parse_serial(b"0002\x01").is_err());
    }
}
