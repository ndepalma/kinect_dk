//! Firmware version block returned by `COMPONENT_VERSION_GET`
//! (`depthmcu_firmware_versions_t`, packed, 18 bytes).

use crate::proto::{ProtoError, bytes::Reader};
use std::fmt;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Version {
    pub major: u16,
    pub minor: u16,
    pub build: u16,
}

impl fmt::Display for Version {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}.{}.{}", self.major, self.minor, self.build)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FirmwareVersions {
    pub rgb: Version,
    pub depth: Version,
    pub audio: Version,
    /// Depth sensor configuration (major.minor, no build number).
    pub depth_sensor_cfg: (u16, u16),
    /// 0 = release, 1 = debug.
    pub build_config: u8,
    /// 0 = Microsoft-signed, 1 = test, 2 = unsigned.
    pub signature_type: u8,
}

impl FirmwareVersions {
    pub const WIRE_LEN: usize = 18;

    pub fn parse(buf: &[u8]) -> Result<Self, ProtoError> {
        Reader::require(buf, Self::WIRE_LEN)?;
        let mut r = Reader::new(buf);
        let mut v = || Version { major: r.u8() as u16, minor: r.u8() as u16, build: r.u16() };
        let (rgb, depth, audio) = (v(), v(), v());
        Ok(Self {
            rgb,
            depth,
            audio,
            depth_sensor_cfg: (r.u16(), r.u16()),
            build_config: r.u8(),
            signature_type: r.u8(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_packed_layout() {
        // rgb 1.6.110, depth 1.6.80, audio 1.6.14, cfg 6109.7, release, MSFT
        let mut b = vec![1, 6];
        b.extend(110u16.to_le_bytes());
        b.extend([1, 6]);
        b.extend(80u16.to_le_bytes());
        b.extend([1, 6]);
        b.extend(14u16.to_le_bytes());
        b.extend(6109u16.to_le_bytes());
        b.extend(7u16.to_le_bytes());
        b.extend([0, 0]);
        let v = FirmwareVersions::parse(&b).unwrap();
        assert_eq!(v.rgb.to_string(), "1.6.110");
        assert_eq!(v.depth.to_string(), "1.6.80");
        assert_eq!(v.audio.to_string(), "1.6.14");
        assert_eq!(v.depth_sensor_cfg, (6109, 7));
        assert!(FirmwareVersions::parse(&b[..17]).is_err());
    }
}
