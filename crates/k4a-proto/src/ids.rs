//! USB identifiers and endpoint layout (libk4a `usb_cmd_priv.h`).
//!
//! The Azure Kinect enumerates as three USB devices behind an internal hub:
//! the depth processor, the color camera + IMU processor, and a USB audio
//! microphone array. The first two share a BOS *container ID*, which is how
//! libk4a pairs them when several Kinects are attached.

pub const VID_MICROSOFT: u16 = 0x045E;
pub const PID_DEPTH: u16 = 0x097C;
pub const PID_COLOR_IMU: u16 = 0x097D;

/// The vendor-specific command interface on one of the two MCUs.
///
/// Note: upstream names endpoints from the *device's* point of view
/// (`USB_CMD_DEPTH_IN_ENDPOINT = 0x02` is host→device). Here they are named
/// from the host's point of view and match the direction bit of the address.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CommandInterface {
    pub interface: u8,
    /// Bulk OUT: command packets and write payloads.
    pub cmd_out: u8,
    /// Bulk IN: read payloads and status responses.
    pub cmd_in: u8,
    /// Bulk IN: streaming data (raw depth frames or IMU packets).
    pub stream_in: u8,
}

pub const DEPTH_INTERFACE: CommandInterface =
    CommandInterface { interface: 0, cmd_out: 0x02, cmd_in: 0x81, stream_in: 0x83 };

pub const IMU_INTERFACE: CommandInterface =
    CommandInterface { interface: 2, cmd_out: 0x04, cmd_in: 0x83, stream_in: 0x82 };

/// USB descriptor type for the Binary device Object Store.
pub const DESC_TYPE_BOS: u8 = 0x0F;
const DESC_TYPE_DEVICE_CAPABILITY: u8 = 0x10;
const DEV_CAP_CONTAINER_ID: u8 = 0x04;

/// Extract the 16-byte container ID from a raw BOS descriptor set
/// (`populate_container_id` in libk4a). Returns `None` if absent or malformed.
pub fn parse_container_id(bos: &[u8]) -> Option<[u8; 16]> {
    if bos.len() < 5 || bos[1] != DESC_TYPE_BOS {
        return None;
    }
    let total = (u16::from_le_bytes([bos[2], bos[3]]) as usize).min(bos.len());
    let mut i = bos[0] as usize;
    while i + 3 <= total {
        let len = bos[i] as usize;
        if len < 3 || i + len > total {
            return None;
        }
        if bos[i + 1] == DESC_TYPE_DEVICE_CAPABILITY && bos[i + 2] == DEV_CAP_CONTAINER_ID && len >= 20 {
            return bos[i + 4..i + 20].try_into().ok();
        }
        i += len;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn endpoint_directions_match_address_bits() {
        for ci in [DEPTH_INTERFACE, IMU_INTERFACE] {
            assert_eq!(ci.cmd_out & 0x80, 0);
            assert_eq!(ci.cmd_in & 0x80, 0x80);
            assert_eq!(ci.stream_in & 0x80, 0x80);
        }
    }

    #[test]
    fn finds_container_id_after_other_capabilities() {
        // BOS header + USB 2.0 extension (7 bytes) + container ID (20 bytes)
        let mut bos = vec![5, 0x0F, 0, 0, 2];
        bos.extend([7, 0x10, 0x02, 0x06, 0, 0, 0]);
        bos.extend([20, 0x10, 0x04, 0x00]);
        bos.extend(1u8..=16);
        let total = bos.len() as u16;
        bos[2..4].copy_from_slice(&total.to_le_bytes());
        let id = parse_container_id(&bos).unwrap();
        assert_eq!(id[0], 1);
        assert_eq!(id[15], 16);
    }

    #[test]
    fn container_id_absent_or_malformed() {
        assert_eq!(parse_container_id(&[5, 0x0F, 5, 0, 0]), None);
        assert_eq!(parse_container_id(&[5, 0x0F, 12, 0, 1, 0, 0x10, 0x04]), None); // zero-length cap
        assert_eq!(parse_container_id(&[]), None);
    }
}
