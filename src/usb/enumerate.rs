//! Find Azure Kinects and pair each depth MCU with its color/IMU MCU.

use crate::proto::ids::{self, DESC_TYPE_BOS, PID_COLOR_IMU, PID_DEPTH, VID_MICROSOFT};
use crate::usb::Result;
use nusb::{DeviceInfo, MaybeFuture};
use std::time::Duration;

/// One physical Kinect as seen on the bus.
#[derive(Debug, Clone)]
pub struct KinectUsbInfo {
    pub depth: DeviceInfo,
    /// May be `None` if the color/IMU device could not be paired.
    pub color: Option<DeviceInfo>,
    /// USB iSerialNumber of the depth device, if the OS cached it.
    pub usb_serial: Option<String>,
    pub container_id: Option<[u8; 16]>,
}

/// List attached Kinects, ordered by enumeration of their depth devices.
///
/// Pairing uses the BOS container ID shared by both MCUs (as libk4a does). If
/// container IDs can't be read but there is exactly one depth and one color
/// device, they are paired anyway.
pub fn enumerate() -> Result<Vec<KinectUsbInfo>> {
    let all: Vec<DeviceInfo> = nusb::list_devices().wait()?.filter(|d| d.vendor_id() == VID_MICROSOFT).collect();
    let depth: Vec<_> = all.iter().filter(|d| d.product_id() == PID_DEPTH).cloned().collect();
    let color: Vec<_> = all.iter().filter(|d| d.product_id() == PID_COLOR_IMU).cloned().collect();

    let color_ids: Vec<_> = color.iter().map(|c| (c.clone(), container_id(c))).collect();
    let single_pair = depth.len() == 1 && color.len() == 1;

    Ok(depth
        .into_iter()
        .map(|d| {
            let cid = container_id(&d);
            let paired = cid
                .and_then(|id| color_ids.iter().find(|(_, c)| *c == Some(id)).map(|(c, _)| c.clone()))
                .or_else(|| single_pair.then(|| color[0].clone()));
            KinectUsbInfo {
                usb_serial: d.serial_number().map(str::to_owned),
                depth: d,
                color: paired,
                container_id: cid,
            }
        })
        .collect())
}

fn container_id(info: &DeviceInfo) -> Option<[u8; 16]> {
    let dev = info.open().wait().map_err(|e| log::debug!("open {info:?} for BOS: {e}")).ok()?;
    let bos = dev.get_descriptor(DESC_TYPE_BOS, 0, 0, Duration::from_millis(500)).wait().ok()?;
    ids::parse_container_id(&bos)
}
