//! Pure-Rust Azure Kinect DK SDK.
//!
//! Current scope: device discovery, identity/firmware, factory calibration,
//! IMU streaming, raw depth capture streaming, and **decoded depth + IR** via the
//! pure-Rust `k4a-depth` engine (no Microsoft `libdepthengine`).
//!
//! ```no_run
//! use k4a::{Device, DepthConfig, DepthMode, Fps};
//! use std::time::Duration;
//!
//! let dev = Device::open(0)?;
//! println!("{} fw {:?}", dev.serial_number(), dev.firmware());
//! let mut depth = dev.start_depth(DepthConfig::new(DepthMode::NfovUnbinned, Fps::F30))?;
//! if let Some(cap) = depth.next(Duration::from_secs(2))? {
//!     let (w, h) = (cap.width as usize, cap.height as usize);
//!     println!("centre depth {} mm", cap.depth_mm.as_ref().unwrap()[h / 2 * w + w / 2]);
//! }
//! # Ok::<(), k4a::Error>(())
//! ```

mod device;
mod error;
mod streams;

pub use device::{DepthConfig, Device};
pub use error::{Error, Result};
pub use k4a_depth::{DepthEngine, DepthOptions};
pub use streams::{DepthCapture, DepthStream, ImuStream, RawDepthFrame, RawDepthStream};

pub use k4a_calib::{Calibration, CameraCalibration, DistortionModel, ImuCalibration};
pub use k4a_proto::color::{JackState, SyncConfig, WiredSyncMode};
pub use k4a_proto::depth::SensorMode;
pub use k4a_proto::{DepthMode, FirmwareVersions, Fps, ImuSample};
pub use k4a_transform::{TransformError, XyTable, depth_mode_calibration};
pub use k4a_usb::KinectUsbInfo;
