//! Pure-Rust Azure Kinect DK SDK.
//!
//! Device discovery, identity/firmware, factory calibration, IMU streaming, raw
//! depth capture streaming, and **decoded depth + IR** via the pure-Rust
//! [`depth`] engine (no Microsoft `libdepthengine`).
//!
//! ```no_run
//! # #[cfg(feature = "usb")]
//! # fn main() -> Result<(), k4a::Error> {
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
//! # Ok(())
//! # }
//! # #[cfg(not(feature = "usb"))]
//! # fn main() {}
//! ```
//!
//! # Modules
//!
//! The top-level types above cover the common path. The layers underneath are
//! public for lower-level use:
//!
//! * [`proto`]: wire protocol types and parsing, no I/O.
//! * [`calib`]: factory calibration JSON.
//! * `usb`: USB transport over `nusb` (feature `usb`, on by default).
//! * [`depth`]: the depth engine: raw ToF captures to depth + IR.
//! * [`transform`]: mode-specific intrinsics, project/unproject, point clouds.
//!
//! # Features
//!
//! * `usb` (default): device access. Disable it with `default-features = false`
//!   to use only the depth engine, calibration and transforms, e.g. to decode
//!   frames recorded elsewhere, without pulling in a USB stack.

#![forbid(unsafe_code)]
#![cfg_attr(docsrs, feature(doc_cfg))]

pub mod calib;
pub mod depth;
pub mod proto;
pub mod transform;
#[cfg(feature = "usb")]
#[cfg_attr(docsrs, doc(cfg(feature = "usb")))]
pub mod usb;

#[cfg(feature = "usb")]
mod device;
mod error;
#[cfg(feature = "usb")]
mod streams;

pub use error::{Error, Result};

#[cfg(feature = "usb")]
pub use device::{DepthConfig, Device};
#[cfg(feature = "usb")]
pub use streams::{DepthCapture, DepthStream, ImuStream, RawDepthFrame, RawDepthStream};
#[cfg(feature = "usb")]
pub use usb::KinectUsbInfo;

pub use calib::{Calibration, CameraCalibration, DistortionModel, ImuCalibration};
pub use depth::{DepthEngine, DepthOptions};
pub use proto::color::{JackState, SyncConfig, WiredSyncMode};
pub use proto::depth::SensorMode;
pub use proto::{DepthMode, FirmwareVersions, Fps, ImuSample};
pub use transform::{TransformError, XyTable, depth_mode_calibration};
