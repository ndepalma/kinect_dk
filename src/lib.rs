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
//! * [`color`]: color camera resolutions and frames; live capture with feature `color`.
//! * `usb`: USB transport over `nusb` (feature `usb`, on by default).
//! * [`depth`]: the depth engine: raw ToF captures to depth + IR.
//! * [`transform`]: mode-specific intrinsics, project/unproject, point clouds.
//! * [`sync`]: how `Device::start` pairs depth and color frames by exposure time.
//!
//! # Features
//!
//! * `usb` (default): device access. Disable it with `default-features = false`
//!   to use only the depth engine, calibration and transforms, e.g. to decode
//!   frames recorded elsewhere, without pulling in a USB stack.
//! * `color` (off): color camera capture via `Device::start_color`, and color
//!   in the synchronized `Device::start` (macOS for now).
//! * `viewer` (off): builds the `k4a-viewer` binary.

// `unsafe` is denied everywhere except the macOS color backend (`color::macos`),
// which has to call Apple's camera frameworks.
#![deny(unsafe_code)]
#![cfg_attr(docsrs, feature(doc_cfg))]

pub mod calib;
pub mod color;
pub mod depth;
pub mod proto;
pub mod sync;
pub mod transform;
#[cfg(feature = "usb")]
#[cfg_attr(docsrs, doc(cfg(feature = "usb")))]
pub mod usb;

#[cfg(feature = "usb")]
mod capture;
#[cfg(feature = "usb")]
mod device;
mod error;
#[cfg(feature = "usb")]
mod streams;

pub use error::{Error, Result};

#[cfg(feature = "usb")]
pub use capture::{Capture, CaptureConfig, CaptureStream};
#[cfg(feature = "usb")]
pub use device::{DepthConfig, Device};
#[cfg(feature = "usb")]
pub use streams::{DepthCapture, DepthStream, ImuStream, RawDepthFrame, RawDepthStream};
#[cfg(feature = "usb")]
pub use usb::KinectUsbInfo;

pub use calib::{Calibration, CameraCalibration, DistortionModel, ImuCalibration};
#[cfg(feature = "color")]
pub use color::ColorStream;
pub use color::{ColorConfig, ColorFrame, ColorResolution};
pub use depth::{DepthEngine, DepthOptions};
pub use proto::color::{JackState, SyncConfig, WiredSyncMode};
pub use proto::depth::SensorMode;
pub use proto::{DepthMode, FirmwareVersions, Fps, ImuSample};
pub use sync::SyncStats;
pub use transform::{TransformError, XyTable, depth_mode_calibration};
