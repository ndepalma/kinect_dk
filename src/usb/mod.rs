//! USB transport for the Azure Kinect DK, built on [`nusb`] (no libusb).
//!
//! * [`enumerate`]: find Kinects and pair their depth + color/IMU USB devices.
//! * [`CommandChannel`]: the three-phase command protocol from `crate::proto::packet`.
//! * [`BulkStream`]: a background thread keeping several bulk IN transfers in flight.
//! * [`DepthMcu`] / [`ColorMcu`]: typed wrappers for each microcontroller.

mod command;
mod enumerate;
mod error;
mod mcu;
mod stream;

pub use command::CommandChannel;
pub use enumerate::{KinectUsbInfo, enumerate};
pub use error::{Result, UsbError};
pub use mcu::{ColorMcu, DepthMcu};
pub use stream::{BulkStream, StreamEvent, StreamStats};

pub use nusb;
