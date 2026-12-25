use crate::proto::{ProtoError, packet::status_name};
use nusb::transfer::TransferError;

#[derive(Debug, thiserror::Error)]
pub enum UsbError {
    #[error("USB: {0}")]
    Usb(#[from] nusb::Error),
    #[error("USB transfer failed: {0}")]
    Transfer(#[from] TransferError),
    #[error("USB transfer timed out")]
    Timeout,
    #[error("protocol: {0}")]
    Proto(#[from] ProtoError),
    #[error("command {command:#010x} returned status {status:#x} ({})", status_name(*.status))]
    Status { command: u32, status: u32 },
    #[error(
        "Azure Kinect is linked at {0:?} speed, not USB 3 SuperSpeed. Over USB 2 the device exposes only \
         a UVC fallback without its command interface. Use a USB 3 port and a USB 3-rated cable \
         (no USB 2 hubs or adapters in between)"
    )]
    NotSuperSpeed(nusb::Speed),
    #[error("no Azure Kinect found at index {0}")]
    NotFound(usize),
    #[error("{0}")]
    Other(String),
}

pub type Result<T, E = UsbError> = std::result::Result<T, E>;
