#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum Error {
    #[error(transparent)]
    #[cfg(feature = "usb")]
    Usb(#[from] crate::usb::UsbError),
    #[error(transparent)]
    Calibration(#[from] crate::calib::CalibError),
    #[error(transparent)]
    Depth(#[from] crate::depth::DepthError),
    #[error(transparent)]
    Transform(#[from] crate::transform::TransformError),
    #[error(transparent)]
    Proto(#[from] crate::proto::ProtoError),
    #[error("timed out waiting for data")]
    Timeout,
    #[error("stream ended: {0}")]
    StreamEnded(String),
    #[error("invalid configuration: {0}")]
    InvalidConfig(String),
    #[error("color/IMU device not available for this Kinect")]
    NoColorDevice,
    /// Color capture failed (camera not found, permission denied, platform not supported, ...).
    #[error("color camera: {0}")]
    Color(String),
}

pub type Result<T, E = Error> = std::result::Result<T, E>;
