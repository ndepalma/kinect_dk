#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Usb(#[from] k4a_usb::UsbError),
    #[error(transparent)]
    Calibration(#[from] k4a_calib::CalibError),
    #[error(transparent)]
    Depth(#[from] k4a_depth::DepthError),
    #[error(transparent)]
    Transform(#[from] k4a_transform::TransformError),
    #[error(transparent)]
    Proto(#[from] k4a_proto::ProtoError),
    #[error("timed out waiting for data")]
    Timeout,
    #[error("stream ended: {0}")]
    StreamEnded(String),
    #[error("invalid configuration: {0}")]
    InvalidConfig(String),
    #[error("color/IMU device not available for this Kinect")]
    NoColorDevice,
}

pub type Result<T, E = Error> = std::result::Result<T, E>;
