//! Pure-Rust replacement for Microsoft's closed `libdepthengine`.
//!
//! Ported from the clean-room C decoder in
//! [azure-kinect-macos](https://github.com/DarianPiro/azure-kinect-macos) (MIT),
//! which is vendored under `third_party/` and used as a differential-test oracle
//! via the `k4a-depth-ref` crate.
//!
//! Pipeline (per raw capture):
//! 1. [`wire`]: locate the 9 planes (3 modulation frequencies × 3 taps), unpack
//!    E12 / E8-DPCM compact floats, optional 2×2 host binning, read the footer.
//! 2. calibration blob → per-mode tables (P0 phase, temperature models, lens).
//! 3. [`stages`]: demodulate → calibrate → filter → unwrap → lens/Z.
//! 4. [`pipeline::DepthEngine`] ties it together per mode.

#![forbid(unsafe_code)]

pub mod calib;
pub mod mode;
pub mod pipeline;
pub mod stages;
pub mod wire;

pub use mode::{ModeInfo, WireFormat};
pub use pipeline::{DepthEngine, DepthOptions};

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum DepthError {
    #[error("raw frame is {got} bytes, mode needs {need}")]
    FrameTooShort { need: usize, got: usize },
    #[error("malformed raw frame: {0}")]
    Frame(&'static str),
    #[error("invalid argument: {0}")]
    Arg(&'static str),
    #[error("malformed calibration: {0}")]
    Calibration(&'static str),
    #[error("unsupported: {0}")]
    Unsupported(&'static str),
}

pub type Result<T, E = DepthError> = std::result::Result<T, E>;
