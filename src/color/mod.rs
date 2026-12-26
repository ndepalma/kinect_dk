//! Color camera: resolutions, frames, and (feature `color`) live capture.
//!
//! The Kinect's 4K color camera is a standard UVC webcam that streams over
//! isochronous USB, which `nusb` does not support, so frames come through the
//! operating system's camera stack instead of our own USB code:
//!
//! * **macOS**: AVFoundation. macOS decodes the camera's MJPEG and hands us BGRA.
//!   No root is needed, but the first use triggers the system camera-permission
//!   prompt for the app running the program (e.g. Terminal).
//! * **Other platforms**: not implemented yet; `Device::start_color` returns
//!   [`Error::Color`].
//!
//! AVFoundation does not pass through the camera's per-frame device timestamps,
//! so [`ColorFrame::host_time`] is a host-clock capture time, comparable with
//! `DepthCapture::host_time`.
//!
//! Capture needs the `color` feature, which provides `Device::start_color`.
//!
//! [`Error::Color`]: crate::Error::Color

use crate::Fps;
use crate::proto::color::SyncConfig;
use std::time::Instant;

#[cfg(feature = "color")]
mod stream;
#[cfg(feature = "color")]
pub use stream::ColorStream;

#[cfg(all(feature = "color", target_os = "macos"))]
mod macos;

/// Color camera resolutions (`k4a_color_resolution_t`, minus `OFF`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ColorResolution {
    /// 1280×720, 16:9.
    R720p,
    /// 1920×1080, 16:9.
    R1080p,
    /// 2560×1440, 16:9.
    R1440p,
    /// 2048×1536, 4:3.
    R1536p,
    /// 3840×2160, 16:9.
    R2160p,
    /// 4096×3072, 4:3, 15 fps max.
    R3072p,
}

impl ColorResolution {
    pub const ALL: [ColorResolution; 6] = [
        ColorResolution::R720p,
        ColorResolution::R1080p,
        ColorResolution::R1440p,
        ColorResolution::R1536p,
        ColorResolution::R2160p,
        ColorResolution::R3072p,
    ];

    /// Image size (width, height) in pixels.
    pub const fn size(self) -> (u32, u32) {
        match self {
            ColorResolution::R720p => (1280, 720),
            ColorResolution::R1080p => (1920, 1080),
            ColorResolution::R1440p => (2560, 1440),
            ColorResolution::R1536p => (2048, 1536),
            ColorResolution::R2160p => (3840, 2160),
            ColorResolution::R3072p => (4096, 3072),
        }
    }

    pub const fn max_fps(self) -> Fps {
        match self {
            ColorResolution::R3072p => Fps::F15,
            _ => Fps::F30,
        }
    }
}

/// What to capture: resolution and frame rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ColorConfig {
    pub resolution: ColorResolution,
    pub fps: Fps,
    /// Multi-device sync settings, sent to the color MCU before the camera starts.
    /// They also apply to depth started afterwards (the MCU refuses changes while
    /// color is running).
    pub sync: SyncConfig,
}

impl ColorConfig {
    pub fn new(resolution: ColorResolution, fps: Fps) -> Self {
        Self { resolution, fps, sync: SyncConfig::default() }
    }

    pub fn validate(&self) -> crate::Result<()> {
        if self.fps > self.resolution.max_fps() {
            return Err(crate::Error::InvalidConfig(format!(
                "{:?} supports at most {:?}, requested {:?}",
                self.resolution,
                self.resolution.max_fps(),
                self.fps
            )));
        }
        Ok(())
    }
}

/// One color image.
#[derive(Debug, Clone)]
pub struct ColorFrame {
    pub width: u32,
    pub height: u32,
    /// Pixels as BGRA, 8 bits per channel, rows tightly packed (`width * 4`
    /// bytes per row): the layout of libk4a's `K4A_IMAGE_FORMAT_COLOR_BGRA32`.
    pub data: Vec<u8>,
    /// Host-clock capture time (macOS: AVFoundation's presentation timestamp).
    pub host_time: Instant,
    /// Sequence number of delivered frames (gaps = frames the consumer missed).
    pub index: u64,
}

impl ColorFrame {
    /// The `[b, g, r, a]` bytes of pixel (`x`, `y`).
    pub fn bgra(&self, x: u32, y: u32) -> [u8; 4] {
        let i = (y as usize * self.width as usize + x as usize) * 4;
        [self.data[i], self.data[i + 1], self.data[i + 2], self.data[i + 3]]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_3072p_is_limited_to_15_fps() {
        for r in ColorResolution::ALL {
            let ok = ColorConfig::new(r, Fps::F30).validate().is_ok();
            assert_eq!(ok, r != ColorResolution::R3072p, "{r:?}");
            assert!(ColorConfig::new(r, Fps::F15).validate().is_ok());
        }
    }

    #[test]
    fn bgra_indexes_row_major() {
        let f = ColorFrame { width: 2, height: 2, data: (0u8..16).collect(), host_time: Instant::now(), index: 0 };
        assert_eq!(f.bgra(1, 1), [12, 13, 14, 15]);
        assert_eq!(f.bgra(1, 0), [4, 5, 6, 7]);
    }
}
