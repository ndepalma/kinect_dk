use super::{ColorConfig, ColorFrame};
use crate::{Device, Result};
use std::sync::atomic::Ordering;
use std::time::Duration;

#[cfg(target_os = "macos")]
use super::macos::Capture;

/// Placeholder backend so the API is the same everywhere; never constructed.
#[cfg(not(target_os = "macos"))]
struct Capture;

#[cfg(not(target_os = "macos"))]
impl Capture {
    fn recv(&self, _timeout: Duration) -> Result<Option<ColorFrame>> {
        Ok(None)
    }
    fn dropped(&self) -> u64 {
        0
    }
    fn take_receiver(&mut self) -> Option<std::sync::mpsc::Receiver<ColorFrame>> {
        None
    }
    fn stop(&mut self) {}
}

/// Live color frames; stops the camera when dropped.
pub struct ColorStream<'d> {
    capture: Capture,
    config: ColorConfig,
    index: u64,
    device: &'d Device,
}

impl Device {
    /// Start the color camera.
    ///
    /// As in Microsoft's SDK, start color **before** depth: the sync settings in
    /// `config` are sent first, and the color camera start synchronises the
    /// device timestamps.
    ///
    /// On macOS this goes through AVFoundation (see [`crate::color`]); the first
    /// call may show the system camera-permission prompt. Other platforms return
    /// [`Error::Color`](crate::Error::Color) for now.
    pub fn start_color(&self, config: ColorConfig) -> Result<ColorStream<'_>> {
        config.validate()?;
        #[cfg(target_os = "macos")]
        {
            if self.color_active.swap(true, Ordering::AcqRel) {
                return Err(crate::Error::Color("the color camera is already running".into()));
            }
            let started = self.apply_sync_config(&config.sync).and_then(|()| {
                let location = self.usb_info().color.as_ref().map(|c| c.location_id());
                Capture::start(location, config)
            });
            match started {
                Ok(capture) => Ok(ColorStream { capture, config, index: 0, device: self }),
                Err(e) => {
                    self.color_active.store(false, Ordering::Release);
                    Err(e)
                }
            }
        }
        #[cfg(not(target_os = "macos"))]
        {
            Err(crate::Error::Color("color capture is only implemented on macOS so far".into()))
        }
    }
}

impl ColorStream<'_> {
    pub fn config(&self) -> ColorConfig {
        self.config
    }

    /// Wait for the next frame. `Ok(None)` on timeout.
    pub fn next(&mut self, timeout: Duration) -> Result<Option<ColorFrame>> {
        let Some(mut frame) = self.capture.recv(timeout)? else { return Ok(None) };
        frame.index = self.index;
        self.index += 1;
        Ok(Some(frame))
    }

    /// Hand the frame channel to a capture stream, which numbers and forwards
    /// frames itself; [`next`](Self::next) then reports the stream as ended.
    pub(crate) fn take_receiver(&mut self) -> Option<std::sync::mpsc::Receiver<ColorFrame>> {
        self.capture.take_receiver()
    }

    /// Frames the camera produced that were discarded because the consumer
    /// had not taken the previous ones yet (at most 2 are queued).
    pub fn dropped(&self) -> u64 {
        self.capture.dropped()
    }

    /// Stop the camera (dropping the stream does the same).
    pub fn stop(mut self) -> Result<()> {
        self.capture.stop();
        Ok(())
    }
}

impl Drop for ColorStream<'_> {
    fn drop(&mut self) {
        self.capture.stop();
        self.device.color_active.store(false, Ordering::Release);
    }
}
