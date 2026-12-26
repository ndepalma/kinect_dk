//! Depth and color together: [`Device::start`] streams [`Capture`]s, each holding
//! a depth frame and the color frame exposed at the same moment.
//!
//! Depth is decoded on a background thread, so decoding overlaps with the
//! caller's own work. Pairing is described in [`crate::sync`].

use crate::color::{ColorFrame, ColorResolution};
use crate::depth::{DepthEngine, DepthOptions};
use crate::device::DepthConfig;
use crate::proto::color::SyncConfig;
use crate::proto::{DepthMode, Fps};
use crate::streams::{DepthCapture, RawDepthFrame, RawDepthStream, decode};
use crate::sync::{Pairer, SyncStats, expected_color_offset_usec};
use crate::usb::{StreamEvent, StreamStats};
use crate::{Device, Error, Result};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender, TryRecvError, sync_channel};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// What [`Device::start`] streams: like libk4a's `k4a_device_configuration_t`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CaptureConfig {
    /// Depth mode, or `None` for color only.
    pub depth_mode: Option<DepthMode>,
    /// Color resolution, or `None` for depth only. Needs the `color` feature.
    pub color_resolution: Option<ColorResolution>,
    /// Frame rate of both cameras.
    pub fps: Fps,
    /// Sent to the device before either camera starts. Its
    /// `depth_delay_off_color_usec` shifts the depth exposure against color,
    /// and pairing accounts for it.
    pub sync: SyncConfig,
    /// Deliver only captures with both images, dropping frames that have no
    /// partner (libk4a's `synchronized_images_only`). Needs both cameras.
    pub synchronized_images_only: bool,
    pub depth_options: DepthOptions,
    /// Override the starting color-to-depth offset the pairing uses (µs, color
    /// host time minus the depth exposure estimate). `None` uses the value
    /// measured for this configuration
    /// ([`expected_color_offset_usec`](crate::sync::expected_color_offset_usec)).
    /// Only needed if captures pair with a color frame one period early or late.
    pub color_offset_usec: Option<i64>,
}

impl CaptureConfig {
    pub fn new(depth_mode: Option<DepthMode>, color_resolution: Option<ColorResolution>, fps: Fps) -> Self {
        Self {
            depth_mode,
            color_resolution,
            fps,
            sync: SyncConfig::default(),
            synchronized_images_only: false,
            depth_options: DepthOptions::default(),
            color_offset_usec: None,
        }
    }

    pub fn validate(&self) -> Result<()> {
        let bad = |m: String| Err(Error::InvalidConfig(m));
        if self.depth_mode.is_none() && self.color_resolution.is_none() {
            return bad("neither depth nor color is enabled".into());
        }
        if let Some(m) = self.depth_mode
            && self.fps > m.max_fps()
        {
            return bad(format!("{m:?} supports at most {} fps", m.max_fps().as_u32()));
        }
        if let Some(r) = self.color_resolution
            && self.fps > r.max_fps()
        {
            return bad(format!("{r:?} supports at most {} fps", r.max_fps().as_u32()));
        }
        if self.synchronized_images_only && (self.depth_mode.is_none() || self.color_resolution.is_none()) {
            return bad("synchronized_images_only needs both depth and color".into());
        }
        let period_us = 1_000_000 / self.fps.as_u32() as i64;
        if (self.sync.depth_delay_off_color_usec as i64).abs() >= period_us {
            return bad(format!("depth_delay_off_color_usec must be within ±{period_us} µs (one frame) at this rate"));
        }
        Ok(())
    }

    /// The color-to-depth offset pairing starts from (µs); see
    /// [`CaptureConfig::color_offset_usec`].
    pub fn starting_color_offset_usec(&self) -> i64 {
        self.color_offset_usec.unwrap_or_else(|| match (self.depth_mode, self.color_resolution) {
            (Some(m), Some(r)) => expected_color_offset_usec(m, r, self.fps, self.sync.depth_delay_off_color_usec),
            _ => 0,
        })
    }
}

/// A depth frame and the color frame exposed with it. Either may be missing
/// when its partner was dropped, or when that camera is not running.
#[derive(Debug, Clone)]
pub struct Capture {
    pub depth: Option<DepthCapture>,
    pub color: Option<ColorFrame>,
}

enum Event {
    Depth(Result<DepthCapture>),
    #[cfg(feature = "color")]
    Color(ColorFrame),
    Ended(&'static str),
}

/// Background threads poll their sources this often to notice a stop.
const POLL: Duration = Duration::from_millis(100);
/// Decoded frames waiting for the consumer.
const QUEUE: usize = 4;

/// Live depth + color captures; stops both cameras when dropped.
pub struct CaptureStream<'d> {
    config: CaptureConfig,
    rx: Option<Receiver<Event>>,
    stop: Arc<AtomicBool>,
    workers: Vec<JoinHandle<()>>,
    pairer: Pairer<DepthCapture, ColorFrame>,
    wrong_size: Arc<AtomicU64>,
    depth: Option<RawDepthStream<'d>>,
    #[cfg(feature = "color")]
    color: Option<crate::color::ColorStream<'d>>,
}

impl Device {
    /// Start depth and/or color and deliver them as synchronized [`Capture`]s
    /// (libk4a's `k4a_device_start_cameras` + `k4a_device_get_capture`).
    ///
    /// Starts in libk4a's order: sync config, color, then depth. Color needs the
    /// `color` feature (macOS for now).
    pub fn start(&self, config: CaptureConfig) -> Result<CaptureStream<'_>> {
        config.validate()?;

        #[cfg(feature = "color")]
        let mut color = match config.color_resolution {
            Some(resolution) => {
                Some(self.start_color(crate::color::ColorConfig { resolution, fps: config.fps, sync: config.sync })?)
            }
            None => None,
        };
        #[cfg(not(feature = "color"))]
        if config.color_resolution.is_some() {
            return Err(Error::Color("color capture needs the `color` feature".into()));
        }

        let mut depth = match config.depth_mode {
            Some(mode) => {
                Some(self.start_depth_raw(DepthConfig { mode, fps: config.fps, sync: config.sync, queue_depth: 4 })?)
            }
            None => None,
        };

        let (tx, rx) = sync_channel(QUEUE);
        let stop = Arc::new(AtomicBool::new(false));
        let wrong_size = Arc::new(AtomicU64::new(0));
        let mut workers = Vec::new();
        if let Some(d) = depth.as_mut() {
            let engine = DepthEngine::new(d.calibration_blob(), d.mode(), config.depth_options)?;
            let source = d.take_receiver().expect("fresh stream");
            let (mode, tx, stop, wrong_size) = (d.mode(), tx.clone(), stop.clone(), wrong_size.clone());
            workers.push(
                std::thread::Builder::new()
                    .name("k4a-depth-decode".into())
                    .spawn(move || depth_worker(source, engine, mode, tx, stop, wrong_size))
                    .map_err(|e| Error::StreamEnded(format!("cannot start the depth thread: {e}")))?,
            );
        }
        #[cfg(feature = "color")]
        if let Some(source) = color.as_mut().and_then(|c| c.take_receiver()) {
            let (tx, stop) = (tx.clone(), stop.clone());
            workers.push(
                std::thread::Builder::new()
                    .name("k4a-color-forward".into())
                    .spawn(move || color_worker(source, tx, stop))
                    .map_err(|e| Error::StreamEnded(format!("cannot start the color thread: {e}")))?,
            );
        }
        drop(tx);

        Ok(CaptureStream {
            config,
            rx: Some(rx),
            stop,
            workers,
            pairer: Pairer::new(
                config.fps,
                config.depth_mode.is_some(),
                config.color_resolution.is_some(),
                config.synchronized_images_only,
                config.starting_color_offset_usec(),
            ),
            wrong_size,
            depth,
            #[cfg(feature = "color")]
            color,
        })
    }
}

fn depth_worker(
    source: Receiver<StreamEvent>,
    mut engine: DepthEngine,
    mode: DepthMode,
    tx: SyncSender<Event>,
    stop: Arc<AtomicBool>,
    wrong_size: Arc<AtomicU64>,
) {
    let want = mode.sensor_mode().raw_size();
    let mut index = 0;
    while !stop.load(Ordering::Relaxed) {
        match source.recv_timeout(POLL) {
            Ok(StreamEvent::Data { bytes, host_time }) => {
                if bytes.len() != want {
                    wrong_size.fetch_add(1, Ordering::Relaxed);
                    log::warn!("depth capture size {} != expected {want}; dropped", bytes.len());
                    continue;
                }
                let frame = RawDepthFrame { mode, data: bytes, host_time, index };
                index += 1;
                if tx.send(Event::Depth(decode(&mut engine, &frame))).is_err() {
                    return;
                }
            }
            Ok(StreamEvent::Error(e)) => log::warn!("depth stream transfer error: {e}"),
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => {
                let _ = tx.send(Event::Ended("depth stream thread exited"));
                return;
            }
        }
    }
}

#[cfg(feature = "color")]
fn color_worker(source: Receiver<ColorFrame>, tx: SyncSender<Event>, stop: Arc<AtomicBool>) {
    let mut index = 0;
    while !stop.load(Ordering::Relaxed) {
        match source.recv_timeout(POLL) {
            Ok(mut frame) => {
                frame.index = index;
                index += 1;
                if tx.send(Event::Color(frame)).is_err() {
                    return;
                }
            }
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => {
                let _ = tx.send(Event::Ended("color capture stopped"));
                return;
            }
        }
    }
}

impl CaptureStream<'_> {
    pub fn config(&self) -> &CaptureConfig {
        &self.config
    }

    /// Wait for the next capture. `Ok(None)` on timeout.
    ///
    /// A depth frame is held until its color partner arrives (color reaches
    /// the host 15–65 ms after depth on macOS), so captures come out a little
    /// later than a lone depth stream would deliver them.
    pub fn next(&mut self, timeout: Duration) -> Result<Option<Capture>> {
        let deadline = Instant::now() + timeout;
        loop {
            let rx = self.rx.as_ref().expect("receiver lives until drop");
            let mut events = Vec::new();
            loop {
                match rx.try_recv() {
                    Ok(ev) => events.push(ev),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => return Err(Error::StreamEnded("capture threads exited".into())),
                }
            }
            // Queue every event before reporting an error, so none is lost.
            let mut first_error = None;
            for ev in events {
                if let Err(e) = self.push(ev) {
                    first_error.get_or_insert(e);
                }
            }
            if let Some(e) = first_error {
                return Err(e);
            }
            let now = Instant::now();
            if let Some(m) = self.pairer.pop(now) {
                return Ok(Some(Capture { depth: m.depth, color: m.color }));
            }
            if now >= deadline {
                return Ok(None);
            }
            let wake = self.pairer.next_deadline().map_or(deadline, |d| d.min(deadline));
            let rx = self.rx.as_ref().expect("receiver lives until drop");
            match rx.recv_timeout(wake.saturating_duration_since(now)) {
                Ok(ev) => self.push(ev)?,
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => {
                    return Err(Error::StreamEnded("capture threads exited".into()));
                }
            }
        }
    }

    fn push(&mut self, ev: Event) -> Result<()> {
        match ev {
            Event::Depth(d) => {
                let d = d?;
                let (ts, host) = (d.device_timestamp_usec, d.host_time);
                self.pairer.push_depth(d, ts, host);
            }
            #[cfg(feature = "color")]
            Event::Color(c) => {
                let t = c.host_time;
                self.pairer.push_color(c, t);
            }
            Event::Ended(why) => return Err(Error::StreamEnded(why.into())),
        }
        Ok(())
    }

    /// How many captures were paired, delivered alone or discarded.
    pub fn sync_stats(&self) -> SyncStats {
        self.pairer.stats()
    }

    /// The color-to-depth offset pairing currently uses (µs, color host time
    /// minus the depth exposure estimate), tracked from recent pairs.
    pub fn color_offset_usec(&self) -> i64 {
        self.pairer.color_offset_usec()
    }

    /// USB statistics of the depth stream.
    pub fn depth_usb_stats(&self) -> Option<&StreamStats> {
        self.depth.as_ref().map(|d| d.stats())
    }

    /// Depth transfers discarded because their size did not match the mode.
    pub fn depth_wrong_size_count(&self) -> u64 {
        self.wrong_size.load(Ordering::Relaxed)
    }

    /// Color frames the camera produced that were dropped because the
    /// consumer fell behind.
    pub fn color_dropped(&self) -> u64 {
        #[cfg(feature = "color")]
        if let Some(c) = &self.color {
            return c.dropped();
        }
        0
    }

    /// Stop the background threads.
    fn shutdown(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        // Unblock workers waiting to hand over a frame.
        self.rx = None;
        for w in self.workers.drain(..) {
            let _ = w.join();
        }
    }

    /// Stop both cameras and report errors (dropping the stream stops them quietly).
    pub fn stop(mut self) -> Result<()> {
        self.shutdown();
        if let Some(d) = self.depth.take() {
            d.stop()?;
        }
        #[cfg(feature = "color")]
        if let Some(c) = self.color.take() {
            c.stop()?;
        }
        Ok(())
    }
}

impl Drop for CaptureStream<'_> {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_validation() {
        let ok = CaptureConfig::new(Some(DepthMode::NfovUnbinned), Some(ColorResolution::R720p), Fps::F30);
        assert!(ok.validate().is_ok());
        assert!(CaptureConfig::new(None, None, Fps::F30).validate().is_err());
        assert!(CaptureConfig::new(Some(DepthMode::WfovUnbinned), None, Fps::F30).validate().is_err());
        assert!(CaptureConfig::new(None, Some(ColorResolution::R3072p), Fps::F30).validate().is_err());
        let mut sync_only = CaptureConfig::new(Some(DepthMode::NfovUnbinned), None, Fps::F30);
        sync_only.synchronized_images_only = true;
        assert!(sync_only.validate().is_err());
        let mut delayed = ok;
        delayed.sync.depth_delay_off_color_usec = 40_000;
        assert!(delayed.validate().is_err());
        delayed.fps = Fps::F15;
        assert!(delayed.validate().is_ok());
    }

    #[test]
    fn starting_offset_comes_from_the_table_unless_overridden() {
        let mut c = CaptureConfig::new(Some(DepthMode::NfovUnbinned), Some(ColorResolution::R720p), Fps::F30);
        assert_eq!(c.starting_color_offset_usec(), -13_000);
        c.color_offset_usec = Some(5_000);
        assert_eq!(c.starting_color_offset_usec(), 5_000);
    }
}
