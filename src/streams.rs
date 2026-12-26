use crate::proto::imu::ImuPayload;
use crate::proto::{DepthMode, ImuSample};
use crate::usb::{BulkStream, ColorMcu, StreamEvent, StreamStats};
use crate::{Device, Error, Result};
use std::collections::VecDeque;
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::time::{Duration, Instant};

/// One undecoded depth capture from the sensor.
#[derive(Debug, Clone)]
pub struct RawDepthFrame {
    pub mode: DepthMode,
    /// Exactly `mode.sensor_mode().raw_size()` bytes.
    pub data: Vec<u8>,
    pub host_time: Instant,
    /// Sequence number of delivered frames (gaps = frames the consumer missed).
    pub index: u64,
}

fn recv(rx: &Receiver<StreamEvent>, timeout: Duration) -> Result<Option<StreamEvent>> {
    match rx.recv_timeout(timeout) {
        Ok(ev) => Ok(Some(ev)),
        Err(RecvTimeoutError::Timeout) => Ok(None),
        Err(RecvTimeoutError::Disconnected) => Err(Error::StreamEnded("stream thread exited".into())),
    }
}

/// Raw depth stream; stops the sensor when dropped.
pub struct RawDepthStream<'d> {
    dev: &'d Device,
    mode: DepthMode,
    blob: Vec<u8>,
    stream: Option<BulkStream>,
    /// Taken by [`RawDepthStream::take_receiver`] when a capture stream reads frames itself.
    rx: Option<Receiver<StreamEvent>>,
    index: u64,
    wrong_size: u64,
}

impl<'d> RawDepthStream<'d> {
    pub(crate) fn new(
        dev: &'d Device,
        mode: DepthMode,
        blob: Vec<u8>,
        stream: BulkStream,
        rx: Receiver<StreamEvent>,
    ) -> Self {
        Self { dev, mode, blob, stream: Some(stream), rx: Some(rx), index: 0, wrong_size: 0 }
    }

    /// Hand the transfer channel to a capture stream, which checks sizes and
    /// numbers frames itself; [`next`](Self::next) then reports the stream as ended.
    pub(crate) fn take_receiver(&mut self) -> Option<Receiver<StreamEvent>> {
        self.rx.take()
    }

    pub fn mode(&self) -> DepthMode {
        self.mode
    }

    /// Depth-engine calibration blob (NV tag 2) read when the stream started.
    pub fn calibration_blob(&self) -> &[u8] {
        &self.blob
    }

    pub fn stats(&self) -> &StreamStats {
        self.stream.as_ref().expect("live stream").stats()
    }

    /// Transfers whose size didn't match the mode (discarded, as libk4a does).
    pub fn wrong_size_count(&self) -> u64 {
        self.wrong_size
    }

    /// Wait for the next complete capture. `Ok(None)` on timeout.
    pub fn next(&mut self, timeout: Duration) -> Result<Option<RawDepthFrame>> {
        let deadline = Instant::now() + timeout;
        let want = self.mode.sensor_mode().raw_size();
        let rx = self.rx.as_ref().ok_or_else(|| Error::StreamEnded("depth frames are read elsewhere".into()))?;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            match recv(rx, left)? {
                None => return Ok(None),
                Some(StreamEvent::Error(e)) => log::warn!("depth stream transfer error: {e}"),
                Some(StreamEvent::Data { bytes, host_time }) => {
                    if bytes.len() != want {
                        self.wrong_size += 1;
                        log::warn!("depth capture size {} != expected {want}; dropped", bytes.len());
                        continue;
                    }
                    let index = self.index;
                    self.index += 1;
                    return Ok(Some(RawDepthFrame { mode: self.mode, data: bytes, host_time, index }));
                }
            }
        }
    }

    /// Stop streaming and report command errors (dropping stops quietly).
    pub fn stop(mut self) -> Result<()> {
        let s = self.stream.take();
        Ok(self.dev.depth.stop_streaming(s, false)?)
    }
}

impl Drop for RawDepthStream<'_> {
    fn drop(&mut self) {
        if let Some(s) = self.stream.take() {
            let _ = self.dev.depth.stop_streaming(Some(s), true);
        }
    }
}

/// IMU sample stream; stops the IMU when dropped.
pub struct ImuStream<'d> {
    color: &'d ColorMcu,
    stream: Option<BulkStream>,
    rx: Receiver<StreamEvent>,
    pending: VecDeque<ImuSample>,
}

impl<'d> ImuStream<'d> {
    pub(crate) fn new(color: &'d ColorMcu, stream: BulkStream, rx: Receiver<StreamEvent>) -> Self {
        Self { color, stream: Some(stream), rx, pending: VecDeque::new() }
    }

    pub fn stats(&self) -> &StreamStats {
        self.stream.as_ref().expect("live stream").stats()
    }

    /// Next sample (unrectified: factory IMU calibration is not yet applied). `Ok(None)` on timeout.
    pub fn next(&mut self, timeout: Duration) -> Result<Option<ImuSample>> {
        let deadline = Instant::now() + timeout;
        while self.pending.is_empty() {
            let left = deadline.saturating_duration_since(Instant::now());
            match recv(&self.rx, left)? {
                None => return Ok(None),
                Some(StreamEvent::Error(e)) => log::warn!("IMU stream transfer error: {e}"),
                Some(StreamEvent::Data { bytes, .. }) => match ImuPayload::parse(&bytes) {
                    Ok(p) => self.pending.extend(p.samples()),
                    Err(e) => log::warn!("bad IMU packet ({} bytes): {e}", bytes.len()),
                },
            }
        }
        Ok(self.pending.pop_front())
    }

    pub fn stop(mut self) -> Result<()> {
        let s = self.stream.take();
        Ok(self.color.stop_imu(s)?)
    }
}

impl Drop for ImuStream<'_> {
    fn drop(&mut self) {
        if let Some(s) = self.stream.take() {
            let _ = self.color.stop_imu(Some(s));
        }
    }
}

/// A decoded depth capture.
#[derive(Debug, Clone)]
pub struct DepthCapture {
    pub mode: DepthMode,
    pub width: u32,
    pub height: u32,
    /// Depth along the optical axis in millimetres, row-major; 0 = invalid.
    /// `None` in passive-IR mode.
    pub depth_mm: Option<Vec<u16>>,
    /// Active IR brightness (ToF modes) or passive IR counts.
    pub ir: Vec<u16>,
    /// Device timestamp (centre of exposure), µs. 0 if the footer was unreadable.
    pub device_timestamp_usec: u64,
    pub host_time: Instant,
    pub sensor_temp_c: f32,
    pub index: u64,
}

/// Raw stream + depth engine: yields decoded captures. Stops the sensor when dropped.
pub struct DepthStream<'d> {
    raw: RawDepthStream<'d>,
    engine: crate::depth::DepthEngine,
}

impl<'d> DepthStream<'d> {
    pub(crate) fn new(raw: RawDepthStream<'d>, options: crate::depth::DepthOptions) -> Result<Self> {
        let engine = crate::depth::DepthEngine::new(raw.calibration_blob(), raw.mode(), options)?;
        Ok(Self { raw, engine })
    }

    pub fn raw(&self) -> &RawDepthStream<'d> {
        &self.raw
    }

    /// Next decoded capture. `Ok(None)` on timeout.
    pub fn next(&mut self, timeout: Duration) -> Result<Option<DepthCapture>> {
        let Some(f) = self.raw.next(timeout)? else { return Ok(None) };
        Ok(Some(self.decode(&f)?))
    }

    /// Decode a raw frame from this stream (also usable on frames kept from [`RawDepthStream`]).
    pub fn decode(&mut self, f: &RawDepthFrame) -> Result<DepthCapture> {
        decode(&mut self.engine, f)
    }

    pub fn stop(self) -> Result<()> {
        self.raw.stop()
    }
}

/// Run the depth engine on one raw frame.
pub(crate) fn decode(engine: &mut crate::depth::DepthEngine, f: &RawDepthFrame) -> Result<DepthCapture> {
    let info = *engine.mode_info();
    let n = engine.pixel_count();
    let tof = info.calibration_mode.is_some();
    let mut depth = tof.then(|| vec![0u16; n]);
    let mut ir = vec![0u16; n];
    let footer = engine.process(&f.data, depth.as_deref_mut(), Some(&mut ir))?;
    Ok(DepthCapture {
        mode: f.mode,
        width: info.width,
        height: info.height,
        depth_mm: depth,
        ir,
        device_timestamp_usec: crate::proto::ticks_to_usec(footer.center_of_exposure_ticks),
        host_time: f.host_time,
        sensor_temp_c: footer.sensor_temp_c,
        index: f.index,
    })
}

impl DepthStream<'_> {
    /// Next undecoded frame (decode it with [`DepthStream::decode`]), useful for timing or keeping raw data.
    pub fn raw_next(&mut self, timeout: Duration) -> Result<Option<RawDepthFrame>> {
        self.raw.next(timeout)
    }
}
