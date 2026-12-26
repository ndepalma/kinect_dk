//! macOS color capture through AVFoundation.
//!
//! This is the crate's only module with `unsafe` code: calls into Apple's
//! Objective-C frameworks (via the `objc2` bindings) and one raw read of the
//! locked pixel buffer. Each block states why it is sound.
#![allow(unsafe_code)]

use super::{ColorConfig, ColorFrame};
use crate::{Error, Fps, Result};
use objc2::rc::Retained;
use objc2::runtime::{AnyObject, Bool, ProtocolObject};
use objc2::{AllocAnyThread, DefinedClass, define_class, msg_send};
use objc2_av_foundation::{
    AVAuthorizationStatus, AVCaptureConnection, AVCaptureDevice, AVCaptureDeviceDiscoverySession,
    AVCaptureDeviceFormat, AVCaptureDeviceInput, AVCaptureDevicePosition, AVCaptureDeviceTypeExternal, AVCaptureOutput,
    AVCaptureSession, AVCaptureVideoDataOutput, AVCaptureVideoDataOutputSampleBufferDelegate, AVMediaTypeVideo,
};
use objc2_core_foundation::CFString;
use objc2_core_media::{CMClock, CMSampleBuffer, CMTime, CMVideoFormatDescriptionGetDimensions};
use objc2_core_video::{
    CVPixelBufferGetBaseAddress, CVPixelBufferGetBytesPerRow, CVPixelBufferGetHeight, CVPixelBufferGetPixelFormatType,
    CVPixelBufferGetWidth, CVPixelBufferLockBaseAddress, CVPixelBufferLockFlags, CVPixelBufferUnlockBaseAddress,
    kCVPixelBufferPixelFormatTypeKey, kCVPixelFormatType_32BGRA,
};
use objc2_foundation::{NSArray, NSDictionary, NSNumber, NSObject, NSObjectProtocol, NSString};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender, TrySendError, sync_channel};
use std::time::{Duration, Instant};

const KINECT_VID_PID: &str = "045e097d";
/// AVFoundation's native format for the Kinect (MJPEG decoded by macOS).
const FOURCC_420V: u32 = u32::from_be_bytes(*b"420v");
/// Frames queued between the camera thread and the consumer.
const QUEUE_DEPTH: usize = 2;

struct DelegateIvars {
    tx: SyncSender<ColorFrame>,
    dropped: Arc<AtomicU64>,
}

define_class!(
    // SAFETY: NSObject has no subclassing requirements and the class has no Drop impl.
    #[unsafe(super(NSObject))]
    #[name = "K4AColorSampleDelegate"]
    #[ivars = DelegateIvars]
    struct SampleDelegate;

    unsafe impl NSObjectProtocol for SampleDelegate {}

    // SAFETY: the method signature matches the protocol's
    // `captureOutput:didOutputSampleBuffer:fromConnection:`.
    unsafe impl AVCaptureVideoDataOutputSampleBufferDelegate for SampleDelegate {
        #[unsafe(method(captureOutput:didOutputSampleBuffer:fromConnection:))]
        fn did_output(&self, _output: &AVCaptureOutput, sample: &CMSampleBuffer, _connection: &AVCaptureConnection) {
            let Some(frame) = copy_bgra(sample) else { return };
            match self.ivars().tx.try_send(frame) {
                Ok(()) | Err(TrySendError::Disconnected(_)) => {}
                Err(TrySendError::Full(_)) => {
                    self.ivars().dropped.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
    }
);

impl SampleDelegate {
    fn new(tx: SyncSender<ColorFrame>, dropped: Arc<AtomicU64>) -> Retained<Self> {
        let this = Self::alloc().set_ivars(DelegateIvars { tx, dropped });
        // SAFETY: plain NSObject initialisation of a freshly allocated object.
        unsafe { msg_send![super(this), init] }
    }
}

/// Copy a BGRA sample buffer into a tightly packed [`ColorFrame`].
fn copy_bgra(sample: &CMSampleBuffer) -> Option<ColorFrame> {
    // SAFETY: `sample` is a valid sample buffer for the duration of the callback.
    let (image, pts) = unsafe { (sample.image_buffer()?, sample.presentation_time_stamp()) };
    // Presentation timestamps are on the host clock; turn the frame's age into an Instant.
    // SAFETY: plain CoreMedia clock/time queries.
    let age = unsafe { CMClock::host_time_clock().time().seconds() - pts.seconds() };
    let host_time =
        Instant::now().checked_sub(Duration::from_secs_f64(age.clamp(0.0, 10.0))).unwrap_or_else(Instant::now);

    if CVPixelBufferGetPixelFormatType(&image) != kCVPixelFormatType_32BGRA {
        return None;
    }
    // SAFETY: lock/unlock are paired below; the buffer is retained by `image`.
    if unsafe { CVPixelBufferLockBaseAddress(&image, CVPixelBufferLockFlags::ReadOnly) } != 0 {
        return None;
    }
    let (w, h) = (CVPixelBufferGetWidth(&image), CVPixelBufferGetHeight(&image));
    let stride = CVPixelBufferGetBytesPerRow(&image);
    let base = CVPixelBufferGetBaseAddress(&image).cast::<u8>().cast_const();
    let row = w * 4;
    let mut data = Vec::new();
    if !base.is_null() && stride >= row {
        data.reserve_exact(row * h);
        for y in 0..h {
            // SAFETY: while locked, a non-planar buffer holds `h` rows of `stride`
            // bytes at `base`, and `row <= stride`.
            data.extend_from_slice(unsafe { std::slice::from_raw_parts(base.add(y * stride), row) });
        }
    }
    // SAFETY: matches the lock above.
    unsafe { CVPixelBufferUnlockBaseAddress(&image, CVPixelBufferLockFlags::ReadOnly) };
    (data.len() == row * h).then_some(ColorFrame { width: w as u32, height: h as u32, data, host_time, index: 0 })
}

fn fps_value(fps: Fps) -> f64 {
    match fps {
        Fps::F5 => 5.0,
        Fps::F15 => 15.0,
        Fps::F30 => 30.0,
    }
}

fn color_err(what: &str) -> Error {
    Error::Color(what.to_string())
}

/// Ask for camera access if macOS hasn't asked yet; fail clearly if it was refused.
fn ensure_camera_access() -> Result<()> {
    // SAFETY: AVMediaTypeVideo is a constant NSString provided by AVFoundation.
    let media = unsafe { AVMediaTypeVideo }.ok_or_else(|| color_err("AVMediaTypeVideo unavailable"))?;
    // SAFETY: valid media type, as above.
    match unsafe { AVCaptureDevice::authorizationStatusForMediaType(media) } {
        AVAuthorizationStatus::Authorized => Ok(()),
        AVAuthorizationStatus::NotDetermined => {
            let (tx, rx) = std::sync::mpsc::channel();
            let handler = block2::RcBlock::new(move |granted: Bool| {
                let _ = tx.send(granted.as_bool());
            });
            // SAFETY: valid media type; the block is retained by AVFoundation until called.
            unsafe { AVCaptureDevice::requestAccessForMediaType_completionHandler(media, &handler) };
            match rx.recv_timeout(Duration::from_secs(120)) {
                Ok(true) => Ok(()),
                Ok(false) => Err(color_err("camera access was denied")),
                Err(_) => Err(color_err("timed out waiting for the camera-permission prompt")),
            }
        }
        _ => Err(color_err(
            "camera access is denied; allow it for the app running this program in \
             System Settings > Privacy & Security > Camera",
        )),
    }
}

/// The AVFoundation device for this Kinect's color camera. Its `uniqueID` is
/// `0x<USB location ID><VID><PID>`, so with the location from `nusb` we can pick
/// the right camera even with several Kinects or other webcams attached.
fn find_device(location_id: Option<u32>) -> Result<Retained<AVCaptureDevice>> {
    // SAFETY: constant NSString / device-type values from AVFoundation; discovery
    // session arguments are valid.
    let devices = unsafe {
        let media = AVMediaTypeVideo.ok_or_else(|| color_err("AVMediaTypeVideo unavailable"))?;
        let types = NSArray::from_slice(&[AVCaptureDeviceTypeExternal]);
        AVCaptureDeviceDiscoverySession::discoverySessionWithDeviceTypes_mediaType_position(
            &types,
            Some(media),
            AVCaptureDevicePosition::Unspecified,
        )
        .devices()
    };
    // SAFETY: reading a property of a valid device.
    let id_of = |d: &AVCaptureDevice| unsafe { d.uniqueID() }.to_string().to_ascii_lowercase();
    if let Some(loc) = location_id {
        let want = format!("0x{loc:x}{KINECT_VID_PID}");
        if let Some(d) = devices.iter().find(|d| id_of(d) == want) {
            return Ok(d);
        }
    }
    let mut kinects = devices.iter().filter(|d| id_of(d).ends_with(KINECT_VID_PID));
    match (kinects.next(), kinects.next()) {
        (Some(d), None) => Ok(d),
        (None, _) => Err(color_err("the Kinect's color camera is not visible to AVFoundation")),
        (Some(_), Some(_)) => Err(color_err("several Kinect color cameras found and none matched this device")),
    }
}

/// The device format and frame duration for `config`.
fn find_format(device: &AVCaptureDevice, config: ColorConfig) -> Result<(Retained<AVCaptureDeviceFormat>, CMTime)> {
    let (w, h) = config.resolution.size();
    let fps = fps_value(config.fps);
    // SAFETY: reading properties of a valid device and its formats.
    unsafe {
        for format in device.formats().iter() {
            let desc = format.formatDescription();
            let dims = CMVideoFormatDescriptionGetDimensions(&desc);
            if (dims.width as u32, dims.height as u32) != (w, h) || desc.media_sub_type() != FOURCC_420V {
                continue;
            }
            for range in format.videoSupportedFrameRateRanges().iter() {
                if (range.maxFrameRate() - fps).abs() < 0.5 {
                    // Use the device's own duration value; an arbitrary one may be rejected.
                    return Ok((format, range.minFrameDuration()));
                }
            }
        }
    }
    Err(color_err(&format!("the camera offers no {w}x{h} format at {fps} fps")))
}

/// A running AVFoundation capture session.
pub(super) struct Capture {
    session: Retained<AVCaptureSession>,
    output: Retained<AVCaptureVideoDataOutput>,
    /// Taken by [`Capture::take_receiver`] when a capture stream forwards frames itself.
    rx: Option<Receiver<ColorFrame>>,
    dropped: Arc<AtomicU64>,
    running: bool,
    // Kept alive for the session's lifetime.
    _delegate: Retained<SampleDelegate>,
    _queue: dispatch2::DispatchRetained<dispatch2::DispatchQueue>,
}

impl Capture {
    pub(super) fn start(location_id: Option<u32>, config: ColorConfig) -> Result<Self> {
        ensure_camera_access()?;
        let device = find_device(location_id)?;
        let (format, frame_duration) = find_format(&device, config)?;

        // SAFETY: creating an input for a valid device.
        let input = unsafe { AVCaptureDeviceInput::deviceInputWithDevice_error(&device) }
            .map_err(|e| color_err(&format!("cannot open the color camera: {}", e.localizedDescription())))?;

        // Ask AVFoundation for BGRA: macOS converts from the camera's format for us.
        // SAFETY: kCVPixelBufferPixelFormatTypeKey is a constant CFString, and
        // CFString is toll-free bridged to NSString, so the pointer cast is valid.
        let key: &NSString = unsafe { &*(kCVPixelBufferPixelFormatTypeKey as *const CFString).cast::<NSString>() };
        let bgra = NSNumber::new_u32(kCVPixelFormatType_32BGRA);
        let settings = NSDictionary::<NSString, AnyObject>::from_slices(&[key], &[bgra.as_ref()]);

        let (tx, rx) = sync_channel(QUEUE_DEPTH);
        let dropped = Arc::new(AtomicU64::new(0));
        let delegate = SampleDelegate::new(tx, dropped.clone());
        let queue = dispatch2::DispatchQueue::new("k4a.color", None);

        // SAFETY: all objects are valid and kept alive by `Capture`. The format and
        // frame duration come from the device's own lists, so AVFoundation accepts
        // them; lock/unlock of the device configuration are paired.
        unsafe {
            let session = AVCaptureSession::new();
            let output = AVCaptureVideoDataOutput::new();
            output.setVideoSettings(Some(&settings));
            output.setAlwaysDiscardsLateVideoFrames(true);
            output.setSampleBufferDelegate_queue(Some(ProtocolObject::from_ref(&*delegate)), Some(&queue));

            session.beginConfiguration();
            if !session.canAddInput(&input) || !session.canAddOutput(&output) {
                session.commitConfiguration();
                return Err(color_err("AVFoundation refused the color camera configuration"));
            }
            session.addInput(&input);
            session.addOutput(&output);
            // Set the format after adding the input (adding it can reset the format),
            // and keep the lock until the session runs so the format sticks.
            device
                .lockForConfiguration()
                .map_err(|e| color_err(&format!("cannot configure the color camera: {}", e.localizedDescription())))?;
            device.setActiveFormat(&format);
            device.setActiveVideoMinFrameDuration(frame_duration);
            device.setActiveVideoMaxFrameDuration(frame_duration);
            session.commitConfiguration();
            session.startRunning();
            device.unlockForConfiguration();

            Ok(Self { session, output, rx: Some(rx), dropped, running: true, _delegate: delegate, _queue: queue })
        }
    }

    pub(super) fn recv(&self, timeout: Duration) -> Result<Option<ColorFrame>> {
        let rx = self.rx.as_ref().ok_or_else(|| Error::StreamEnded("color frames are read elsewhere".into()))?;
        match rx.recv_timeout(timeout) {
            Ok(f) => Ok(Some(f)),
            Err(RecvTimeoutError::Timeout) => Ok(None),
            Err(RecvTimeoutError::Disconnected) => Err(Error::StreamEnded("color capture stopped".into())),
        }
    }

    pub(super) fn take_receiver(&mut self) -> Option<Receiver<ColorFrame>> {
        self.rx.take()
    }

    pub(super) fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }

    pub(super) fn stop(&mut self) {
        if std::mem::take(&mut self.running) {
            // SAFETY: valid session/output; stopRunning blocks until capture has stopped,
            // after which no more delegate callbacks are delivered.
            unsafe {
                self.session.stopRunning();
                self.output.setSampleBufferDelegate_queue(None, None);
            }
        }
    }
}

impl Drop for Capture {
    fn drop(&mut self) {
        self.stop();
    }
}
