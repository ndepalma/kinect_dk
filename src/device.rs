use crate::calib::Calibration;
use crate::proto::color::SyncConfig;
use crate::proto::{DepthMode, FirmwareVersions, Fps};
use crate::streams::{DepthStream, ImuStream, RawDepthStream};
use crate::usb::nusb::{self, MaybeFuture};
use crate::usb::{ColorMcu, DepthMcu, KinectUsbInfo, UsbError};
use crate::{Error, Result};
use std::sync::atomic::{AtomicBool, Ordering};

/// Depth streaming configuration.
#[derive(Debug, Clone, Copy)]
pub struct DepthConfig {
    pub mode: DepthMode,
    pub fps: Fps,
    /// Sent to the color MCU before starting (libk4a does this in `k4a_device_start_cameras`).
    /// Ignored if the color camera is already running: the MCU refuses changes then,
    /// and the sync settings given to `start_color` apply instead.
    pub sync: SyncConfig,
    /// How many undelivered frames to buffer before dropping new ones.
    pub queue_depth: usize,
}

impl DepthConfig {
    pub fn new(mode: DepthMode, fps: Fps) -> Self {
        Self { mode, fps, sync: SyncConfig::default(), queue_depth: 4 }
    }

    pub fn validate(&self) -> Result<()> {
        if self.fps > self.mode.max_fps() {
            return Err(Error::InvalidConfig(format!(
                "{:?} supports at most {} fps",
                self.mode,
                self.mode.max_fps().as_u32()
            )));
        }
        Ok(())
    }
}

/// An open Azure Kinect.
pub struct Device {
    pub(crate) depth: DepthMcu,
    pub(crate) color: Option<ColorMcu>,
    info: KinectUsbInfo,
    serial: String,
    firmware: FirmwareVersions,
    calibration_json: Vec<u8>,
    /// Set while a color stream is running (see `start_color`).
    pub(crate) color_active: AtomicBool,
    // Keep the device handles alive for as long as the claimed interfaces.
    _depth_dev: nusb::Device,
    _color_dev: Option<nusb::Device>,
}

impl Device {
    /// Kinects currently attached.
    pub fn list() -> Result<Vec<KinectUsbInfo>> {
        Ok(crate::usb::enumerate()?)
    }

    /// Open the `index`th Kinect (same ordering as [`Device::list`]).
    ///
    /// Mirrors `k4a_device_open`: claim the depth MCU, wait for it to answer, read
    /// identity + factory calibration, claim the color/IMU MCU, and issue a quiet
    /// depth stop in case a previous session crashed while streaming.
    pub fn open(index: usize) -> Result<Self> {
        let info = Self::list()?.into_iter().nth(index).ok_or(UsbError::NotFound(index))?;
        Self::open_info(info)
    }

    pub fn open_info(info: KinectUsbInfo) -> Result<Self> {
        let depth_dev = info.depth.open().wait().map_err(UsbError::from)?;
        let depth = DepthMcu::open(&depth_dev)?;
        let firmware = depth.wait_ready()?;
        let serial = depth.serial_number()?;
        let calibration_json = depth.calibration_json()?;

        let (color_dev, color) = match &info.color {
            Some(ci) => match ci.open().wait().map_err(UsbError::from).and_then(|d| Ok((ColorMcu::open(&d)?, d))) {
                Ok((mcu, d)) => (Some(d), Some(mcu)),
                Err(e) => {
                    log::warn!("could not open color/IMU MCU ({e}); IMU and sync config unavailable");
                    (None, None)
                }
            },
            None => {
                log::warn!("no color/IMU device paired with depth device");
                (None, None)
            }
        };

        depth.stop_streaming(None, true)?;
        Ok(Self {
            depth,
            color,
            info,
            serial,
            firmware,
            calibration_json,
            color_active: AtomicBool::new(false),
            _depth_dev: depth_dev,
            _color_dev: color_dev,
        })
    }

    pub fn usb_info(&self) -> &KinectUsbInfo {
        &self.info
    }

    pub fn serial_number(&self) -> &str {
        &self.serial
    }

    pub fn firmware(&self) -> &FirmwareVersions {
        &self.firmware
    }

    /// Factory calibration JSON exactly as stored on the device.
    pub fn calibration_json(&self) -> &[u8] {
        let end = self.calibration_json.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1);
        &self.calibration_json[..end]
    }

    pub fn calibration(&self) -> Result<Calibration> {
        Ok(Calibration::from_json(&self.calibration_json)?)
    }

    pub fn depth_mcu(&self) -> &DepthMcu {
        &self.depth
    }

    pub fn color_mcu(&self) -> Option<&ColorMcu> {
        self.color.as_ref()
    }

    /// Send the multi-device sync settings to the color MCU (`SET_SYS_CFG`).
    pub(crate) fn apply_sync_config(&self, sync: &SyncConfig) -> Result<()> {
        let Some(c) = &self.color else { return Ok(()) };
        // If the previous session was killed while streaming (e.g. Ctrl-C), the
        // color MCU rejects the first SET_SYS_CFG with status 1; a retry ~50 ms
        // later succeeds (measured: always on the 2nd attempt). Clean exits
        // never hit this, so the retry costs nothing in the normal case.
        let mut attempt = 1;
        loop {
            match c.set_sync_config(sync) {
                Ok(()) => return Ok(()),
                Err(e) if attempt < 3 => {
                    log::debug!("sync config attempt {attempt} failed ({e}); retrying");
                    attempt += 1;
                    std::thread::sleep(std::time::Duration::from_millis(50));
                }
                Err(e) => return Err(e.into()),
            }
        }
    }

    /// Start streaming raw depth captures. Follows `depth_start`: set mode → read
    /// the depth-engine calibration blob → set fps → start.
    pub fn start_depth_raw(&self, config: DepthConfig) -> Result<RawDepthStream<'_>> {
        config.validate()?;
        // libk4a sends the sync config once, before starting color and then depth.
        // With color already running the MCU rejects it, so only send it here when
        // depth is started on its own.
        if !self.color_active.load(Ordering::Acquire) {
            self.apply_sync_config(&config.sync)?;
        }
        let sensor_mode = config.mode.sensor_mode();
        self.depth.set_mode(sensor_mode)?;
        let blob = self.depth.calibration_blob()?;
        self.depth.set_fps(config.fps)?;
        let (stream, rx) = self.depth.start_streaming(sensor_mode, config.queue_depth)?;
        Ok(RawDepthStream::new(self, config.mode, blob, stream, rx))
    }

    /// Start streaming decoded depth + IR, using the pure-Rust depth engine.
    pub fn start_depth(&self, config: DepthConfig) -> Result<DepthStream<'_>> {
        self.start_depth_with(config, crate::depth::DepthOptions::default())
    }

    pub fn start_depth_with(
        &self,
        config: DepthConfig,
        options: crate::depth::DepthOptions,
    ) -> Result<DepthStream<'_>> {
        DepthStream::new(self.start_depth_raw(config)?, options)
    }

    /// Start the IMU (~1.6 kHz accel+gyro pairs).
    ///
    /// libk4a refuses this unless a camera is running, because starting the color
    /// camera resets the IMU clock. Here it is allowed; timestamps may jump back
    /// toward zero if the color camera is started later.
    pub fn start_imu(&self) -> Result<ImuStream<'_>> {
        let color = self.color.as_ref().ok_or(Error::NoColorDevice)?;
        let (stream, rx) = color.start_imu(64)?;
        Ok(ImuStream::new(color, stream, rx))
    }
}
