//! Typed wrappers for the two microcontrollers (libk4a `depth_mcu.c`, `color_mcu.c`).

use crate::proto::color::{self, JackState, SyncConfig};
use crate::proto::depth::{self, Fps, SensorMode, cmd, nv_tag};
use crate::proto::ids::{CommandInterface, DEPTH_INTERFACE, IMU_INTERFACE};
use crate::proto::{FirmwareVersions, imu};
use crate::usb::stream::{BulkStream, StreamEvent, pool_bytes};
use crate::usb::{CommandChannel, Result, UsbError};
use nusb::transfer::{Bulk, In};
use nusb::{Device, Endpoint, Interface, MaybeFuture};
use std::sync::Mutex;
use std::sync::mpsc::Receiver;
use std::time::Duration;

/// libk4a reads the JSON with a 10 KB buffer and grows on overflow.
const CALIBRATION_JSON_INITIAL: usize = 10 * 1024;

struct Mcu {
    _interface: Interface,
    cmd: CommandChannel,
    stream_ep: Mutex<Option<Endpoint<Bulk, In>>>,
}

impl Mcu {
    fn open(dev: &Device, ci: CommandInterface) -> Result<Self> {
        // Over a USB 2 link the firmware enumerates a different, UVC-only layout
        // (no vendor command interface at `ci.interface`; the OS camera driver
        // owns interfaces 0/1), so claiming would fail with a confusing "busy".
        if let Some(speed) = dev.speed()
            && speed < nusb::Speed::Super
        {
            return Err(UsbError::NotSuperSpeed(speed));
        }
        // Claims only this vendor-specific interface, so it can coexist with the
        // OS's UVC/audio drivers on the other interfaces (including on macOS).
        let interface = dev.detach_and_claim_interface(ci.interface).wait()?;
        let cmd = CommandChannel::open(&interface, ci)?;
        let stream_ep = interface.endpoint::<Bulk, In>(ci.stream_in)?;
        Ok(Self { _interface: interface, cmd, stream_ep: Mutex::new(Some(stream_ep)) })
    }

    fn start_stream(&self, transfer_size: usize, channel_depth: usize) -> Result<(BulkStream, Receiver<StreamEvent>)> {
        let ep = self.stream_ep.lock().unwrap().take().ok_or_else(|| UsbError::Other("already streaming".into()))?;
        Ok(BulkStream::start(ep, transfer_size, pool_bytes(), channel_depth))
    }

    fn return_stream(&self, s: BulkStream) {
        if let Some(ep) = s.stop() {
            *self.stream_ep.lock().unwrap() = Some(ep);
        }
    }
}

/// The depth processor (PID 0x097C).
pub struct DepthMcu {
    mcu: Mcu,
}

impl DepthMcu {
    pub fn open(dev: &Device) -> Result<Self> {
        Ok(Self { mcu: Mcu::open(dev, DEPTH_INTERFACE)? })
    }

    pub fn command_channel(&self) -> &CommandChannel {
        &self.mcu.cmd
    }

    pub fn serial_number(&self) -> Result<String> {
        let b = self.mcu.cmd.read(cmd::DEPTH_READ_PRODUCT_SN, &[], 255)?;
        Ok(depth::parse_serial(&b)?)
    }

    pub fn firmware_versions(&self) -> Result<FirmwareVersions> {
        let b = self.mcu.cmd.read(cmd::COMPONENT_VERSION_GET, &[], FirmwareVersions::WIRE_LEN)?;
        Ok(FirmwareVersions::parse(&b)?)
    }

    /// `depthmcu_wait_is_ready`: poll the version command (20 × 500 ms) until the MCU answers.
    pub fn wait_ready(&self) -> Result<FirmwareVersions> {
        let mut last = None;
        for _ in 0..20 {
            match self.firmware_versions() {
                Ok(v) => return Ok(v),
                Err(e) => {
                    log::debug!("depth MCU not ready: {e}");
                    last = Some(e);
                    std::thread::sleep(Duration::from_millis(500));
                }
            }
        }
        Err(last.expect("at least one attempt"))
    }

    /// Factory calibration JSON (intrinsics, extrinsics, IMU). Includes trailing NULs as sent.
    pub fn calibration_json(&self) -> Result<Vec<u8>> {
        let mut size = CALIBRATION_JSON_INITIAL;
        for _ in 0..6 {
            let b = self.mcu.cmd.read(cmd::DEPTH_READ_CALIBRATION_DATA, &[], size)?;
            if b.len() < size {
                return Ok(b);
            }
            size *= 2;
        }
        Err(UsbError::Other("calibration JSON larger than expected".into()))
    }

    /// The depth-engine calibration blob (NV tag 2). Upstream reads it only after
    /// [`set_mode`](Self::set_mode) because "device power must be on".
    pub fn calibration_blob(&self) -> Result<Vec<u8>> {
        let b = self.read_nv(nv_tag::IR_SENSOR_CALIBRATION, depth::CALIBRATION_BLOB_MAX)?;
        if b.len() < 4 {
            return Err(UsbError::Other(format!("calibration blob too short ({} bytes)", b.len())));
        }
        Ok(b)
    }

    pub fn read_nv(&self, tag: u32, max_len: usize) -> Result<Vec<u8>> {
        self.mcu.cmd.read(cmd::NV_DATA_GET, &tag.to_le_bytes(), max_len)
    }

    pub fn set_mode(&self, mode: SensorMode) -> Result<()> {
        self.mcu.cmd.write(cmd::DEPTH_MODE_SET, &(mode as u32).to_le_bytes(), &[])
    }

    pub fn set_fps(&self, fps: Fps) -> Result<()> {
        self.mcu.cmd.write(cmd::DEPTH_FPS_SET, &fps.as_u32().to_le_bytes(), &[])
    }

    /// Send `DEPTH_START` + `DEPTH_STREAM_START`, then start the bulk stream.
    /// Each [`StreamEvent::Data`] is one raw capture; callers should check its
    /// length against [`SensorMode::raw_size`] as libk4a does.
    pub fn start_streaming(
        &self,
        mode: SensorMode,
        channel_depth: usize,
    ) -> Result<(BulkStream, Receiver<StreamEvent>)> {
        self.mcu.cmd.write(cmd::DEPTH_START, &[], &[])?;
        self.mcu.cmd.write(cmd::DEPTH_STREAM_START, &[], &[])?;
        self.mcu.start_stream(mode.payload_size(), channel_depth)
    }

    /// Stop the bulk stream (if given) then `DEPTH_STREAM_STOP` + `DEPTH_STOP`.
    /// With `quiet`, command failures are ignored (used to clean up after a crash).
    pub fn stop_streaming(&self, stream: Option<BulkStream>, quiet: bool) -> Result<()> {
        if let Some(s) = stream {
            self.mcu.return_stream(s);
        }
        for c in [cmd::DEPTH_STREAM_STOP, cmd::DEPTH_STOP] {
            match self.mcu.cmd.write(c, &[], &[]) {
                Err(e) if !quiet => return Err(e),
                _ => {}
            }
        }
        Ok(())
    }

    pub fn reset(&self) -> Result<()> {
        self.mcu.cmd.write(cmd::RESET, &[], &[])
    }
}

/// The color camera / IMU processor's vendor interface (PID 0x097D, interface 2).
pub struct ColorMcu {
    mcu: Mcu,
}

impl ColorMcu {
    pub fn open(dev: &Device) -> Result<Self> {
        Ok(Self { mcu: Mcu::open(dev, IMU_INTERFACE)? })
    }

    pub fn command_channel(&self) -> &CommandChannel {
        &self.mcu.cmd
    }

    pub fn set_sync_config(&self, cfg: &SyncConfig) -> Result<()> {
        self.mcu.cmd.write(color::cmd::SET_SYS_CFG, &cfg.encode(), &[])
    }

    pub fn jack_state(&self) -> Result<JackState> {
        let b = self.mcu.cmd.read(color::cmd::GET_JACK_STATE, &[], 1)?;
        b.first().map(|&s| JackState::from(s)).ok_or_else(|| UsbError::Other("empty jack state".into()))
    }

    /// Start IMU streaming. Each [`StreamEvent::Data`] parses with [`imu::ImuPayload::parse`].
    pub fn start_imu(&self, channel_depth: usize) -> Result<(BulkStream, Receiver<StreamEvent>)> {
        self.mcu.cmd.write(color::cmd::IMU_STREAM_START, &[], &[])?;
        self.mcu.start_stream(imu::MAX_PAYLOAD_SIZE.div_ceil(1024) * 1024, channel_depth)
    }

    pub fn stop_imu(&self, stream: Option<BulkStream>) -> Result<()> {
        if let Some(s) = stream {
            self.mcu.return_stream(s);
        }
        self.mcu.cmd.write(color::cmd::IMU_STREAM_STOP, &[], &[])
    }

    pub fn reset(&self) -> Result<()> {
        self.mcu.cmd.write(color::cmd::RESET, &[], &[])
    }
}
