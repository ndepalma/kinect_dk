//! Load Microsoft's proprietary depth engine (`libdepthengine.so.2.0` /
//! `depthengine_2_0.dll`) through its plugin ABI (libk4a `k4aplugin.h`, plugin v2).
//!
//! This exists to produce **reference output** for validating the pure-Rust
//! `k4a::depth` engine on real captures. The library itself is not
//! redistributable; on Linux it ships in Microsoft's `libk4a1.4` package
//! (x86_64 and arm64; the arm64 build runs on Jetson). It needs an OpenGL 4.4
//! context, so a display (or Xvfb + Mesa) is required.

use k4a::calib::{CameraCalibration, DistortionModel};
use k4a::proto::DepthMode;
use std::ffi::c_void;
use std::path::Path;

#[derive(Debug, thiserror::Error)]
pub enum MsftError {
    #[error("could not load depth engine: {0}")]
    Load(#[from] libloading::Error),
    #[error("depth engine plugin version {0}.{1}.{2} is not supported (need 2.x)")]
    Version(u32, u32, u32),
    #[error("plugin registration failed")]
    Register,
    #[error("depth engine returned error code {0}")]
    Engine(i32),
}

pub type Result<T, E = MsftError> = std::result::Result<T, E>;

/// Library names libk4a's `deloader` tries.
pub const DEFAULT_LIBRARY: &str = if cfg!(windows) { "depthengine_2_0.dll" } else { "libdepthengine.so.2.0" };

#[repr(C)]
#[derive(Default)]
struct PluginVersion {
    major: u32,
    minor: u32,
    patch: u32,
}

type Ctx = c_void;
type CreateFn = unsafe extern "C" fn(
    ctx: *mut *mut Ctx,
    cal_size: usize,
    cal_block: *mut c_void,
    mode: i32,
    input_format: i32,
    camera_calibration: *mut c_void,
    callback: *mut c_void,
    callback_ctx: *mut c_void,
) -> i32;
type ProcessFn = unsafe extern "C" fn(
    ctx: *mut Ctx,
    input: *mut c_void,
    input_size: usize,
    output_type: i32,
    output: *mut c_void,
    output_size: usize,
    out_info: *mut OutputFrameInfo,
    in_info: *mut c_void,
) -> i32;
type SizeFn = unsafe extern "C" fn(ctx: *mut Ctx) -> usize;
type DestroyFn = unsafe extern "C" fn(ctx: *mut *mut Ctx);

/// `k4a_plugin_t`. Transform-engine entries are present but unused here.
#[repr(C)]
struct Plugin {
    version: PluginVersion,
    de_create: Option<CreateFn>,
    de_process: Option<ProcessFn>,
    de_output_size: Option<SizeFn>,
    de_destroy: Option<DestroyFn>,
    te_create: *mut c_void,
    te_process: *mut c_void,
    te_output_size: *mut c_void,
    te_destroy: *mut c_void,
}

/// `k4a_depth_engine_output_frame_info_t`.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct OutputFrameInfo {
    pub output_width: u16,
    pub output_height: u16,
    pub sensor_temp: f32,
    pub laser_temp: [f32; 2],
    pub center_of_exposure_in_ticks: u64,
    pub usb_sof_tick: u64,
}

/// `k4a_calibration_camera_t` (128 bytes): what libk4a passes as `camera_calibration`.
#[repr(C)]
struct CameraCalibrationC {
    rotation: [f32; 9],
    translation: [f32; 3],
    model_type: i32,
    parameter_count: u32,
    parameters: [f32; 15],
    resolution_width: i32,
    resolution_height: i32,
    metric_radius: f32,
}
const _: () = assert!(std::mem::size_of::<CameraCalibrationC>() == 128);

impl From<&CameraCalibration> for CameraCalibrationC {
    fn from(c: &CameraCalibration) -> Self {
        let p = &c.intrinsics;
        Self {
            rotation: c.extrinsics.rotation,
            translation: c.extrinsics.translation_mm,
            model_type: match c.model {
                DistortionModel::Theta => 1,
                DistortionModel::Polynomial3K => 2,
                DistortionModel::Rational6KT => 3,
                DistortionModel::BrownConrady => 4,
            },
            parameter_count: c.parameter_count as u32,
            parameters: [
                p.cx,
                p.cy,
                p.fx,
                p.fy,
                p.k1,
                p.k2,
                p.k3,
                p.k4,
                p.k5,
                p.k6,
                p.codx,
                p.cody,
                p.p2,
                p.p1,
                p.metric_radius,
            ],
            resolution_width: c.width as i32,
            resolution_height: c.height as i32,
            metric_radius: c.metric_radius,
        }
    }
}

// k4a_depth_engine_mode_t / input type / output type values.
fn engine_mode(m: DepthMode) -> i32 {
    match m {
        DepthMode::NfovBinned => 2,   // LT_SW_BINNING
        DepthMode::NfovUnbinned => 4, // LT_NATIVE
        DepthMode::WfovBinned => 7,   // QUARTER_MEGA_PIXEL
        DepthMode::WfovUnbinned => 5, // MEGA_PIXEL
        DepthMode::PassiveIr => 3,    // PCM
    }
}
fn input_format(m: DepthMode) -> i32 {
    if m == DepthMode::WfovUnbinned { 4 } else { 3 } // 8BIT_COMPRESSED : 12BIT_COMPRESSED
}
const OUTPUT_Z_DEPTH: i32 = 0;

/// The loaded library (keep alive while any [`MsftEngine`] exists).
pub struct MsftLibrary {
    _lib: libloading::Library,
    plugin: Plugin,
}

impl MsftLibrary {
    /// Load from `path`, or from the default name on the library search path.
    pub fn load(path: Option<&Path>) -> Result<Self> {
        // SAFETY: loading a native library runs its initialisers; this is the
        // vendor's library, loaded exactly as libk4a's deloader does.
        let lib = unsafe {
            match path {
                Some(p) => libloading::Library::new(p)?,
                None => libloading::Library::new(DEFAULT_LIBRARY)?,
            }
        };
        let mut plugin = Plugin {
            version: PluginVersion::default(),
            de_create: None,
            de_process: None,
            de_output_size: None,
            de_destroy: None,
            te_create: std::ptr::null_mut(),
            te_process: std::ptr::null_mut(),
            te_output_size: std::ptr::null_mut(),
            te_destroy: std::ptr::null_mut(),
        };
        // SAFETY: `k4a_register_plugin(k4a_plugin_t*) -> bool` per k4aplugin.h.
        let ok = unsafe {
            let register: libloading::Symbol<unsafe extern "C" fn(*mut Plugin) -> bool> =
                lib.get(b"k4a_register_plugin\0")?;
            register(&mut plugin)
        };
        if !ok || plugin.de_create.is_none() || plugin.de_process.is_none() {
            return Err(MsftError::Register);
        }
        let v = &plugin.version;
        if v.major != 2 {
            return Err(MsftError::Version(v.major, v.minor, v.patch));
        }
        Ok(Self { _lib: lib, plugin })
    }

    pub fn version(&self) -> (u32, u32, u32) {
        (self.plugin.version.major, self.plugin.version.minor, self.plugin.version.patch)
    }

    /// Create an engine for one mode. `camera` is the depth camera's factory
    /// calibration (libk4a passes it; `None` makes the engine fall back to the blob's own intrinsics).
    pub fn create(&self, blob: &[u8], mode: DepthMode, camera: Option<&CameraCalibration>) -> Result<MsftEngine<'_>> {
        let mut blob = blob.to_vec(); // the API takes a non-const pointer
        let mut cam = camera.map(CameraCalibrationC::from);
        let cam_ptr = cam.as_mut().map_or(std::ptr::null_mut(), |c| c as *mut _ as *mut c_void);
        let mut ctx = std::ptr::null_mut();
        // SAFETY: arguments match k4a_de_create_and_initialize_fn_t; no callback → synchronous mode.
        let rc = unsafe {
            (self.plugin.de_create.unwrap())(
                &mut ctx,
                blob.len(),
                blob.as_mut_ptr().cast(),
                engine_mode(mode),
                input_format(mode),
                cam_ptr,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            )
        };
        if rc != 0 {
            return Err(MsftError::Engine(rc));
        }
        // SAFETY: ctx was just created by the engine.
        let out_size = unsafe { (self.plugin.de_output_size.unwrap())(ctx) };
        Ok(MsftEngine { lib: self, ctx, mode, out_size })
    }
}

pub struct MsftEngine<'l> {
    lib: &'l MsftLibrary,
    ctx: *mut Ctx,
    mode: DepthMode,
    out_size: usize,
}

/// Output of one processed frame.
#[derive(Debug, Clone)]
pub struct MsftFrame {
    pub width: u32,
    pub height: u32,
    /// `None` for passive IR.
    pub depth_mm: Option<Vec<u16>>,
    pub ir: Vec<u16>,
    pub info: OutputFrameInfo,
}

impl MsftEngine<'_> {
    pub fn process(&mut self, raw: &[u8]) -> Result<MsftFrame> {
        let want = self.mode.sensor_mode().raw_size();
        let mut input = raw[..want.min(raw.len())].to_vec();
        let mut out = vec![0u16; self.out_size.div_ceil(2)];
        let mut info = OutputFrameInfo::default();
        // SAFETY: buffers sized as the engine reported; synchronous call.
        let rc = unsafe {
            (self.lib.plugin.de_process.unwrap())(
                self.ctx,
                input.as_mut_ptr().cast(),
                input.len(),
                OUTPUT_Z_DEPTH,
                out.as_mut_ptr().cast(),
                self.out_size,
                &mut info,
                std::ptr::null_mut(),
            )
        };
        if rc != 0 {
            return Err(MsftError::Engine(rc));
        }
        let (w, h) = (info.output_width as u32, info.output_height as u32);
        let n = (w * h) as usize;
        // Output layout (dewrapper.c): depth plane then IR plane; passive IR has only IR.
        let (depth_mm, ir) = if self.mode == DepthMode::PassiveIr {
            (None, out[..n].to_vec())
        } else {
            (Some(out[..n].to_vec()), out[n..2 * n].to_vec())
        };
        Ok(MsftFrame { width: w, height: h, depth_mm, ir, info })
    }
}

impl Drop for MsftEngine<'_> {
    fn drop(&mut self) {
        if let Some(d) = self.lib.plugin.de_destroy {
            // SAFETY: ctx came from de_create and is destroyed once.
            unsafe { d(&mut self.ctx) }
        }
    }
}
