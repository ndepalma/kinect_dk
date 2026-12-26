//! Raw FFI to libk4a's vendored CPU transformation code, plus a thin safe wrapper.
//! Test-only; see `third_party/Azure-Kinect-Sensor-SDK/README.md`.
//!
//! The struct layouts mirror `k4a/k4atypes.h`; `csrc/shim.c` pins the enum values
//! and [`layout_matches`] checks the calibration struct size against the C compiler.

#![allow(non_camel_case_types)]

use std::os::raw::{c_int, c_uint, c_void};

pub const K4A_RESULT_SUCCEEDED: c_int = 0;

/// `k4a_calibration_type_t`.
pub const CAL_DEPTH: c_int = 0;
pub const CAL_COLOR: c_int = 1;

/// `k4a_calibration_model_type_t`.
pub const LENS_RATIONAL_6KT: c_int = 3;
pub const LENS_BROWN_CONRADY: c_int = 4;

/// `k4a_image_format_t`.
pub const FORMAT_BGRA32: c_int = 3;
pub const FORMAT_DEPTH16: c_int = 4;
pub const FORMAT_CUSTOM8: c_int = 6;
pub const FORMAT_CUSTOM16: c_int = 7;

/// `k4a_transformation_interpolation_type_t`.
pub const INTERP_NEAREST: c_int = 0;
pub const INTERP_LINEAR: c_int = 1;

#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct k4a_calibration_extrinsics_t {
    pub rotation: [f32; 9],
    pub translation: [f32; 3],
}

#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct k4a_calibration_intrinsics_t {
    pub model_type: c_int,
    pub parameter_count: c_uint,
    /// `cx cy fx fy k1..k6 codx cody p2 p1 metric_radius`.
    pub parameters: [f32; 15],
}

#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct k4a_calibration_camera_t {
    pub extrinsics: k4a_calibration_extrinsics_t,
    pub intrinsics: k4a_calibration_intrinsics_t,
    pub resolution_width: c_int,
    pub resolution_height: c_int,
    pub metric_radius: f32,
}

#[repr(C)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct k4a_calibration_t {
    pub depth_camera_calibration: k4a_calibration_camera_t,
    pub color_camera_calibration: k4a_calibration_camera_t,
    pub extrinsics: [[k4a_calibration_extrinsics_t; 4]; 4],
    pub depth_mode: c_int,
    pub color_resolution: c_int,
}

#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct k4a_transformation_image_descriptor_t {
    pub width_pixels: c_int,
    pub height_pixels: c_int,
    pub stride_bytes: c_int,
    pub format: c_int,
}

pub type k4a_transformation_t = *mut c_void;

unsafe extern "C" {
    pub fn transformation_get_mode_specific_calibration(
        depth_camera_calibration: *const k4a_calibration_camera_t,
        color_camera_calibration: *const k4a_calibration_camera_t,
        gyro_extrinsics: *const k4a_calibration_extrinsics_t,
        accel_extrinsics: *const k4a_calibration_extrinsics_t,
        depth_mode: c_int,
        color_resolution: c_int,
        calibration: *mut k4a_calibration_t,
    ) -> c_int;

    pub fn transformation_3d_to_3d(
        calibration: *const k4a_calibration_t,
        source_point3d: *const f32,
        source_camera: c_int,
        target_camera: c_int,
        target_point3d: *mut f32,
    ) -> c_int;

    pub fn transformation_2d_to_3d(
        calibration: *const k4a_calibration_t,
        source_point2d: *const f32,
        source_depth: f32,
        source_camera: c_int,
        target_camera: c_int,
        target_point3d: *mut f32,
        valid: *mut c_int,
    ) -> c_int;

    pub fn transformation_3d_to_2d(
        calibration: *const k4a_calibration_t,
        source_point3d: *const f32,
        source_camera: c_int,
        target_camera: c_int,
        target_point2d: *mut f32,
        valid: *mut c_int,
    ) -> c_int;

    pub fn transformation_2d_to_2d(
        calibration: *const k4a_calibration_t,
        source_point2d: *const f32,
        source_depth: f32,
        source_camera: c_int,
        target_camera: c_int,
        target_point2d: *mut f32,
        valid: *mut c_int,
    ) -> c_int;

    pub fn transformation_create(calibration: *const k4a_calibration_t, gpu_optimization: bool)
    -> k4a_transformation_t;

    pub fn transformation_destroy(transformation_handle: k4a_transformation_t);

    pub fn transformation_depth_image_to_color_camera_custom(
        transformation_handle: k4a_transformation_t,
        depth_image_data: *const u8,
        depth_image_descriptor: *const k4a_transformation_image_descriptor_t,
        custom_image_data: *const u8,
        custom_image_descriptor: *const k4a_transformation_image_descriptor_t,
        transformed_depth_image_data: *mut u8,
        transformed_depth_image_descriptor: *mut k4a_transformation_image_descriptor_t,
        transformed_custom_image_data: *mut u8,
        transformed_custom_image_descriptor: *mut k4a_transformation_image_descriptor_t,
        interpolation_type: c_int,
        invalid_custom_value: u32,
    ) -> c_int;

    pub fn transformation_color_image_to_depth_camera(
        transformation_handle: k4a_transformation_t,
        depth_image_data: *const u8,
        depth_image_descriptor: *const k4a_transformation_image_descriptor_t,
        color_image_data: *const u8,
        color_image_descriptor: *const k4a_transformation_image_descriptor_t,
        transformed_color_image_data: *mut u8,
        transformed_color_image_descriptor: *mut k4a_transformation_image_descriptor_t,
    ) -> c_int;

    fn k4a_ref_sizeof_calibration() -> usize;
    fn k4a_ref_offsetof_depth_mode() -> usize;
}

/// True if the Rust mirror of `k4a_calibration_t` has the C compiler's layout.
pub fn layout_matches() -> bool {
    // SAFETY: plain functions returning compile-time constants.
    let (size, offset) = unsafe { (k4a_ref_sizeof_calibration(), k4a_ref_offsetof_depth_mode()) };
    size == std::mem::size_of::<k4a_calibration_t>() && offset == std::mem::offset_of!(k4a_calibration_t, depth_mode)
}

fn desc(width: c_int, height: c_int, bytes_per_pixel: c_int, format: c_int) -> k4a_transformation_image_descriptor_t {
    k4a_transformation_image_descriptor_t {
        width_pixels: width,
        height_pixels: height,
        stride_bytes: width * bytes_per_pixel,
        format,
    }
}

/// Mode-specific calibration (`k4a_calibration_get_from_raw` minus the JSON parsing).
/// `depth_mode` / `color_resolution` use libk4a's enum values (1-based; 0 = off).
pub fn mode_specific_calibration(
    depth: &k4a_calibration_camera_t,
    color: &k4a_calibration_camera_t,
    depth_mode: c_int,
    color_resolution: c_int,
) -> Option<k4a_calibration_t> {
    let mut out = k4a_calibration_t::default();
    let imu = k4a_calibration_extrinsics_t::default();
    // SAFETY: all pointers are to live, correctly laid-out values (see `layout_matches`).
    let r = unsafe {
        transformation_get_mode_specific_calibration(depth, color, &imu, &imu, depth_mode, color_resolution, &mut out)
    };
    (r == K4A_RESULT_SUCCEEDED).then_some(out)
}

/// `k4a_transformation_t` on the CPU path (no GPU transform engine).
pub struct RefTransformation {
    handle: k4a_transformation_t,
    depth: (c_int, c_int),
    color: (c_int, c_int),
}

impl RefTransformation {
    pub fn new(calibration: &k4a_calibration_t) -> Option<Self> {
        // SAFETY: `transformation_create` copies the calibration; NULL on failure.
        let handle = unsafe { transformation_create(calibration, false) };
        let d = &calibration.depth_camera_calibration;
        let c = &calibration.color_camera_calibration;
        (!handle.is_null()).then_some(Self {
            handle,
            depth: (d.resolution_width, d.resolution_height),
            color: (c.resolution_width, c.resolution_height),
        })
    }

    /// `k4a_transformation_color_image_to_depth_camera`: BGRA in the depth geometry.
    pub fn color_image_to_depth_camera(&self, depth: &[u16], bgra: &[u8]) -> Option<Vec<u8>> {
        let (dw, dh) = self.depth;
        let (cw, ch) = self.color;
        assert_eq!(depth.len(), (dw * dh) as usize);
        assert_eq!(bgra.len(), (cw * ch * 4) as usize);
        let mut out = vec![0u8; (dw * dh * 4) as usize];
        let mut out_desc = desc(dw, dh, 4, FORMAT_BGRA32);
        // SAFETY: buffers match their descriptors, which libk4a validates before use.
        let r = unsafe {
            transformation_color_image_to_depth_camera(
                self.handle,
                depth.as_ptr().cast(),
                &desc(dw, dh, 2, FORMAT_DEPTH16),
                bgra.as_ptr(),
                &desc(cw, ch, 4, FORMAT_BGRA32),
                out.as_mut_ptr(),
                &mut out_desc,
            )
        };
        (r == K4A_RESULT_SUCCEEDED).then_some(out)
    }

    /// `k4a_transformation_depth_image_to_color_camera`: depth in the color geometry.
    pub fn depth_image_to_color_camera(&self, depth: &[u16]) -> Option<Vec<u16>> {
        let (dw, dh) = self.depth;
        let (cw, ch) = self.color;
        assert_eq!(depth.len(), (dw * dh) as usize);
        let mut out = vec![0u16; (cw * ch) as usize];
        let mut out_desc = desc(cw, ch, 2, FORMAT_DEPTH16);
        // Custom image "off": libk4a passes a zeroed descriptor and NULL data.
        let none = k4a_transformation_image_descriptor_t::default();
        let mut none_out = none;
        // SAFETY: as above; NULL custom data is the documented "no custom image" case.
        let r = unsafe {
            transformation_depth_image_to_color_camera_custom(
                self.handle,
                depth.as_ptr().cast(),
                &desc(dw, dh, 2, FORMAT_DEPTH16),
                std::ptr::null(),
                &none,
                out.as_mut_ptr().cast(),
                &mut out_desc,
                std::ptr::null_mut(),
                &mut none_out,
                INTERP_LINEAR,
                0,
            )
        };
        (r == K4A_RESULT_SUCCEEDED).then_some(out)
    }

    /// `k4a_transformation_depth_image_to_color_camera_custom` with a 16-bit custom
    /// image (e.g. IR). Returns (depth, custom), both in the color geometry.
    pub fn depth_image_to_color_camera_custom16(
        &self,
        depth: &[u16],
        custom: &[u16],
        interpolation: c_int,
        invalid: u16,
    ) -> Option<(Vec<u16>, Vec<u16>)> {
        let (dw, dh) = self.depth;
        let (cw, ch) = self.color;
        assert_eq!(depth.len(), (dw * dh) as usize);
        assert_eq!(custom.len(), depth.len());
        let mut out = vec![0u16; (cw * ch) as usize];
        let mut out_custom = vec![0u16; (cw * ch) as usize];
        let mut out_desc = desc(cw, ch, 2, FORMAT_DEPTH16);
        let mut out_custom_desc = desc(cw, ch, 2, FORMAT_CUSTOM16);
        // SAFETY: as above.
        let r = unsafe {
            transformation_depth_image_to_color_camera_custom(
                self.handle,
                depth.as_ptr().cast(),
                &desc(dw, dh, 2, FORMAT_DEPTH16),
                custom.as_ptr().cast(),
                &desc(dw, dh, 2, FORMAT_CUSTOM16),
                out.as_mut_ptr().cast(),
                &mut out_desc,
                out_custom.as_mut_ptr().cast(),
                &mut out_custom_desc,
                interpolation,
                u32::from(invalid),
            )
        };
        (r == K4A_RESULT_SUCCEEDED).then_some((out, out_custom))
    }
}

impl RefTransformation {
    /// As [`RefTransformation::depth_image_to_color_camera_custom16`] with an 8-bit custom image.
    pub fn depth_image_to_color_camera_custom8(
        &self,
        depth: &[u16],
        custom: &[u8],
        interpolation: c_int,
        invalid: u8,
    ) -> Option<(Vec<u16>, Vec<u8>)> {
        let (dw, dh) = self.depth;
        let (cw, ch) = self.color;
        assert_eq!(depth.len(), (dw * dh) as usize);
        assert_eq!(custom.len(), depth.len());
        let mut out = vec![0u16; (cw * ch) as usize];
        let mut out_custom = vec![0u8; (cw * ch) as usize];
        let mut out_desc = desc(cw, ch, 2, FORMAT_DEPTH16);
        let mut out_custom_desc = desc(cw, ch, 1, FORMAT_CUSTOM8);
        // SAFETY: buffers match their descriptors, which libk4a validates before use.
        let r = unsafe {
            transformation_depth_image_to_color_camera_custom(
                self.handle,
                depth.as_ptr().cast(),
                &desc(dw, dh, 2, FORMAT_DEPTH16),
                custom.as_ptr(),
                &desc(dw, dh, 1, FORMAT_CUSTOM8),
                out.as_mut_ptr().cast(),
                &mut out_desc,
                out_custom.as_mut_ptr(),
                &mut out_custom_desc,
                interpolation,
                u32::from(invalid),
            )
        };
        (r == K4A_RESULT_SUCCEEDED).then_some((out, out_custom))
    }
}

impl Drop for RefTransformation {
    fn drop(&mut self) {
        // SAFETY: handle came from `transformation_create` and is destroyed once.
        unsafe { transformation_destroy(self.handle) }
    }
}
