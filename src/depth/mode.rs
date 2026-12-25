//! Per-mode wire geometry (port of `modes.c`).

use crate::proto::DepthMode;

/// Modulation frequencies in units of 10 kHz, by frequency index:
/// 198 MHz, 189 MHz, 54 MHz. Identical across the four ToF modes.
pub const MODULATION_FREQ_10KHZ: [u32; 3] = [19800, 18900, 5400];

pub const FRAME_FOOTER_BYTES: usize = 40;
pub const E12_PLANE_HEADER_BYTES: usize = 256;
pub const E8_PLANE_HEADER_BYTES: usize = 160;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WireFormat {
    /// Five 12-bit compact floats packed into every eight bytes.
    E12,
    /// One byte per sample, each a vertical DPCM residual (WFOV unbinned only).
    E8Dpcm,
}

impl WireFormat {
    pub const fn plane_header_bytes(self) -> usize {
        match self {
            WireFormat::E12 => E12_PLANE_HEADER_BYTES,
            WireFormat::E8Dpcm => E8_PLANE_HEADER_BYTES,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModeInfo {
    pub mode: DepthMode,
    /// The device's own (non-contiguous) index selecting per-mode calibration
    /// blocks; `None` for passive IR, which has none.
    pub calibration_mode: Option<u8>,
    pub raw_frame_bytes: usize,
    /// Output grid, after any host-side binning.
    pub width: u32,
    pub height: u32,
    /// Sample grid as it arrives on the wire.
    pub sensor_width: u32,
    pub sensor_height: u32,
    pub wire_format: WireFormat,
    /// 2 when the host sums 2×2 blocks after decode (NFOV binned), else 1.
    pub host_bin: u32,
    /// Scale between the calibration lens grid and this mode's output grid.
    pub grid_bin: u32,
    /// 9 for ToF modes (3 frequencies × 3 taps), 1 for passive IR.
    pub plane_count: u32,
}

impl ModeInfo {
    pub const fn of(mode: DepthMode) -> ModeInfo {
        use DepthMode::*;
        use WireFormat::*;
        let raw_frame_bytes = mode.sensor_mode().raw_size();
        let (calibration_mode, sw, sh, wire_format, host_bin, grid_bin, plane_count) = match mode {
            NfovBinned => (Some(1), 640, 576, E12, 2, 2, 9),
            NfovUnbinned => (Some(4), 640, 576, E12, 1, 1, 9),
            WfovBinned => (Some(7), 512, 512, E12, 1, 2, 9),
            WfovUnbinned => (Some(5), 1024, 1024, E8Dpcm, 1, 1, 9),
            PassiveIr => (None, 1024, 1024, E12, 1, 1, 1),
        };
        let (width, height) = mode.resolution();
        ModeInfo {
            mode,
            calibration_mode,
            raw_frame_bytes,
            width,
            height,
            sensor_width: sw,
            sensor_height: sh,
            wire_format,
            host_bin,
            grid_bin,
            plane_count,
        }
    }

    /// Bytes per plane including its header (payload split evenly across planes).
    pub const fn plane_bytes(&self) -> usize {
        (self.raw_frame_bytes - FRAME_FOOTER_BYTES) / self.plane_count as usize
    }

    pub const fn sensor_pixels(&self) -> usize {
        self.sensor_width as usize * self.sensor_height as usize
    }

    /// Index into the C reference's `kinect_depth_mode_t` (used by tests).
    pub const fn reference_index(&self) -> i32 {
        match self.mode {
            DepthMode::NfovBinned => 0,
            DepthMode::NfovUnbinned => 1,
            DepthMode::WfovBinned => 2,
            DepthMode::WfovUnbinned => 3,
            DepthMode::PassiveIr => 4,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The plane layout must reproduce libk4a's raw sizes exactly: this is the
    /// cross-check that the two independent sources agree on the wire format.
    #[test]
    fn plane_layout_reproduces_libk4a_raw_sizes() {
        for m in DepthMode::ALL {
            let i = ModeInfo::of(m);
            let samples = i.sensor_pixels();
            let body = match i.wire_format {
                WireFormat::E12 => samples.div_ceil(5) * 8,
                WireFormat::E8Dpcm => samples,
            };
            let plane = i.wire_format.plane_header_bytes() + body;
            assert_eq!(plane, i.plane_bytes(), "{m:?}");
            assert_eq!(plane * i.plane_count as usize + FRAME_FOOTER_BYTES, i.raw_frame_bytes, "{m:?}");
            assert_eq!(i.sensor_width / i.host_bin, i.width);
        }
    }
}
