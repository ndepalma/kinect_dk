//! Pure, I/O-free description of the Azure Kinect DK USB protocol.
//!
//! Everything here is ported from the MIT-licensed Azure Kinect Sensor SDK
//! (`src/usbcommand`, `src/depth_mcu`, `src/color_mcu`, `src/imu`). Keeping it
//! free of USB dependencies means every byte layout is unit-testable without hardware.

#![forbid(unsafe_code)]

pub mod color;
pub mod depth;
pub mod firmware;
pub mod ids;
pub mod imu;
pub mod packet;

mod bytes;

pub use depth::{DepthMode, Fps};
pub use firmware::FirmwareVersions;
pub use imu::{ImuPayload, ImuSample};

/// Errors produced while encoding or decoding protocol structures.
#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum ProtoError {
    #[error("buffer too short: need {need} bytes, got {got}")]
    Short { need: usize, got: usize },
    #[error("command data too long: {0} bytes (max {max})", max = packet::MAX_CMD_DATA)]
    CmdDataTooLong(usize),
    #[error("bad response packet type {0:#010x}")]
    BadResponseType(u32),
    #[error("response transaction id {got:#x} does not match request {expected:#x}")]
    TransactionMismatch { expected: u32, got: u32 },
    #[error("{0}")]
    Invalid(&'static str),
}

/// Device timestamps (depth, color, IMU) tick at 90 kHz.
pub const TICK_HZ: u64 = 90_000;

/// `K4A_90K_HZ_TICK_TO_USEC` from libk4a `common.h`.
pub const fn ticks_to_usec(ticks: u64) -> u64 {
    ticks * 100 / 9
}

/// `K4A_USEC_TO_90K_HZ_TICK` from libk4a `common.h`.
pub const fn usec_to_ticks(usec: i64) -> i64 {
    usec * 9 / 100
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tick_conversion_round_trips_whole_ticks() {
        assert_eq!(ticks_to_usec(90_000), 1_000_000);
        assert_eq!(usec_to_ticks(1_000_000), 90_000);
        assert_eq!(ticks_to_usec(9), 100);
    }
}
