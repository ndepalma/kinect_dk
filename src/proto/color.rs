//! Color/IMU MCU commands (libk4a `src/color_mcu`).
//!
//! The color camera itself streams over standard UVC; this MCU interface only
//! controls the IMU, the multi-device sync jacks and the privacy LED.

/// Color MCU opcodes (`colorcommands.h`). Note the high bit distinguishes them
/// from depth MCU opcodes.
pub mod cmd {
    pub const RESET: u32 = 0x8000_0000;
    pub const SET_SYS_CFG: u32 = 0x8000_0001;
    pub const GET_SYS_CFG: u32 = 0x8000_0002;
    pub const IMU_STREAM_START: u32 = 0x8000_0003;
    pub const IMU_STREAM_STOP: u32 = 0x8000_0004;
    pub const GET_JACK_STATE: u32 = 0x8000_0006;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum WiredSyncMode {
    #[default]
    Standalone = 0,
    Master = 1,
    Subordinate = 2,
}

/// `synchronization_config_t` (packed, 13 bytes), sent with [`cmd::SET_SYS_CFG`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SyncConfig {
    pub mode: WiredSyncMode,
    pub subordinate_delay_off_master_usec: u32,
    pub depth_delay_off_color_usec: i32,
    pub privacy_led: bool,
}

impl Default for SyncConfig {
    fn default() -> Self {
        Self {
            mode: WiredSyncMode::Standalone,
            subordinate_delay_off_master_usec: 0,
            depth_delay_off_color_usec: 0,
            privacy_led: true,
        }
    }
}

impl SyncConfig {
    pub const WIRE_LEN: usize = 13;

    pub fn encode(&self) -> [u8; Self::WIRE_LEN] {
        let mut out = [0u8; Self::WIRE_LEN];
        out[0..4].copy_from_slice(&(self.mode as u32).to_le_bytes());
        let sub = crate::proto::usec_to_ticks(self.subordinate_delay_off_master_usec as i64) as u32;
        out[4..8].copy_from_slice(&sub.to_le_bytes());
        let dep = crate::proto::usec_to_ticks(self.depth_delay_off_color_usec as i64) as i32;
        out[8..12].copy_from_slice(&dep.to_le_bytes());
        out[12] = self.privacy_led as u8;
        out
    }
}

/// Decoded [`cmd::GET_JACK_STATE`] byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JackState {
    pub sync_in_connected: bool,
    pub sync_out_connected: bool,
}

impl From<u8> for JackState {
    fn from(b: u8) -> Self {
        Self { sync_in_connected: b & 0x1 != 0, sync_out_connected: b & 0x2 != 0 }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sync_config_layout() {
        let c = SyncConfig {
            mode: WiredSyncMode::Subordinate,
            subordinate_delay_off_master_usec: 1000, // 90 ticks
            depth_delay_off_color_usec: -100,        // -9 ticks
            privacy_led: false,
        };
        let b = c.encode();
        assert_eq!(&b[0..4], &2u32.to_le_bytes());
        assert_eq!(&b[4..8], &90u32.to_le_bytes());
        assert_eq!(&b[8..12], &(-9i32).to_le_bytes());
        assert_eq!(b[12], 0);
    }
}
