//! Command / response framing shared by the depth and color MCUs
//! (libk4a `usbcommand.c`, `usb_cmd_io`).
//!
//! A transaction has three bulk phases:
//! 1. host → `cmd_out`: [`CommandHeader`] (20 bytes) followed by up to 128 bytes of command data
//! 2. optional data phase: host → `cmd_out` (write) *or* `cmd_in` → host (read), `payload_size` bytes
//! 3. `cmd_in` → host: 16-byte [`Response`] carrying the echoed transaction id and a status code

use crate::proto::{ProtoError, bytes::Reader};

pub const PACKET_TYPE_COMMAND: u32 = 0x0602_2009;
pub const PACKET_TYPE_RESPONSE: u32 = 0x0A6F_E000;
pub const HEADER_LEN: usize = 20;
pub const RESPONSE_LEN: usize = 16;
pub const MAX_CMD_DATA: usize = 128;
/// `CMD_STATUS_PASS`.
pub const STATUS_PASS: u32 = 0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CommandHeader {
    pub transaction_id: u32,
    /// Size of the data phase (read or write) that follows; 0 if none.
    pub payload_size: u32,
    pub command: u32,
}

/// Encode header + command data into the phase-1 packet.
pub fn encode_command(header: CommandHeader, cmd_data: &[u8]) -> Result<Vec<u8>, ProtoError> {
    if cmd_data.len() > MAX_CMD_DATA {
        return Err(ProtoError::CmdDataTooLong(cmd_data.len()));
    }
    let mut out = Vec::with_capacity(HEADER_LEN + cmd_data.len());
    out.extend_from_slice(&PACKET_TYPE_COMMAND.to_le_bytes());
    out.extend_from_slice(&header.transaction_id.to_le_bytes());
    out.extend_from_slice(&header.payload_size.to_le_bytes());
    out.extend_from_slice(&header.command.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes()); // reserved, must be zero
    out.extend_from_slice(cmd_data);
    Ok(out)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Response {
    pub transaction_id: u32,
    pub status: u32,
}

/// Decode and validate the phase-3 status packet.
pub fn decode_response(buf: &[u8], expected_transaction_id: u32) -> Result<Response, ProtoError> {
    if buf.len() != RESPONSE_LEN {
        return Err(ProtoError::Short { need: RESPONSE_LEN, got: buf.len() });
    }
    let mut r = Reader::new(buf);
    let packet_type = r.u32();
    let transaction_id = r.u32();
    let status = r.u32();
    if packet_type != PACKET_TYPE_RESPONSE {
        return Err(ProtoError::BadResponseType(packet_type));
    }
    if transaction_id != expected_transaction_id {
        return Err(ProtoError::TransactionMismatch { expected: expected_transaction_id, got: transaction_id });
    }
    Ok(Response { transaction_id, status })
}

/// Human-readable name for a depth-MCU status code (`device_command_response_t`).
pub fn status_name(status: u32) -> &'static str {
    match status {
        0x00 => "success",
        0x01 => "error",
        0x03 => "invalid parameter",
        0x07 => "command busy",
        0x08 => "not implemented",
        0x09 => "out of memory",
        0x0D => "bad tag",
        0x12 => "invalid payload size",
        0x63 => "failed",
        0x101 => "wrong command state",
        0x102 => "wrong device state",
        0x480..=0x487 => "ADC error",
        _ => "unknown",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_layout_matches_usb_command_header_t() {
        let pkt = encode_command(
            CommandHeader { transaction_id: 0x11223344, payload_size: 4, command: 0xE1 },
            &4u32.to_le_bytes(),
        )
        .unwrap();
        assert_eq!(pkt.len(), HEADER_LEN + 4);
        assert_eq!(&pkt[0..4], &[0x09, 0x20, 0x02, 0x06]); // packet_type LE
        assert_eq!(&pkt[4..8], &[0x44, 0x33, 0x22, 0x11]); // transaction id
        assert_eq!(&pkt[8..12], &[4, 0, 0, 0]); // payload size
        assert_eq!(&pkt[12..16], &[0xE1, 0, 0, 0]); // command
        assert_eq!(&pkt[16..20], &[0, 0, 0, 0]); // reserved
        assert_eq!(&pkt[20..24], &[4, 0, 0, 0]); // cmd data
    }

    #[test]
    fn rejects_oversized_cmd_data() {
        let hdr = CommandHeader { transaction_id: 0, payload_size: 0, command: 0 };
        assert_eq!(encode_command(hdr, &[0; 129]), Err(ProtoError::CmdDataTooLong(129)));
    }

    fn response(tid: u32, status: u32) -> Vec<u8> {
        [PACKET_TYPE_RESPONSE, tid, status, 0].iter().flat_map(|v| v.to_le_bytes()).collect()
    }

    #[test]
    fn decodes_and_validates_response() {
        assert_eq!(decode_response(&response(7, 0), 7), Ok(Response { transaction_id: 7, status: 0 }));
        assert_eq!(decode_response(&response(8, 0), 7), Err(ProtoError::TransactionMismatch { expected: 7, got: 8 }));
        let mut bad = response(7, 0);
        bad[3] = 0; // high byte of 0x0A6FE000 (the low byte is already zero)
        assert!(matches!(decode_response(&bad, 7), Err(ProtoError::BadResponseType(_))));
        assert!(matches!(decode_response(&bad[..10], 7), Err(ProtoError::Short { .. })));
    }
}
