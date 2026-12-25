//! Port of libk4a `usb_cmd_io`: command → optional data phase → status.

use crate::proto::ids::CommandInterface;
use crate::proto::packet::{self, CommandHeader, STATUS_PASS};
use crate::usb::{Result, UsbError};
use nusb::transfer::{Buffer, Bulk, In, Out};
use nusb::{Endpoint, Interface};
use std::sync::Mutex;
use std::time::Duration;

/// `USB_CMD_MAX_WAIT_TIME`.
const TIMEOUT: Duration = Duration::from_millis(2000);

/// Command endpoints of one MCU. Transactions are serialized by an internal lock,
/// so a `CommandChannel` can be shared between threads.
pub struct CommandChannel {
    inner: Mutex<Inner>,
}

struct Inner {
    out: Endpoint<Bulk, Out>,
    inp: Endpoint<Bulk, In>,
    next_transaction_id: u32,
}

enum Data<'a> {
    None,
    Read(usize),
    Write(&'a [u8]),
}

impl CommandChannel {
    pub fn open(interface: &Interface, ci: CommandInterface) -> Result<Self> {
        Ok(Self {
            inner: Mutex::new(Inner {
                out: interface.endpoint::<Bulk, Out>(ci.cmd_out)?,
                inp: interface.endpoint::<Bulk, In>(ci.cmd_in)?,
                next_transaction_id: 0,
            }),
        })
    }

    /// Read up to `max_len` bytes; fails unless the device reports success.
    pub fn read(&self, command: u32, cmd_data: &[u8], max_len: usize) -> Result<Vec<u8>> {
        let (data, status) = self.read_with_status(command, cmd_data, max_len)?;
        check(command, status)?;
        Ok(data)
    }

    pub fn read_with_status(&self, command: u32, cmd_data: &[u8], max_len: usize) -> Result<(Vec<u8>, u32)> {
        self.io(command, cmd_data, Data::Read(max_len))
    }

    /// Send a command (with optional write payload); fails unless the device reports success.
    pub fn write(&self, command: u32, cmd_data: &[u8], payload: &[u8]) -> Result<()> {
        check(command, self.write_with_status(command, cmd_data, payload)?)
    }

    pub fn write_with_status(&self, command: u32, cmd_data: &[u8], payload: &[u8]) -> Result<u32> {
        let data = if payload.is_empty() { Data::None } else { Data::Write(payload) };
        Ok(self.io(command, cmd_data, data)?.1)
    }

    fn io(&self, command: u32, cmd_data: &[u8], data: Data<'_>) -> Result<(Vec<u8>, u32)> {
        let mut g = self.inner.lock().unwrap_or_else(|p| p.into_inner());
        let inner = &mut *g;
        let transaction_id = inner.next_transaction_id;
        inner.next_transaction_id = inner.next_transaction_id.wrapping_add(1);

        let payload_size = match data {
            Data::None => 0,
            Data::Read(n) => n,
            Data::Write(b) => b.len(),
        };
        let header = CommandHeader {
            transaction_id,
            payload_size: u32::try_from(payload_size).map_err(|_| UsbError::Other("payload too large".into()))?,
            command,
        };
        log::trace!("cmd {command:#010x} tid {transaction_id} payload {payload_size}");

        bulk_out(&mut inner.out, packet::encode_command(header, cmd_data)?)?;
        let rx = match data {
            Data::None => Vec::new(),
            Data::Write(b) => {
                bulk_out(&mut inner.out, b.to_vec())?;
                Vec::new()
            }
            Data::Read(n) => bulk_in(&mut inner.inp, n)?,
        };
        let status_pkt = bulk_in(&mut inner.inp, packet::RESPONSE_LEN)?;
        let resp = packet::decode_response(&status_pkt, transaction_id)?;
        Ok((rx, resp.status))
    }
}

fn check(command: u32, status: u32) -> Result<()> {
    if status == STATUS_PASS { Ok(()) } else { Err(UsbError::Status { command, status }) }
}

fn bulk_out(ep: &mut Endpoint<Bulk, Out>, data: Vec<u8>) -> Result<()> {
    let c = ep.transfer_blocking(data.into(), TIMEOUT);
    map_status(c.status)
}

/// IN transfers must request a multiple of the max packet size; the device ends
/// the transfer early with a short packet, so `max_len` is an upper bound.
fn bulk_in(ep: &mut Endpoint<Bulk, In>, max_len: usize) -> Result<Vec<u8>> {
    let mps = ep.max_packet_size();
    let req = max_len.max(1).div_ceil(mps) * mps;
    let c = ep.transfer_blocking(Buffer::new(req), TIMEOUT);
    map_status(c.status)?;
    let mut v = c.buffer.into_vec();
    v.truncate(max_len.min(c.actual_len));
    Ok(v)
}

fn map_status(s: std::result::Result<(), nusb::transfer::TransferError>) -> Result<()> {
    match s {
        Ok(()) => Ok(()),
        // transfer_blocking reports its own timeout as Cancelled.
        Err(nusb::transfer::TransferError::Cancelled) => Err(UsbError::Timeout),
        Err(e) => Err(e.into()),
    }
}
