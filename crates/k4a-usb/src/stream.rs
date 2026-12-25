//! Port of libk4a `usbstreaming.c`: keep N bulk IN transfers queued on a stream
//! endpoint and hand each completed transfer to a bounded channel.
//!
//! Each completed transfer is one unit of data from the device: a whole raw depth
//! capture (≈1.7–9.4 MB) or one IMU packet (≤252 bytes).

use nusb::Endpoint;
use nusb::transfer::{Buffer, Bulk, In, TransferError};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError, sync_channel};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// `USB_CMD_MAX_XFR_COUNT`.
pub const DEFAULT_IN_FLIGHT: usize = 8;

/// Bytes of bulk transfers allowed in flight at once (`USB_CMD_MAX_XFR_POOL`).
///
/// Linux usbfs limits *all* outstanding URB memory to `usbfs_memory_mb` (16 MB by
/// default), which is why libk4a uses 10 MB there. That means only one NFOV frame
/// in flight; raise `/sys/module/usbcore/parameters/usbfs_memory_mb` and set
/// `K4A_MAX_LIBUSB_POOL` (same variable as libk4a) to queue more.
pub fn pool_bytes() -> usize {
    if let Some(v) = std::env::var("K4A_MAX_LIBUSB_POOL").ok().and_then(|v| v.parse().ok()) {
        return v;
    }
    if cfg!(any(target_os = "linux", target_os = "android")) { 10_000_000 } else { 40_000_000 }
}

#[derive(Debug)]
pub enum StreamEvent {
    Data {
        bytes: Vec<u8>,
        /// Host time at which the transfer completed.
        host_time: Instant,
    },
    /// A transfer failed; streaming continues unless the device disconnected.
    Error(TransferError),
}

#[derive(Debug, Default)]
pub struct StreamStats {
    pub completed: AtomicU64,
    /// Data dropped because the consumer did not keep up (channel full).
    pub dropped_backpressure: AtomicU64,
    pub errors: AtomicU64,
}

/// Owns the streaming thread; dropping it stops the stream and returns the endpoint.
pub struct BulkStream {
    stop: Arc<AtomicBool>,
    stats: Arc<StreamStats>,
    thread: Option<JoinHandle<Endpoint<Bulk, In>>>,
}

impl BulkStream {
    /// Start streaming. `transfer_size` must be a multiple of the endpoint's
    /// max packet size. The number of in-flight transfers is
    /// `min(DEFAULT_IN_FLIGHT, pool_bytes / transfer_size)`, but at least 1.
    pub fn start(
        ep: Endpoint<Bulk, In>,
        transfer_size: usize,
        pool_bytes: usize,
        channel_depth: usize,
    ) -> (Self, Receiver<StreamEvent>) {
        let (tx, rx) = sync_channel(channel_depth.max(1));
        let stop = Arc::new(AtomicBool::new(false));
        let stats = Arc::new(StreamStats::default());
        let in_flight = (pool_bytes / transfer_size.max(1)).clamp(1, DEFAULT_IN_FLIGHT);
        let thread = {
            let (stop, stats) = (stop.clone(), stats.clone());
            std::thread::Builder::new()
                .name(format!("k4a-stream-{:02x}", ep.endpoint_address()))
                .spawn(move || run(ep, transfer_size, in_flight, tx, &stop, &stats))
                .expect("spawn stream thread")
        };
        (Self { stop, stats, thread: Some(thread) }, rx)
    }

    pub fn stats(&self) -> &StreamStats {
        &self.stats
    }

    /// Stop streaming and return the endpoint so it can be restarted later.
    pub fn stop(mut self) -> Option<Endpoint<Bulk, In>> {
        self.stop_inner()
    }

    fn stop_inner(&mut self) -> Option<Endpoint<Bulk, In>> {
        self.stop.store(true, Ordering::SeqCst);
        self.thread.take().and_then(|t| t.join().ok())
    }
}

impl Drop for BulkStream {
    fn drop(&mut self) {
        self.stop_inner();
    }
}

fn run(
    mut ep: Endpoint<Bulk, In>,
    transfer_size: usize,
    in_flight: usize,
    tx: SyncSender<StreamEvent>,
    stop: &AtomicBool,
    stats: &StreamStats,
) -> Endpoint<Bulk, In> {
    log::debug!("stream {:02x}: {in_flight} x {transfer_size} B in flight", ep.endpoint_address());
    for _ in 0..in_flight {
        let buf = ep.allocate(transfer_size);
        ep.submit(buf);
    }

    while !stop.load(Ordering::Relaxed) {
        let Some(c) = ep.wait_next_complete(Duration::from_millis(100)) else { continue };
        let mut buf: Buffer = c.buffer;
        match c.status {
            Ok(()) => {
                stats.completed.fetch_add(1, Ordering::Relaxed);
                let ev = StreamEvent::Data { bytes: buf[..c.actual_len].to_vec(), host_time: Instant::now() };
                match tx.try_send(ev) {
                    Ok(()) => {}
                    Err(TrySendError::Full(_)) => {
                        stats.dropped_backpressure.fetch_add(1, Ordering::Relaxed);
                    }
                    Err(TrySendError::Disconnected(_)) => break, // consumer went away
                }
            }
            Err(TransferError::Cancelled) => {}
            Err(e) => {
                stats.errors.fetch_add(1, Ordering::Relaxed);
                let fatal = matches!(e, TransferError::Disconnected);
                let _ = tx.try_send(StreamEvent::Error(e));
                if fatal {
                    break;
                }
                if matches!(e, TransferError::Stall) {
                    let _ = nusb::MaybeFuture::wait(ep.clear_halt());
                }
            }
        }
        buf.clear();
        ep.submit(buf);
    }

    ep.cancel_all();
    while ep.pending() > 0 {
        if ep.wait_next_complete(Duration::from_secs(1)).is_none() {
            log::warn!("stream {:02x}: transfer did not cancel", ep.endpoint_address());
            break;
        }
    }
    ep
}
