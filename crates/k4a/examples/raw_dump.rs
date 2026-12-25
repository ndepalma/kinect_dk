//! Stream raw depth captures, report throughput, and optionally dump them to disk.
//!
//! ```text
//! cargo run --release --example raw_dump -- [mode] [fps] [frames] [out_dir]
//!   mode:   nfov2x2 | nfov | wfov2x2 | wfov | pir      (default nfov)
//!   fps:    5 | 15 | 30                                 (default 30; wfov max 15)
//!   frames: number of frames to capture                 (default 90)
//!   out_dir: if given, writes calibration_blob.bin, calibration.json, and frame_NNNNN.raw
//! ```
//! These dumps are the input for the depth-engine work (and for golden data on the Jetson).

use k4a::{DepthConfig, DepthMode, Device, Fps};
use std::path::PathBuf;
use std::sync::atomic::Ordering::Relaxed;
use std::time::{Duration, Instant};

fn parse_mode(s: &str) -> Option<DepthMode> {
    Some(match s {
        "nfov2x2" => DepthMode::NfovBinned,
        "nfov" => DepthMode::NfovUnbinned,
        "wfov2x2" => DepthMode::WfovBinned,
        "wfov" => DepthMode::WfovUnbinned,
        "pir" => DepthMode::PassiveIr,
        _ => return None,
    })
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mode = args.first().map_or(Some(DepthMode::NfovUnbinned), |s| parse_mode(s)).ok_or("bad mode")?;
    let fps = match args.get(1).map(String::as_str).unwrap_or("30") {
        "5" => Fps::F5,
        "15" => Fps::F15,
        "30" => Fps::F30,
        _ => return Err("fps must be 5, 15 or 30".into()),
    };
    let frames: u64 = args.get(2).map_or(Ok(90), |s| s.parse())?;
    let out = args.get(3).map(PathBuf::from);

    let dev = Device::open(0)?;
    println!("{} — {:?} @ {} fps, {} frames", dev.serial_number(), mode, fps.as_u32(), frames);

    let mut stream = dev.start_depth_raw(DepthConfig::new(mode, fps))?;
    println!("depth-engine calibration blob: {} bytes", stream.calibration_blob().len());
    if let Some(dir) = &out {
        std::fs::create_dir_all(dir)?;
        std::fs::write(dir.join("calibration_blob.bin"), stream.calibration_blob())?;
        std::fs::write(dir.join("calibration.json"), dev.calibration_json())?;
    }

    let start = Instant::now();
    let mut got = 0u64;
    let mut prev: Option<Instant> = None;
    let (mut min_dt, mut max_dt) = (f64::MAX, 0f64);
    while got < frames {
        let Some(f) = stream.next(Duration::from_secs(2))? else {
            println!("timeout after {got} frames");
            break;
        };
        if let Some(p) = prev {
            let dt = f.host_time.duration_since(p).as_secs_f64() * 1e3;
            min_dt = min_dt.min(dt);
            max_dt = max_dt.max(dt);
        }
        prev = Some(f.host_time);
        if got == 0 {
            let tail = &f.data[f.data.len().saturating_sub(48)..];
            println!("first frame {} bytes; last 48 bytes: {:02x?}", f.data.len(), tail);
        }
        if let Some(dir) = &out {
            std::fs::write(dir.join(format!("frame_{:05}.raw", f.index)), &f.data)?;
        }
        got += 1;
    }
    let el = start.elapsed().as_secs_f64();
    let st = stream.stats();
    println!(
        "{got} frames in {el:.2}s = {:.1} fps (inter-frame {min_dt:.1}–{max_dt:.1} ms); usb completed {} dropped {} errors {}; wrong-size {}",
        got as f64 / el,
        st.completed.load(Relaxed),
        st.dropped_backpressure.load(Relaxed),
        st.errors.load(Relaxed),
        stream.wrong_size_count()
    );
    stream.stop()?;
    Ok(())
}

fn main() {
    // Print errors with Display (main's `Result` would use Debug and hide the message).
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
