//! Stream synchronized depth + color captures and report how they pair up.
//!
//! `cargo run --release --features color --example capture -- [mode] [resolution] [fps] [seconds] [--sync-only]`
//!
//! Modes: nfov2x2, nfov, wfov2x2, wfov, passive. Resolutions: 720p, 1080p,
//! 1440p, 1536p, 2160p, 3072p.

use k4a::{CaptureConfig, ColorResolution, DepthMode, Device, Fps};
use std::time::{Duration, Instant};

fn run() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pos: Vec<&str> = args.iter().map(String::as_str).filter(|a| !a.starts_with("--")).collect();
    let mode = match pos.first().copied().unwrap_or("nfov") {
        "nfov2x2" => DepthMode::NfovBinned,
        "nfov" => DepthMode::NfovUnbinned,
        "wfov2x2" => DepthMode::WfovBinned,
        "wfov" => DepthMode::WfovUnbinned,
        "passive" => DepthMode::PassiveIr,
        m => return Err(format!("unknown depth mode {m}").into()),
    };
    let res = match pos.get(1).copied().unwrap_or("720p") {
        "720p" => ColorResolution::R720p,
        "1080p" => ColorResolution::R1080p,
        "1440p" => ColorResolution::R1440p,
        "1536p" => ColorResolution::R1536p,
        "2160p" => ColorResolution::R2160p,
        "3072p" => ColorResolution::R3072p,
        r => return Err(format!("unknown resolution {r}").into()),
    };
    let fps = match pos.get(2).copied().unwrap_or("30") {
        "5" => Fps::F5,
        "15" => Fps::F15,
        "30" => Fps::F30,
        f => return Err(format!("unknown frame rate {f}").into()),
    };
    let seconds: f64 = pos.get(3).map_or(Ok(5.0), |s| s.parse())?;

    let mut config = CaptureConfig::new(Some(mode), Some(res), fps);
    config.synchronized_images_only = args.iter().any(|a| a == "--sync-only");
    let dev = Device::open(0)?;
    let mut stream = dev.start(config)?;
    println!(
        "{mode:?} + {res:?} at {} fps; pairing starts at a color offset of {:+.1} ms",
        fps.as_u32(),
        config.starting_color_offset_usec() as f64 / 1e3
    );

    let t0 = Instant::now();
    let mut last_report = t0;
    let mut waits = Vec::new();
    let mut gaps = Vec::new();
    while t0.elapsed().as_secs_f64() < seconds {
        let Some(cap) = stream.next(Duration::from_secs(1))? else {
            println!("no capture for 1 s");
            continue;
        };
        if let (Some(d), Some(c)) = (&cap.depth, &cap.color) {
            // How long the depth frame waited for its color partner, and the
            // color stamp relative to depth arrival.
            waits.push(d.host_time.elapsed().as_secs_f64() * 1e3);
            let gap = match c.host_time.checked_duration_since(d.host_time) {
                Some(g) => g.as_secs_f64(),
                None => -d.host_time.duration_since(c.host_time).as_secs_f64(),
            };
            gaps.push(gap * 1e3);
        }
        if last_report.elapsed() >= Duration::from_secs(1) {
            last_report = Instant::now();
            let s = stream.sync_stats();
            println!(
                "{:4.1} s: {} paired, {} depth only, {} color only, {} discarded; offset {:+.1} ms",
                t0.elapsed().as_secs_f64(),
                s.paired,
                s.depth_only,
                s.color_only,
                s.discarded,
                stream.color_offset_usec() as f64 / 1e3
            );
        }
    }
    let median = |v: &mut Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v.get(v.len() / 2).copied().unwrap_or(f64::NAN)
    };
    println!(
        "pairs: depth waited a median {:.1} ms for its color partner; color stamp − depth arrival median {:+.1} ms",
        median(&mut waits),
        median(&mut gaps)
    );
    println!(
        "dropped: {} color (consumer behind), {} depth (USB back-pressure)",
        stream.color_dropped(),
        stream.depth_usb_stats().map_or(0, |s| s.dropped_backpressure.load(std::sync::atomic::Ordering::Relaxed))
    );
    stream.stop()?;
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
