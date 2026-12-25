//! Stream decoded depth + IR with the pure-Rust engine.
//!
//! `cargo run --release --example depth -- [mode] [fps] [frames] [out_dir]`
//! (mode/fps as in `raw_dump`). With `out_dir`, the last frame is written as
//! 16-bit PGMs: `depth.pgm` (mm) and `ir.pgm`, viewable in most image tools.

use k4a::{DepthConfig, DepthMode, Device, Fps};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

fn write_pgm16(path: &Path, w: u32, h: u32, px: &[u16]) -> std::io::Result<()> {
    let mut buf = format!("P5\n{w} {h}\n65535\n").into_bytes();
    buf.extend(px.iter().flat_map(|v| v.to_be_bytes()));
    std::fs::write(path, buf)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mode = match args.first().map(String::as_str).unwrap_or("nfov") {
        "nfov2x2" => DepthMode::NfovBinned,
        "nfov" => DepthMode::NfovUnbinned,
        "wfov2x2" => DepthMode::WfovBinned,
        "wfov" => DepthMode::WfovUnbinned,
        "pir" => DepthMode::PassiveIr,
        m => return Err(format!("unknown mode {m}").into()),
    };
    let fps = match args.get(1).map(String::as_str).unwrap_or("30") {
        "5" => Fps::F5,
        "15" => Fps::F15,
        _ => Fps::F30,
    };
    let frames: u64 = args.get(2).map_or(Ok(60), |s| s.parse())?;
    let out = args.get(3).map(PathBuf::from);

    let dev = Device::open(0)?;
    let mut stream = dev.start_depth(DepthConfig::new(mode, fps))?;
    let start = Instant::now();
    let (mut got, mut decode_total) = (0u64, Duration::ZERO);
    let mut last = None;
    while got < frames {
        let Some(raw) = stream.raw_next(Duration::from_secs(2))? else {
            println!("timeout");
            break;
        };
        let t = Instant::now();
        let cap = stream.decode(&raw)?;
        decode_total += t.elapsed();
        got += 1;
        if got % 15 == 1 {
            let (w, h) = (cap.width as usize, cap.height as usize);
            let centre = cap.depth_mm.as_ref().map(|d| d[h / 2 * w + w / 2]);
            let valid = cap.depth_mm.as_ref().map(|d| d.iter().filter(|&&v| v > 0).count() * 100 / d.len());
            println!(
                "#{:<4} t_dev={:>10}µs sensor {:.1}°C  centre {:?} mm  valid {:?}%  ir[centre] {}",
                cap.index,
                cap.device_timestamp_usec,
                cap.sensor_temp_c,
                centre,
                valid,
                cap.ir[h / 2 * w + w / 2]
            );
        }
        last = Some(cap);
    }
    let el = start.elapsed().as_secs_f64();
    println!(
        "{got} frames in {el:.2}s = {:.1} fps delivered; decode {:.1} ms/frame avg; USB dropped (backpressure) {}",
        got as f64 / el,
        decode_total.as_secs_f64() * 1e3 / got.max(1) as f64,
        stream.raw().stats().dropped_backpressure.load(std::sync::atomic::Ordering::Relaxed)
    );
    if let (Some(dir), Some(cap)) = (out, last) {
        std::fs::create_dir_all(&dir)?;
        if let Some(d) = &cap.depth_mm {
            write_pgm16(&dir.join("depth.pgm"), cap.width, cap.height, d)?;
        }
        write_pgm16(&dir.join("ir.pgm"), cap.width, cap.height, &cap.ir)?;
        println!("wrote {}", dir.display());
    }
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
