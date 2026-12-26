//! Capture color frames and save the last one as a BMP.
//!
//! `cargo run --release --features color --example color -- [resolution] [fps] [frames] [out.bmp]`
//!
//! resolution: 720p (default), 1080p, 1440p, 1536p, 2160p, 3072p; fps: 5, 15, 30.

use k4a::{ColorConfig, ColorFrame, ColorResolution, Device, Fps};
use std::time::{Duration, Instant};

fn write_bmp(path: &str, f: &ColorFrame) -> std::io::Result<()> {
    let (w, h) = (f.width as usize, f.height as usize);
    let row = (w * 3).div_ceil(4) * 4;
    let size = 54 + row * h;
    let mut b = Vec::with_capacity(size);
    b.extend_from_slice(b"BM");
    b.extend_from_slice(&(size as u32).to_le_bytes());
    b.extend_from_slice(&[0; 4]);
    b.extend_from_slice(&54u32.to_le_bytes());
    b.extend_from_slice(&40u32.to_le_bytes());
    b.extend_from_slice(&(w as i32).to_le_bytes());
    b.extend_from_slice(&(h as i32).to_le_bytes());
    b.extend_from_slice(&1u16.to_le_bytes());
    b.extend_from_slice(&24u16.to_le_bytes());
    b.extend_from_slice(&[0; 24]);
    for y in (0..h).rev() {
        let start = b.len();
        for px in f.data[y * w * 4..(y + 1) * w * 4].chunks_exact(4) {
            b.extend_from_slice(&px[..3]); // BMP stores BGR, same order as BGRA
        }
        b.resize(start + row, 0);
    }
    std::fs::write(path, b)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let resolution = match args.first().map(String::as_str).unwrap_or("720p") {
        "720p" => ColorResolution::R720p,
        "1080p" => ColorResolution::R1080p,
        "1440p" => ColorResolution::R1440p,
        "1536p" => ColorResolution::R1536p,
        "2160p" => ColorResolution::R2160p,
        "3072p" => ColorResolution::R3072p,
        r => return Err(format!("unknown resolution {r}").into()),
    };
    let fps = match args.get(1).map(String::as_str) {
        None => resolution.max_fps(),
        Some("5") => Fps::F5,
        Some("15") => Fps::F15,
        Some("30") => Fps::F30,
        Some(f) => return Err(format!("unsupported fps {f}").into()),
    };
    let frames: u64 = args.get(2).map_or(Ok(60), |s| s.parse())?;
    let out = args.get(3);

    let dev = Device::open(0)?;
    let start = Instant::now();
    let mut stream = dev.start_color(ColorConfig::new(resolution, fps))?;
    println!("color camera started in {:.2} s", start.elapsed().as_secs_f64());

    let (mut got, mut first, mut last, mut delays) = (0u64, None, None, Vec::new());
    while got < frames {
        let Some(f) = stream.next(Duration::from_secs(3))? else {
            println!("timeout");
            break;
        };
        first.get_or_insert_with(Instant::now);
        delays.push(f.host_time.elapsed().as_secs_f64() * 1e3);
        got += 1;
        last = Some(f);
    }
    if let (Some(t0), Some(f)) = (first, &last) {
        delays.sort_by(f64::total_cmp);
        println!(
            "{got} frames {}x{}: {:.1} fps after the first; capture-to-delivery median {:.0} ms; dropped {}",
            f.width,
            f.height,
            (got - 1) as f64 / t0.elapsed().as_secs_f64(),
            delays[delays.len() / 2],
            stream.dropped()
        );
    }
    if let (Some(path), Some(f)) = (out, &last) {
        write_bmp(path, f)?;
        println!("wrote {path}");
    }
    stream.stop()?;
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
