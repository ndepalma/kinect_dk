//! Offline: decode a `raw_dump` directory (calibration_blob.bin + frame_*.raw)
//! into 16-bit PGM depth/IR images. No device needed, so dumps captured on any
//! machine can be decoded and compared (e.g. against Microsoft's engine on a Jetson).
//!
//! `cargo run --release --example decode -- <dump_dir> <mode>`

use k4a::{DepthEngine, DepthMode, DepthOptions};
use std::path::Path;

fn write_pgm16(path: &Path, w: u32, h: u32, px: &[u16]) -> std::io::Result<()> {
    let mut buf = format!("P5\n{w} {h}\n65535\n").into_bytes();
    buf.extend(px.iter().flat_map(|v| v.to_be_bytes()));
    std::fs::write(path, buf)
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (Some(dir), Some(mode)) = (args.first(), args.get(1)) else {
        return Err("usage: decode <dump_dir> <nfov2x2|nfov|wfov2x2|wfov|pir>".into());
    };
    let mode = match mode.as_str() {
        "nfov2x2" => DepthMode::NfovBinned,
        "nfov" => DepthMode::NfovUnbinned,
        "wfov2x2" => DepthMode::WfovBinned,
        "wfov" => DepthMode::WfovUnbinned,
        "pir" => DepthMode::PassiveIr,
        m => return Err(format!("unknown mode {m}").into()),
    };
    let dir = Path::new(dir);
    let blob = std::fs::read(dir.join("calibration_blob.bin")).unwrap_or_default();
    let mut engine = DepthEngine::new(&blob, mode, DepthOptions::default())?;
    let (w, h) = (engine.mode_info().width, engine.mode_info().height);
    let n = engine.pixel_count();
    let tof = engine.mode_info().calibration_mode.is_some();

    let mut frames: Vec<_> = std::fs::read_dir(dir)?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|x| x == "raw"))
        .collect();
    frames.sort();
    for path in &frames {
        let raw = std::fs::read(path)?;
        let (mut depth, mut ir) = (vec![0u16; n], vec![0u16; n]);
        let t = std::time::Instant::now();
        let footer = engine.process(&raw, tof.then_some(&mut depth[..]), Some(&mut ir))?;
        let stem = path.file_stem().unwrap().to_string_lossy();
        if tof {
            write_pgm16(&dir.join(format!("{stem}_depth.pgm")), w, h, &depth)?;
        }
        write_pgm16(&dir.join(format!("{stem}_ir.pgm")), w, h, &ir)?;
        let valid = if tof { depth.iter().filter(|&&d| d > 0).count() * 100 / n } else { 100 };
        println!(
            "{stem}: {:?} decode, sensor {:.1}°C, centre {} mm, valid {valid}%",
            t.elapsed(),
            footer.sensor_temp_c,
            depth[(h / 2 * w + w / 2) as usize]
        );
    }
    Ok(())
}

fn main() {
    // Print errors with Display (main's `Result` would use Debug and hide the message).
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
