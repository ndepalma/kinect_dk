//! Depth → coloured point cloud (binary PLY), from a `raw_dump` directory or live.
//!
//! ```text
//! cargo run --release --example pointcloud -- <dump_dir> <mode> [frame] [out.ply]
//! cargo run --release --example pointcloud -- --live <mode> [fps] [out.ply]
//! ```
//! Points are in millimetres in the depth camera frame (+x right, +y down,
//! +z forward), coloured by IR. Open the PLY in MeshLab, CloudCompare, Blender…
//! The live mode skips the first frames while the sensor's exposure settles.

use k4a::{Calibration, DepthConfig, DepthEngine, DepthMode, DepthOptions, Device, Fps, XyTable};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::Duration;

fn parse_mode(s: &str) -> Result<DepthMode, String> {
    Ok(match s {
        "nfov2x2" => DepthMode::NfovBinned,
        "nfov" => DepthMode::NfovUnbinned,
        "wfov2x2" => DepthMode::WfovBinned,
        "wfov" => DepthMode::WfovUnbinned,
        m => return Err(format!("mode {m} has no depth; use nfov2x2|nfov|wfov2x2|wfov")),
    })
}

/// Binary little-endian PLY: float x,y,z (mm) + uchar r,g,b.
fn write_ply(path: &Path, points: &[([f32; 3], u8)]) -> std::io::Result<()> {
    let mut f = std::io::BufWriter::new(std::fs::File::create(path)?);
    write!(
        f,
        "ply\nformat binary_little_endian 1.0\ncomment Azure Kinect depth camera frame, millimetres\n\
         element vertex {}\nproperty float x\nproperty float y\nproperty float z\n\
         property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n",
        points.len()
    )?;
    for (p, g) in points {
        for c in p {
            f.write_all(&c.to_le_bytes())?;
        }
        f.write_all(&[*g, *g, *g])?;
    }
    f.flush()
}

/// IR → 8-bit grey with a square-root curve scaled to the 99th percentile.
fn ir_to_grey(ir: &[u16]) -> Vec<u8> {
    let mut s: Vec<u16> = ir.to_vec();
    s.sort_unstable();
    let hi = s[s.len() * 99 / 100].max(1) as f32;
    ir.iter().map(|&v| (255.0 * (v as f32 / hi).min(1.0).sqrt()) as u8).collect()
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let usage = "usage: pointcloud <dump_dir> <mode> [frame] [out.ply] | pointcloud --live <mode> [fps] [out.ply]";

    let (calibration, mode, depth, ir, out): (Calibration, DepthMode, Vec<u16>, Vec<u16>, PathBuf) =
        if args.first().map(String::as_str) == Some("--live") {
            let mode = parse_mode(args.get(1).ok_or(usage)?)?;
            let fps = match args.get(2).map(String::as_str).unwrap_or("15") {
                "5" => Fps::F5,
                "15" => Fps::F15,
                "30" => Fps::F30,
                f => return Err(format!("fps {f}: use 5|15|30").into()),
            };
            let out = PathBuf::from(args.get(3).map_or("pointcloud.ply", String::as_str));
            let dev = Device::open(0)?;
            let calibration = dev.calibration()?;
            let mut stream = dev.start_depth(DepthConfig::new(mode, fps))?;
            let mut last = None;
            for _ in 0..10 {
                if let Some(c) = stream.next(Duration::from_secs(2))? {
                    last = Some(c);
                }
            }
            stream.stop()?;
            let cap = last.ok_or("no depth frames received")?;
            (calibration, mode, cap.depth_mm.ok_or("no depth in capture")?, cap.ir, out)
        } else {
            let (Some(dir), Some(mode)) = (args.first(), args.get(1)) else { return Err(usage.into()) };
            let dir = Path::new(dir);
            let mode = parse_mode(mode)?;
            let frame: usize = args.get(2).map_or(Ok(0), |s| s.parse())?;
            let out = args.get(3).map_or_else(|| dir.join(format!("frame_{frame:05}.ply")), PathBuf::from);
            let calibration = Calibration::from_json(&std::fs::read(dir.join("calibration.json"))?)?;
            let blob = std::fs::read(dir.join("calibration_blob.bin"))?;
            let raw = std::fs::read(dir.join(format!("frame_{frame:05}.raw")))?;
            let mut engine = DepthEngine::new(&blob, mode, DepthOptions::default())?;
            let n = engine.pixel_count();
            let (mut depth, mut ir) = (vec![0u16; n], vec![0u16; n]);
            engine.process(&raw, Some(&mut depth), Some(&mut ir))?;
            (calibration, mode, depth, ir, out)
        };

    let table = XyTable::for_depth_mode(&calibration.depth, mode)?;
    let grey = ir_to_grey(&ir);
    let points: Vec<([f32; 3], u8)> = table.points(&depth)?.into_iter().map(|(i, p)| (p, grey[i])).collect();
    write_ply(&out, &points)?;

    let mut z: Vec<f32> = points.iter().map(|(p, _)| p[2]).collect();
    z.sort_by(f32::total_cmp);
    println!(
        "{} points ({:.0}% of {}x{}), z p5/p50/p95 = {:.0}/{:.0}/{:.0} mm → {}",
        points.len(),
        100.0 * points.len() as f64 / depth.len() as f64,
        table.width,
        table.height,
        z.get(z.len() / 20).unwrap_or(&0.0),
        z.get(z.len() / 2).unwrap_or(&0.0),
        z.get(z.len() * 19 / 20).unwrap_or(&0.0),
        out.display()
    );
    Ok(())
}

fn main() {
    // Print errors with Display (main's `Result` would use Debug and hide the message).
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
