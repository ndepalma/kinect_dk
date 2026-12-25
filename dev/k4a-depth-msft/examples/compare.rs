//! Compare the pure-Rust engine against Microsoft's on a `raw_dump` directory.
//!
//! Run on a machine with `libdepthengine.so.2.0` (e.g. the Jetson):
//! `cargo run --release -p k4a-depth-msft --example compare -- <dump_dir> <mode> [libdepthengine path]`
//!
//! Reports, per frame: valid-mask agreement, and |Δdepth| statistics over
//! pixels both engines consider valid. Plan targets: median ≤ 1 mm (NFOV),
//! ≤ 3 mm (WFOV), mask agreement ≥ 97 %.

use k4a::calib::Calibration;
use k4a::depth::{DepthEngine, DepthOptions};
use k4a::proto::DepthMode;
use k4a_depth_msft::MsftLibrary;
use std::path::Path;

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (Some(dir), Some(mode)) = (args.first(), args.get(1)) else {
        return Err("usage: compare <dump_dir> <nfov2x2|nfov|wfov2x2|wfov|pir> [libdepthengine]".into());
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
    let blob = std::fs::read(dir.join("calibration_blob.bin"))?;
    let camera =
        std::fs::read(dir.join("calibration.json")).ok().and_then(|j| Calibration::from_json(&j).ok()).map(|c| c.depth);

    let lib = MsftLibrary::load(args.get(2).map(Path::new))?;
    println!("Microsoft depth engine plugin v{:?}", lib.version());
    let mut msft = lib.create(&blob, mode, camera.as_ref())?;
    let mut ours = DepthEngine::new(&blob, mode, DepthOptions::default())?;
    let n = ours.pixel_count();

    let mut frames: Vec<_> = std::fs::read_dir(dir)?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|x| x == "raw"))
        .collect();
    frames.sort();
    for path in frames {
        let raw = std::fs::read(&path)?;
        let m = msft.process(&raw)?;
        let (mut d, mut ir) = (vec![0u16; n], vec![0u16; n]);
        let tof = m.depth_mm.is_some();
        ours.process(&raw, tof.then_some(&mut d[..]), Some(&mut ir))?;
        let name = path.file_stem().unwrap().to_string_lossy();
        assert_eq!(m.ir.len(), n, "resolution mismatch");

        if let Some(md) = &m.depth_mm {
            let both_valid: Vec<f64> = d
                .iter()
                .zip(md)
                .filter(|(a, b)| **a > 0 && **b > 0)
                .map(|(a, b)| (*a as f64 - *b as f64).abs())
                .collect();
            let agree = d.iter().zip(md).filter(|(a, b)| (**a > 0) == (**b > 0)).count();
            let mut s = both_valid.clone();
            s.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let pct = |q: f64| s.get(((s.len() as f64 - 1.0) * q) as usize).copied().unwrap_or(f64::NAN);
            println!(
                "{name}: mask agree {:.2}%  |Δ| median {:.1} mm  p90 {:.1}  p99 {:.1}  (valid: ours {} msft {} both {})",
                agree as f64 * 100.0 / n as f64,
                pct(0.5),
                pct(0.9),
                pct(0.99),
                d.iter().filter(|&&v| v > 0).count(),
                md.iter().filter(|&&v| v > 0).count(),
                both_valid.len()
            );
        }
        let ir_ratio: f64 = {
            let (a, b): (f64, f64) =
                ir.iter().zip(&m.ir).fold((0.0, 0.0), |(x, y), (p, q)| (x + *p as f64, y + *q as f64));
            a / b.max(1.0)
        };
        println!("{name}: IR mean ratio ours/msft {ir_ratio:.3}");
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
