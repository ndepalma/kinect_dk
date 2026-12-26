//! Measure how color frame times line up with depth exposures on this host.
//!
//! `cargo run --release --features color --example sync_measure -- [mode] [resolution] [seconds] [fps]`
//!
//! Wave a hand in front of the camera while it records. Both cameras are
//! hardware-locked to the same frame clock, but on macOS color frames carry only
//! a host-clock time from AVFoundation, while depth frames carry the device's
//! centre-of-exposure time. This records frame-to-frame motion in IR and in
//! color, then tries each whole-frame offset between the two streams and reports
//! the one where the motion lines up: that is the color-to-depth offset capture
//! sync needs.

use k4a::transform::{Camera, Transformation};
use k4a::{ColorConfig, ColorResolution, DepthConfig, DepthMode, Device, Fps};
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

/// Mean absolute difference between two frames on a sparse grid.
fn motion(prev: &[u16], cur: &[u16]) -> f64 {
    let step = 7;
    let n = (cur.len() / step).max(1);
    prev.iter().zip(cur).step_by(step).map(|(&a, &b)| (a as f64 - b as f64).abs()).sum::<f64>() / n as f64
}

/// Grid step for the motion masks.
const MASK_STEP: usize = 4;
/// Fewest moving pixels (on the grid) for a frame's motion centroid to count.
const MIN_MOVING: usize = 150;

/// Centroid of moving pixels, from an iterator of positions.
fn centroid(points: impl Iterator<Item = [f32; 2]>) -> Option<[f64; 2]> {
    let (mut n, mut sx, mut sy) = (0usize, 0.0, 0.0);
    for [x, y] in points {
        n += 1;
        sx += x as f64;
        sy += y as f64;
    }
    (n >= MIN_MOVING).then(|| [sx / n as f64, sy / n as f64])
}

fn pearson(a: &[f64], b: &[f64]) -> f64 {
    let n = a.len() as f64;
    let (ma, mb) = (a.iter().sum::<f64>() / n, b.iter().sum::<f64>() / n);
    let (mut sab, mut saa, mut sbb) = (0.0, 0.0, 0.0);
    for (x, y) in a.iter().zip(b) {
        sab += (x - ma) * (y - mb);
        saa += (x - ma) * (x - ma);
        sbb += (y - mb) * (y - mb);
    }
    sab / (saa * sbb).sqrt().max(1e-12)
}

struct DepthSample {
    /// Device centre-of-exposure time, seconds.
    device_s: f64,
    /// Host time the USB transfer completed, seconds since start.
    host_s: f64,
    motion: f64,
    /// Where the moving IR pixels land in the color image (centroid).
    centroid: Option<[f64; 2]>,
}

struct ColorSample {
    host_s: f64,
    motion: f64,
    centroid: Option<[f64; 2]>,
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mode = match args.first().map(String::as_str).unwrap_or("nfov") {
        "nfov2x2" => DepthMode::NfovBinned,
        "nfov" => DepthMode::NfovUnbinned,
        "wfov2x2" => DepthMode::WfovBinned,
        "wfov" => DepthMode::WfovUnbinned,
        "passive" => DepthMode::PassiveIr,
        m => return Err(format!("unknown depth mode {m}").into()),
    };
    let res = match args.get(1).map(String::as_str).unwrap_or("720p") {
        "720p" => ColorResolution::R720p,
        "1080p" => ColorResolution::R1080p,
        "1440p" => ColorResolution::R1440p,
        "1536p" => ColorResolution::R1536p,
        "2160p" => ColorResolution::R2160p,
        "3072p" => ColorResolution::R3072p,
        r => return Err(format!("unknown resolution {r}").into()),
    };
    let seconds: f64 = args.get(2).map_or(Ok(10.0), |s| s.parse())?;
    let fps = match args.get(3).map(String::as_str) {
        Some("5") => Fps::F5,
        Some("15") => Fps::F15,
        Some("30") => Fps::F30,
        Some(f) => return Err(format!("unknown frame rate {f}").into()),
        None if mode == DepthMode::WfovUnbinned || res == ColorResolution::R3072p => Fps::F15,
        None => Fps::F30,
    };
    let period = match fps {
        Fps::F5 => 0.2,
        Fps::F15 => 1.0 / 15.0,
        Fps::F30 => 1.0 / 30.0,
    };

    let dev = Device::open(0)?;
    let calibration = dev.calibration()?;
    let tf = (mode != DepthMode::PassiveIr).then(|| Transformation::new(&calibration, mode, res)).transpose()?;
    let mut color = dev.start_color(ColorConfig::new(res, fps))?;
    let mut depth = dev.start_depth(DepthConfig::new(mode, fps))?;
    println!(
        "recording {seconds} s of {mode:?} + {res:?} at {:.0} fps: wave a hand in front of the camera…",
        1.0 / period
    );

    let t0 = Instant::now();
    let stop = AtomicBool::new(false);
    let depth_samples = Mutex::new(Vec::<DepthSample>::new());
    let mut color_samples = Vec::<ColorSample>::new();
    std::thread::scope(|s| -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
        let worker = s.spawn(|| -> Result<(), String> {
            let mut prev: Option<Vec<u16>> = None;
            while !stop.load(Ordering::Relaxed) {
                let Some(cap) = depth.next(Duration::from_millis(200)).map_err(|e| e.to_string())? else { continue };
                if let Some(p) = &prev {
                    // Moving IR pixels (big relative change, valid depth), mapped into color.
                    let w = cap.width as usize;
                    let centroid = match (&tf, &cap.depth_mm) {
                        (Some(tf), Some(dmm)) => centroid((0..cap.ir.len()).step_by(MASK_STEP).filter_map(|i| {
                            let (a, b, z) = (p[i] as f32, cap.ir[i] as f32, dmm[i]);
                            if z == 0 || (a - b).abs() < 60.0_f32.max(0.3 * a.max(b)) {
                                return None;
                            }
                            let px = [(i % w) as f32, (i / w) as f32];
                            tf.point_2d_to_2d(px, z as f32, Camera::Depth, Camera::Color)
                        })),
                        _ => None,
                    };
                    depth_samples.lock().unwrap().push(DepthSample {
                        device_s: cap.device_timestamp_usec as f64 * 1e-6,
                        host_s: cap.host_time.duration_since(t0).as_secs_f64(),
                        motion: motion(p, &cap.ir),
                        centroid,
                    });
                }
                prev = Some(cap.ir);
            }
            depth.stop().map_err(|e| e.to_string())
        });
        let mut prev: Option<Vec<u16>> = None;
        while t0.elapsed().as_secs_f64() < seconds {
            let Some(f) = color.next(Duration::from_millis(200)).map_err(|e| e.to_string())? else { continue };
            // Green channel on the same sparse grid as IR.
            let g: Vec<u16> = f.data.chunks_exact(4).map(|p| p[1] as u16 * 64).collect();
            if let Some(p) = &prev {
                let w = f.width as usize;
                // Moving: a change of over 30 levels of 8-bit green (stored ×64).
                let moving = (0..g.len()).step_by(MASK_STEP).filter(|&i| p[i].abs_diff(g[i]) > 30 * 64);
                let centroid = centroid(moving.map(|i| [(i % w) as f32, (i / w) as f32]));
                color_samples.push(ColorSample {
                    host_s: f.host_time.checked_duration_since(t0).map_or(0.0, |d| d.as_secs_f64()),
                    motion: motion(p, &g),
                    centroid,
                });
            }
            prev = Some(g);
        }
        stop.store(true, Ordering::Relaxed);
        worker.join().map_err(|_| "depth thread panicked")??;
        Ok(())
    })
    .map_err(|e| e.to_string())?;
    let color_dropped = color.dropped();
    color.stop()?;

    let d = depth_samples.into_inner().unwrap();
    let c = color_samples;
    println!("got {} depth and {} color frames ({} dropped by the color queue)", d.len(), c.len(), color_dropped);
    if d.len() < 30 || c.len() < 30 {
        return Err("too few frames".into());
    }

    // Depth exposure on the host clock: device time + the smallest observed
    // (host completion − device time). This is the estimator capture sync uses.
    let latency: Vec<f64> = d.iter().map(|s| s.host_s - s.device_s).collect();
    let min_lat = latency.iter().copied().fold(f64::MAX, f64::min);
    let mut lat_sorted: Vec<f64> = latency.iter().map(|l| (l - min_lat) * 1e3).collect();
    lat_sorted.sort_by(f64::total_cmp);
    println!(
        "depth transfer latency above its minimum: median {:.1} ms, p95 {:.1} ms, max {:.1} ms",
        lat_sorted[lat_sorted.len() / 2],
        lat_sorted[lat_sorted.len() * 95 / 100],
        lat_sorted[lat_sorted.len() - 1]
    );
    let exposure: Vec<f64> = d.iter().map(|s| s.device_s + min_lat).collect();

    // Phase: color time minus nearest depth exposure, folded into one period.
    let nearest = |t: f64| -> (usize, f64) {
        let i = c.partition_point(|s| s.host_s < t);
        [i.saturating_sub(1), i.min(c.len() - 1)]
            .into_iter()
            .map(|j| (j, (c[j].host_s - t).abs()))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap()
    };
    let mut offsets: Vec<f64> = exposure.iter().map(|&e| c[nearest(e).0].host_s - e).collect();
    offsets.sort_by(f64::total_cmp);
    let base = offsets[offsets.len() / 2];
    let spread: Vec<f64> = {
        let mut v: Vec<f64> = offsets.iter().map(|o| ((o - base) * 1e3).abs()).collect();
        v.sort_by(f64::total_cmp);
        v
    };
    println!(
        "nearest color frame is {:+.1} ms from the depth exposure estimate (jitter: median {:.1} ms, p95 {:.1} ms)",
        base * 1e3,
        spread[spread.len() / 2],
        spread[spread.len() * 95 / 100]
    );

    let motion_d: f64 = d.iter().map(|s| s.motion).sum::<f64>() / d.len() as f64;
    println!("mean motion: IR {motion_d:.1}, color {:.1}", c.iter().map(|s| s.motion).sum::<f64>() / c.len() as f64);
    if let Ok(path) = std::env::var("SYNC_CSV") {
        use std::io::Write;
        let mut f = std::io::BufWriter::new(std::fs::File::create(&path)?);
        writeln!(f, "stream,device_s,host_s,motion,cx,cy")?;
        for s in &d {
            let [x, y] = s.centroid.unwrap_or([f64::NAN; 2]);
            writeln!(f, "depth,{},{},{},{x},{y}", s.device_s, s.host_s, s.motion)?;
        }
        for s in &c {
            let [x, y] = s.centroid.unwrap_or([f64::NAN; 2]);
            writeln!(f, "color,,{},{},{x},{y}", s.host_s, s.motion)?;
        }
        println!("wrote {path}");
    }

    // Motion changes slowly next to a frame period, so neighbouring offsets
    // correlate almost as well as the right one. Correlating the change in
    // motion from one frame to the next (a high-pass filter) sharpens the peak.
    println!("\n frames   offset (ms)   motion r   change-in-motion r");
    let mut best = (0i32, f64::MIN);
    for k in -6..=6 {
        let k_off = base + k as f64 * period;
        let (mut a, mut b) = (Vec::new(), Vec::new());
        let (mut da, mut db) = (Vec::new(), Vec::new());
        let mut last: Option<(usize, usize)> = None;
        for (i, &e) in exposure.iter().enumerate() {
            let (j, err) = nearest(e + k_off);
            if err < period / 2.0 {
                a.push(d[i].motion);
                b.push(c[j].motion);
                if let Some((pi, pj)) = last
                    && pi + 1 == i
                    && pj + 1 == j
                {
                    da.push(d[i].motion - d[pi].motion);
                    db.push(c[j].motion - c[pj].motion);
                }
                last = Some((i, j));
            }
        }
        let r = if a.len() > 20 { pearson(&a, &b) } else { f64::NAN };
        let dr = if da.len() > 20 { pearson(&da, &db) } else { f64::NAN };
        if dr > best.1 {
            best = (k, dr);
        }
        println!(" {k:+3}      {:+8.1}      {r:+.3}      {dr:+.3}", k_off * 1e3);
    }
    // Spatial check: where the motion is, not just how much. Slide the color
    // motion-centroid track against the depth one (mapped into color pixels)
    // over a continuous lag and find where they line up best.
    let track: Vec<(f64, [f64; 2])> = c.iter().filter_map(|s| Some((s.host_s, s.centroid?))).collect();
    let at = |t: f64| -> Option<[f64; 2]> {
        let i = track.partition_point(|s| s.0 < t);
        let (a, b) = (track.get(i.checked_sub(1)?)?, track.get(i)?);
        if b.0 - a.0 > 1.5 * period {
            return None;
        }
        let u = (t - a.0) / (b.0 - a.0);
        Some([a.1[0] + u * (b.1[0] - a.1[0]), a.1[1] + u * (b.1[1] - a.1[1])])
    };
    let lag_rms = |lag: f64| -> Option<(f64, usize)> {
        let pairs: Vec<([f64; 2], [f64; 2])> =
            d.iter().zip(&exposure).filter_map(|(s, &e)| Some((s.centroid?, at(e + lag)?))).collect();
        if pairs.len() < 20 {
            return None;
        }
        // Allow a constant spatial offset (the two cameras see different parts of the arm).
        let n = pairs.len() as f64;
        let mean = |k: usize| pairs.iter().map(|(p, q)| p[k] - q[k]).sum::<f64>() / n;
        let (mx, my) = (mean(0), mean(1));
        let ss = pairs.iter().map(|(p, q)| (p[0] - q[0] - mx).powi(2) + (p[1] - q[1] - my).powi(2)).sum::<f64>();
        Some(((ss / n).sqrt(), pairs.len()))
    };
    let mut spatial: Option<(f64, f64, usize)> = None;
    for ms in -120..=120 {
        let lag = base + ms as f64 * 1e-3;
        if let Some((rms, n)) = lag_rms(lag)
            && spatial.is_none_or(|b| rms < b.1)
        {
            spatial = Some((lag, rms, n));
        }
    }
    match spatial {
        Some((lag, rms, n)) => {
            println!("\nmotion centroid tracks line up best at {:+.1} ms (rms {rms:.1} px over {n} frames)", lag * 1e3);
            for k in -2..=2 {
                let o = base + k as f64 * period;
                if let Some((r, n)) = lag_rms(o) {
                    println!("  at {k:+} frames ({:+6.1} ms): rms {r:.1} px over {n} frames", o * 1e3);
                }
            }
        }
        None => println!("\nnot enough localized motion for the spatial check"),
    }

    let k_off = base + best.0 as f64 * period;
    println!("\nbest match: color host time = depth exposure estimate {:+.1} ms (r = {:.3})", k_off * 1e3, best.1);
    if best.1 < 0.5 {
        println!("(weak correlation: was there enough motion? Try again waving closer to the camera.)");
    }
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
