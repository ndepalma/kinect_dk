//! Capture depth and color, map the color image onto the depth camera, and save
//! the result: a quick visual check that the two cameras line up.
//!
//! `cargo run --release --features color --example registration -- [mode] [resolution] [out_dir]`
//!
//! mode: nfov2x2, nfov (default), wfov2x2, wfov; resolution: 720p (default) … 3072p.
//! Writes, in the depth camera's geometry, `registered.bmp` (color as seen by the
//! depth camera) and `edges.bmp` (the same with depth discontinuities in red, which
//! should sit exactly on object outlines), and in the color camera's geometry
//! `color_depth.bmp` (the color image tinted by the re-rendered depth, red = near,
//! blue = far, untinted = no depth; each object should carry one even tint that
//! stops at its outline). Keep the scene still: frames are not yet paired by time.

use k4a::transform::{Camera, Transformation};
use k4a::{ColorConfig, ColorResolution, DepthConfig, DepthMode, Device, Fps};
use std::path::{Path, PathBuf};
use std::time::Duration;

fn write_bmp(path: &Path, w: usize, h: usize, bgra: &[u8]) -> std::io::Result<()> {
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
        for px in bgra[y * w * 4..(y + 1) * w * 4].chunks_exact(4) {
            b.extend_from_slice(&px[..3]);
        }
        b.resize(start + row, 0);
    }
    std::fs::write(path, b)
}

/// Pixels where depth jumps by more than 4% to a neighbour.
fn depth_edges(depth: &[u16], w: usize, h: usize) -> Vec<bool> {
    let mut e = vec![false; w * h];
    for y in 0..h {
        for x in 0..w {
            let d = depth[y * w + x] as f32;
            if d == 0.0 {
                continue;
            }
            let jump = |n: usize| {
                let dn = depth[n] as f32;
                dn > 0.0 && (dn - d).abs() > 0.04 * d
            };
            e[y * w + x] = (x + 1 < w && jump(y * w + x + 1)) || (y + 1 < h && jump((y + 1) * w + x));
        }
    }
    e
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mode = match args.first().map(String::as_str).unwrap_or("nfov") {
        "nfov2x2" => DepthMode::NfovBinned,
        "nfov" => DepthMode::NfovUnbinned,
        "wfov2x2" => DepthMode::WfovBinned,
        "wfov" => DepthMode::WfovUnbinned,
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
    let out = PathBuf::from(args.get(2).map_or(".", String::as_str));
    // Both cameras must run at the same rate; WFOV unbinned and 3072p top out at 15.
    let fps = if mode == DepthMode::WfovUnbinned || res == ColorResolution::R3072p { Fps::F15 } else { Fps::F30 };

    let dev = Device::open(0)?;
    let t = Transformation::new(&dev.calibration()?, mode, res)?;
    // Color first, then depth (the order the firmware expects).
    let mut color = dev.start_color(ColorConfig::new(res, fps))?;
    let mut depth = dev.start_depth(DepthConfig::new(mode, fps))?;

    // Let auto-exposure settle, then take the latest of each.
    let timeout = Duration::from_secs(3);
    let (mut c, mut d) = (None, None);
    for _ in 0..30 {
        c = Some(color.next(timeout)?.ok_or("no color frame")?);
        d = Some(depth.next(timeout)?.ok_or("no depth frame")?);
    }
    let (c, d) = (c.unwrap(), d.unwrap());
    depth.stop()?;
    color.stop()?;
    let depth_mm = d.depth_mm.ok_or("no depth in this mode")?;

    let started = std::time::Instant::now();
    let registered = t.color_image_to_depth_camera(&depth_mm, &c.data)?;
    let took = started.elapsed();

    let (w, h) = (d.width as usize, d.height as usize);
    let colored = registered.chunks(4).filter(|p| p != &[0, 0, 0, 0]).count();
    let mut edges = registered.clone();
    for (px, &e) in edges.chunks_mut(4).zip(&depth_edges(&depth_mm, w, h)) {
        if e {
            px.copy_from_slice(&[0, 0, 255, 255]);
        }
    }
    write_bmp(&out.join("registered.bmp"), w, h, &registered)?;
    write_bmp(&out.join("edges.bmp"), w, h, &edges)?;

    let started = std::time::Instant::now();
    let depth_in_color = t.depth_image_to_color_camera(&depth_mm)?;
    let took_d2c = started.elapsed();
    let (cw, ch) = (c.width as usize, c.height as usize);
    let mut tinted = c.data.clone();
    for (px, &d) in tinted.chunks_mut(4).zip(&depth_in_color) {
        if d > 0 {
            // 0.5 m → red, 4 m → blue, blended half and half with the photo.
            let t = ((d as f32 - 500.0) / 3500.0).clamp(0.0, 1.0);
            let tint = [255.0 * t, 255.0 * (1.0 - (2.0 * t - 1.0).abs()), 255.0 * (1.0 - t)]; // B, G, R
            for (ch, tv) in px[..3].iter_mut().zip(tint) {
                *ch = ((*ch as f32 + tv) / 2.0) as u8;
            }
        }
    }
    write_bmp(&out.join("color_depth.bmp"), cw, ch, &tinted)?;
    let covered = depth_in_color.iter().filter(|&&v| v > 0).count();

    let centre = h / 2 * w + w / 2;
    let dc = depth_mm[centre];
    let at = t.point_2d_to_2d([(w / 2) as f32, (h / 2) as f32], dc as f32, Camera::Depth, Camera::Color);
    println!("{mode:?} {w}x{h} + color {}x{}: {colored} of {} depth pixels got a color", c.width, c.height, w * h);
    println!("registration took {:.1} ms (includes building the ray table on first use)", took.as_secs_f64() * 1e3);
    println!("depth centre pixel at {dc} mm lands at color pixel {at:?}");
    println!("depth → color: {:.1} ms, {covered} of {} color pixels have depth", took_d2c.as_secs_f64() * 1e3, cw * ch);
    println!("wrote registered.bmp, edges.bmp and color_depth.bmp in {}", out.display());
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
