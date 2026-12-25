//! `k4a-viewer`: a small live window showing an Azure Kinect's depth and IR images.
//!
//! Install with `cargo install k4a --features viewer`, or from a checkout:
//! `cargo run --release --features viewer --bin k4a-viewer -- [mode] [fps]`.
//!
//! Left: depth, coloured over the mode's operating range (near = red, far = blue,
//! black = no reading). Right: IR. Hover over either image to read the depth in
//! metres at that pixel in the title bar. Esc or closing the window quits.

use k4a::{DepthCapture, DepthConfig, DepthMode, Device, Fps};
use minifb::{Key, MouseMode, Scale, Window, WindowOptions};
use std::time::{Duration, Instant};

const USAGE: &str = "\
usage: k4a-viewer [mode] [fps]

  mode  nfov (default), nfov2x2, wfov, wfov2x2, pir
  fps   5, 15 or 30 (default: the mode's maximum; wfov is limited to 15)

Hover over the image for the depth (or IR value) at that pixel; Esc quits.";

fn parse_args() -> Result<(DepthMode, Fps), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "-h" || a == "--help") {
        println!("{USAGE}");
        std::process::exit(0);
    }
    let mode = match args.first().map(String::as_str).unwrap_or("nfov") {
        "nfov" => DepthMode::NfovUnbinned,
        "nfov2x2" => DepthMode::NfovBinned,
        "wfov" => DepthMode::WfovUnbinned,
        "wfov2x2" => DepthMode::WfovBinned,
        "pir" => DepthMode::PassiveIr,
        m => return Err(format!("unknown mode `{m}`\n\n{USAGE}")),
    };
    let fps = match args.get(1).map(String::as_str) {
        None => mode.max_fps(),
        Some("5") => Fps::F5,
        Some("15") => Fps::F15,
        Some("30") => Fps::F30,
        Some(f) => return Err(format!("unsupported fps `{f}`\n\n{USAGE}")),
    };
    Ok((mode, fps))
}

fn mode_label(mode: DepthMode) -> &'static str {
    match mode {
        DepthMode::NfovBinned => "NFOV 2x2",
        DepthMode::NfovUnbinned => "NFOV unbinned",
        DepthMode::WfovBinned => "WFOV 2x2",
        DepthMode::WfovUnbinned => "WFOV unbinned",
        DepthMode::PassiveIr => "passive IR",
    }
}

fn fps_value(fps: Fps) -> u32 {
    match fps {
        Fps::F5 => 5,
        Fps::F15 => 15,
        Fps::F30 => 30,
    }
}

/// Turbo colour map (polynomial fit by Google), `t` in 0..=1, as 0RGB.
fn turbo(t: f32) -> u32 {
    let poly = |c: [f32; 6]| c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
    let r = poly([0.135_721_4, 4.615_392_6, -42.660_32, 132.131_08, -152.942_4, 59.286_38]);
    let g = poly([0.091_402_61, 2.194_188_4, 4.842_966_6, -14.185_033, 4.277_298_6, 2.829_566]);
    let b = poly([0.106_673_3, 12.641_946, -60.582_05, 110.362_77, -89.903_11, 27.348_25]);
    let to8 = |v: f32| (v.clamp(0.0, 1.0) * 255.0) as u32;
    (to8(r) << 16) | (to8(g) << 8) | to8(b)
}

/// How a sensor image maps onto its panel in the window buffer.
struct Layout {
    /// Sensor pixels per displayed pixel (2 for the 1024×1024 modes, else 1).
    step: usize,
    /// Panel size in displayed pixels.
    pw: usize,
    ph: usize,
    panels: usize,
}

impl Layout {
    fn new(mode: DepthMode) -> Self {
        let (w, h) = mode.resolution();
        let step = if w > 640 { 2 } else { 1 };
        let panels = if mode == DepthMode::PassiveIr { 1 } else { 2 };
        Self { step, pw: w as usize / step, ph: h as usize / step, panels }
    }

    fn width(&self) -> usize {
        self.pw * self.panels
    }

    /// Sensor pixel under buffer coordinate (`bx`, `by`), if inside a panel.
    fn sensor_pixel(&self, bx: usize, by: usize) -> Option<(usize, usize)> {
        (bx < self.width() && by < self.ph).then(|| ((bx % self.pw) * self.step, by * self.step))
    }
}

struct Renderer {
    layout: Layout,
    sensor_w: usize,
    /// Depth colours, indexed by mm (0 and out-of-range handled separately).
    near_mm: u16,
    far_mm: u16,
    depth_lut: Vec<u32>,
    /// Smoothed IR white level, so the brightness doesn't flicker frame to frame.
    ir_white: f32,
    buf: Vec<u32>,
}

impl Renderer {
    fn new(mode: DepthMode) -> Self {
        let layout = Layout::new(mode);
        let (near_mm, far_mm) = mode.range_mm().unwrap_or((0, 1));
        let span = (far_mm - near_mm).max(1) as f32;
        // Near = red (warm), far = blue: index 0 of the LUT is `near_mm`.
        let depth_lut = (0..=(far_mm - near_mm)).map(|d| turbo(1.0 - d as f32 / span)).collect();
        let buf = vec![0; layout.width() * layout.ph];
        Self { sensor_w: mode.resolution().0 as usize, layout, near_mm, far_mm, depth_lut, ir_white: 0.0, buf }
    }

    fn draw(&mut self, cap: &DepthCapture) {
        let Layout { step, pw, ph, .. } = self.layout;
        let stride = self.layout.width();
        let sw = self.sensor_w;

        let mut ir_panel = 0;
        if let Some(depth) = &cap.depth_mm {
            ir_panel = 1;
            for y in 0..ph {
                let src = &depth[y * step * sw..];
                let dst = &mut self.buf[y * stride..y * stride + pw];
                for (x, px) in dst.iter_mut().enumerate() {
                    let d = src[x * step];
                    *px = if d == 0 {
                        0
                    } else {
                        self.depth_lut[(d.clamp(self.near_mm, self.far_mm) - self.near_mm) as usize]
                    };
                }
            }
        }

        // IR: scale so the 99th percentile is white, with a square-root curve so
        // dim surfaces stay visible. Saturated pixels (65535) land in the top bin.
        const BINS: usize = 4096;
        let mut hist = [0u32; BINS];
        for v in cap.ir.iter().step_by(7) {
            hist[(*v as usize * BINS / 16384).min(BINS - 1)] += 1;
        }
        let total: u32 = hist.iter().sum();
        let (mut acc, mut p99) = (0, BINS - 1);
        for (i, n) in hist.iter().enumerate() {
            acc += n;
            if acc * 100 >= total * 99 {
                p99 = i;
                break;
            }
        }
        let white = ((p99 + 1) * 16384 / BINS) as f32;
        self.ir_white = if self.ir_white == 0.0 { white } else { self.ir_white * 0.8 + white * 0.2 };
        let inv = 1.0 / self.ir_white.max(1.0);
        for y in 0..ph {
            let src = &cap.ir[y * step * sw..];
            let off = y * stride + ir_panel * pw;
            for (x, px) in self.buf[off..off + pw].iter_mut().enumerate() {
                let g = ((src[x * step] as f32 * inv).min(1.0).sqrt() * 255.0) as u32;
                *px = (g << 16) | (g << 8) | g;
            }
        }
    }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let (mode, fps) = parse_args()?;
    let dev = Device::open(0)?;
    let mut stream = dev.start_depth(DepthConfig::new(mode, fps))?;

    let mut r = Renderer::new(mode);
    let (w, h) = (r.layout.width(), r.layout.ph);
    let scale = if w <= 640 { Scale::X2 } else { Scale::X1 };
    let mut window = Window::new("k4a-viewer", w, h, WindowOptions { scale, ..WindowOptions::default() })?;
    let hover = if mode == DepthMode::PassiveIr { "IR value" } else { "depth" };
    println!(
        "k4a-viewer: {} at {} fps, serial {}. Hover for {hover}, Esc quits.",
        mode_label(mode),
        fps_value(fps),
        dev.serial_number()
    );

    let mut last: Option<DepthCapture> = None;
    let (mut frames, mut decode_time, mut window_start) = (0u32, Duration::ZERO, Instant::now());
    let (mut shown_fps, mut shown_decode_ms) = (0.0, 0.0);
    let mut last_title = Instant::now() - Duration::from_secs(1);

    while window.is_open() && !window.is_key_down(Key::Escape) {
        // Wait briefly for a frame, then skip to the newest one so the picture
        // never lags behind when decoding is slower than the camera.
        let mut newest = stream.raw_next(Duration::from_millis(30))?;
        if newest.is_some() {
            while let Some(f) = stream.raw_next(Duration::ZERO)? {
                newest = Some(f);
            }
        }

        if let Some(raw) = newest {
            let t = Instant::now();
            let cap = stream.decode(&raw)?;
            decode_time += t.elapsed();
            frames += 1;
            r.draw(&cap);
            window.update_with_buffer(&r.buf, w, h)?;
            last = Some(cap);
        } else {
            window.update(); // keep the window responsive while waiting
        }

        let el = window_start.elapsed();
        if el >= Duration::from_secs(1) {
            shown_fps = frames as f64 / el.as_secs_f64();
            shown_decode_ms = decode_time.as_secs_f64() * 1e3 / frames.max(1) as f64;
            (frames, decode_time, window_start) = (0, Duration::ZERO, Instant::now());
        }
        if last_title.elapsed() >= Duration::from_millis(250)
            && let Some(cap) = &last
        {
            last_title = Instant::now();
            window.set_title(&title(mode, cap, &r.layout, &window, shown_fps, shown_decode_ms));
        }
    }
    stream.stop()?;
    Ok(())
}

fn title(mode: DepthMode, cap: &DepthCapture, layout: &Layout, window: &Window, fps: f64, decode_ms: f64) -> String {
    let w = cap.width as usize;
    let (pixel, label) =
        match window.get_mouse_pos(MouseMode::Discard).and_then(|(x, y)| layout.sensor_pixel(x as usize, y as usize)) {
            Some(p) => (p, "cursor"),
            None => ((w / 2, cap.height as usize / 2), "centre"),
        };
    let i = pixel.1 * w + pixel.0;
    let reading = match &cap.depth_mm {
        Some(d) if d[i] > 0 => format!("{label} {:.3} m", d[i] as f64 / 1000.0),
        Some(_) => format!("{label} no depth"),
        None => format!("{label} IR {}", cap.ir[i]),
    };
    let range = mode
        .range_mm()
        .map(|(n, f)| format!(" | colours {:.2}–{:.2} m", n as f64 / 1000.0, f as f64 / 1000.0))
        .unwrap_or_default();
    format!(
        "k4a-viewer | {} | {fps:.1} fps, decode {decode_ms:.0} ms | {reading} | {:.1} °C{range}",
        mode_label(mode),
        cap.sensor_temp_c
    )
}

fn main() {
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
