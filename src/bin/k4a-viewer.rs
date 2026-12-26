//! `k4a-viewer`: a small live window showing an Azure Kinect's depth, IR and color images.
//!
//! Install with `cargo install k4a --features viewer`, or from a checkout:
//! `cargo run --release --features viewer --bin k4a-viewer -- [mode] [fps] [--color RES | --no-color]`.
//!
//! Depth is coloured over the mode's operating range (near = red, far = blue,
//! black = no reading); IR is next to it, then the color camera (macOS for now).
//! Hover over the depth or IR image to read the depth in metres at that pixel in
//! the title bar. Esc or closing the window quits.

use k4a::{ColorConfig, ColorFrame, ColorResolution, ColorStream, DepthCapture, DepthConfig, DepthMode, Device, Fps};
use minifb::{Key, MouseMode, Window, WindowOptions};
use std::time::{Duration, Instant};

const USAGE: &str = "\
usage: k4a-viewer [mode] [fps] [--color RES | --no-color]

  mode         nfov (default), nfov2x2, wfov, wfov2x2, pir
  fps          5, 15 or 30 (default: the mode's maximum; wfov is limited to 15)
  --color RES  color resolution: 720p (default), 1080p, 1440p, 1536p, 2160p, 3072p
  --no-color   depth and IR only

Hover over the depth or IR image for the depth (or IR value) at that pixel; Esc quits.";

/// Widest window we lay out, in pixels; panels shrink to fit.
const MAX_WIDTH: usize = 1800;

struct Args {
    mode: DepthMode,
    fps: Fps,
    color: Option<ColorResolution>,
}

fn parse_args() -> Result<Args, String> {
    let mut positional = Vec::new();
    let mut color = Some(ColorResolution::R720p);
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        match a.as_str() {
            "-h" | "--help" => {
                println!("{USAGE}");
                std::process::exit(0);
            }
            "--no-color" => color = None,
            "--color" => {
                let r = it.next().ok_or_else(|| format!("--color needs a resolution\n\n{USAGE}"))?;
                color = Some(match r.as_str() {
                    "720p" => ColorResolution::R720p,
                    "1080p" => ColorResolution::R1080p,
                    "1440p" => ColorResolution::R1440p,
                    "1536p" => ColorResolution::R1536p,
                    "2160p" => ColorResolution::R2160p,
                    "3072p" => ColorResolution::R3072p,
                    _ => return Err(format!("unknown color resolution `{r}`\n\n{USAGE}")),
                });
            }
            _ => positional.push(a),
        }
    }
    let mode = match positional.first().map(String::as_str).unwrap_or("nfov") {
        "nfov" => DepthMode::NfovUnbinned,
        "nfov2x2" => DepthMode::NfovBinned,
        "wfov" => DepthMode::WfovUnbinned,
        "wfov2x2" => DepthMode::WfovBinned,
        "pir" => DepthMode::PassiveIr,
        m => return Err(format!("unknown mode `{m}`\n\n{USAGE}")),
    };
    let fps = match positional.get(1).map(String::as_str) {
        None => mode.max_fps(),
        Some("5") => Fps::F5,
        Some("15") => Fps::F15,
        Some("30") => Fps::F30,
        Some(f) => return Err(format!("unsupported fps `{f}`\n\n{USAGE}")),
    };
    Ok(Args { mode, fps, color })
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

/// One image's place in the window, with nearest-neighbour lookup tables from
/// window pixels to source pixels.
struct Panel {
    x0: usize,
    width: usize,
    src_w: usize,
    xmap: Vec<usize>,
    ymap: Vec<usize>,
}

impl Panel {
    fn new(x0: usize, height: usize, (src_w, src_h): (u32, u32)) -> Self {
        let (src_w, src_h) = (src_w as usize, src_h as usize);
        let width = (src_w * height).div_ceil(src_h);
        let xmap = (0..width).map(|x| x * src_w / width).collect();
        let ymap = (0..height).map(|y| y * src_h / height).collect();
        Self { x0, width, src_w, xmap, ymap }
    }

    /// Source pixel under window x coordinate `wx` and row `wy`, if inside.
    fn source_pixel(&self, wx: usize, wy: usize) -> Option<(usize, usize)> {
        let x = wx.checked_sub(self.x0).filter(|&x| x < self.width)?;
        Some((self.xmap[x], *self.ymap.get(wy)?))
    }
}

/// Depth | IR | color in one row, all the same height.
struct Layout {
    width: usize,
    height: usize,
    depth: Option<Panel>,
    ir: Panel,
    color: Option<Panel>,
}

impl Layout {
    fn new(mode: DepthMode, color: Option<ColorResolution>) -> Self {
        let sensor = mode.resolution();
        let has_depth = mode.range_mm().is_some();
        let aspect = |(w, h): (u32, u32)| w as f64 / h as f64;
        let total_aspect = aspect(sensor) * if has_depth { 2.0 } else { 1.0 } + color.map_or(0.0, |c| aspect(c.size()));
        let native = if matches!(mode, DepthMode::NfovBinned | DepthMode::NfovUnbinned) { 576 } else { 512 };
        let height = native.min((MAX_WIDTH as f64 / total_aspect) as usize);

        let mut x = 0;
        let mut place = |size| {
            let p = Panel::new(x, height, size);
            x += p.width;
            p
        };
        let depth = has_depth.then(|| place(sensor));
        let ir = place(sensor);
        let color = color.map(|c| place(c.size()));
        Self { width: x, height, depth, ir, color }
    }
}

struct Renderer {
    layout: Layout,
    near_mm: u16,
    far_mm: u16,
    /// Depth colours indexed by `mm - near_mm`.
    depth_lut: Vec<u32>,
    /// Smoothed IR white level, so the brightness doesn't flicker frame to frame.
    ir_white: f32,
    buf: Vec<u32>,
}

impl Renderer {
    fn new(mode: DepthMode, layout: Layout) -> Self {
        let (near_mm, far_mm) = mode.range_mm().unwrap_or((0, 1));
        let span = (far_mm - near_mm).max(1) as f32;
        // Near = red (warm), far = blue.
        let depth_lut = (0..=(far_mm - near_mm)).map(|d| turbo(1.0 - d as f32 / span)).collect();
        let buf = vec![0; layout.width * layout.height];
        Self { layout, near_mm, far_mm, depth_lut, ir_white: 0.0, buf }
    }

    fn draw_depth(&mut self, cap: &DepthCapture) {
        let stride = self.layout.width;
        if let (Some(panel), Some(depth)) = (&self.layout.depth, &cap.depth_mm) {
            let (near, far, lut) = (self.near_mm, self.far_mm, &self.depth_lut);
            fill(&mut self.buf, stride, panel, |i| match depth[i] {
                0 => 0,
                d => lut[(d.clamp(near, far) - near) as usize],
            });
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
        fill(&mut self.buf, stride, &self.layout.ir, |i| {
            let g = ((cap.ir[i] as f32 * inv).min(1.0).sqrt() * 255.0) as u32;
            (g << 16) | (g << 8) | g
        });
    }

    fn draw_color(&mut self, frame: &ColorFrame) {
        if let Some(panel) = &self.layout.color
            && frame.width as usize == panel.src_w
        {
            fill(&mut self.buf, self.layout.width, panel, |i| {
                let p = &frame.data[i * 4..i * 4 + 3]; // B, G, R
                ((p[2] as u32) << 16) | ((p[1] as u32) << 8) | p[0] as u32
            });
        }
    }
}

/// Draw one panel: each window pixel takes the colour of its nearest source pixel.
fn fill(buf: &mut [u32], stride: usize, panel: &Panel, mut pixel: impl FnMut(usize) -> u32) {
    for (y, &sy) in panel.ymap.iter().enumerate() {
        let row = &mut buf[y * stride + panel.x0..][..panel.width];
        for (px, &sx) in row.iter_mut().zip(&panel.xmap) {
            *px = pixel(sy * panel.src_w + sx);
        }
    }
}

/// Frames per second over roughly the last second.
struct RateMeter {
    count: u32,
    since: Instant,
    rate: f64,
}

impl RateMeter {
    fn new() -> Self {
        Self { count: 0, since: Instant::now(), rate: 0.0 }
    }

    fn tick(&mut self) {
        self.count += 1;
    }

    fn update(&mut self) -> bool {
        let el = self.since.elapsed();
        if el < Duration::from_secs(1) {
            return false;
        }
        self.rate = self.count as f64 / el.as_secs_f64();
        (self.count, self.since) = (0, Instant::now());
        true
    }
}

fn run() -> Result<(), Box<dyn std::error::Error>> {
    let args = parse_args()?;
    let (mode, fps) = (args.mode, args.fps);
    let dev = Device::open(0)?;
    // Color first, then depth, as in Microsoft's SDK.
    let mut color: Option<ColorStream> = match args.color {
        Some(res) => match dev.start_color(ColorConfig::new(res, fps.min(res.max_fps()))) {
            Ok(s) => Some(s),
            Err(e) => {
                eprintln!("k4a-viewer: color unavailable ({e}); showing depth and IR only");
                None
            }
        },
        None => None,
    };
    let mut depth = dev.start_depth(DepthConfig::new(mode, fps))?;

    let layout = Layout::new(mode, color.as_ref().map(|c| c.config().resolution));
    let (w, h) = (layout.width, layout.height);
    let mut r = Renderer::new(mode, layout);
    let mut window = Window::new("k4a-viewer", w, h, WindowOptions::default())?;
    let hover = if mode == DepthMode::PassiveIr { "IR value" } else { "depth" };
    println!(
        "k4a-viewer: {} at {} fps{}, serial {}. Hover for {hover}, Esc quits.",
        mode_label(mode),
        fps_value(fps),
        color.as_ref().map_or(String::new(), |c| format!(", color {:?}", c.config().resolution)),
        dev.serial_number()
    );

    let mut last: Option<DepthCapture> = None;
    let (mut depth_rate, mut color_rate) = (RateMeter::new(), RateMeter::new());
    let (mut decode_time, mut decode_ms) = (Duration::ZERO, 0.0);
    let mut last_title = Instant::now() - Duration::from_secs(1);

    while window.is_open() && !window.is_key_down(Key::Escape) {
        // Wait briefly for depth, then skip to the newest frame so the picture
        // never lags behind when decoding is slower than the camera.
        let mut newest = depth.raw_next(Duration::from_millis(15))?;
        if newest.is_some() {
            while let Some(f) = depth.raw_next(Duration::ZERO)? {
                newest = Some(f);
            }
        }
        let mut changed = false;
        if let Some(raw) = newest {
            let t = Instant::now();
            let cap = depth.decode(&raw)?;
            decode_time += t.elapsed();
            depth_rate.tick();
            r.draw_depth(&cap);
            last = Some(cap);
            changed = true;
        }
        if let Some(stream) = color.as_mut() {
            let mut newest = None;
            while let Some(f) = stream.next(Duration::ZERO)? {
                newest = Some(f);
            }
            if let Some(f) = newest {
                color_rate.tick();
                r.draw_color(&f);
                changed = true;
            }
        }
        if changed {
            window.update_with_buffer(&r.buf, w, h)?;
        } else {
            window.update(); // keep the window responsive while waiting
        }

        let frames = depth_rate.count.max(1);
        if depth_rate.update() {
            decode_ms = decode_time.as_secs_f64() * 1e3 / frames as f64;
            decode_time = Duration::ZERO;
        }
        color_rate.update();
        if last_title.elapsed() >= Duration::from_millis(250)
            && let Some(cap) = &last
        {
            last_title = Instant::now();
            let color_fps = color.as_ref().map(|_| color_rate.rate);
            window.set_title(&title(mode, cap, &r.layout, &window, depth_rate.rate, decode_ms, color_fps));
        }
    }
    depth.stop()?;
    if let Some(c) = color {
        c.stop()?;
    }
    Ok(())
}

fn title(
    mode: DepthMode,
    cap: &DepthCapture,
    layout: &Layout,
    window: &Window,
    fps: f64,
    decode_ms: f64,
    color_fps: Option<f64>,
) -> String {
    let w = cap.width as usize;
    let hovered = window.get_mouse_pos(MouseMode::Discard).and_then(|(x, y)| {
        let (x, y) = (x as usize, y as usize);
        layout.depth.iter().chain([&layout.ir]).find_map(|p| p.source_pixel(x, y))
    });
    let (pixel, label) = match hovered {
        Some(p) => (p, "cursor"),
        None => ((w / 2, cap.height as usize / 2), "centre"),
    };
    let i = pixel.1 * w + pixel.0;
    let reading = match &cap.depth_mm {
        Some(d) if d[i] > 0 => format!("{label} {:.3} m", d[i] as f64 / 1000.0),
        Some(_) => format!("{label} no depth"),
        None => format!("{label} IR {}", cap.ir[i]),
    };
    let color = color_fps.map_or(String::new(), |f| format!(" | color {f:.1} fps"));
    let range = mode
        .range_mm()
        .map(|(n, f)| format!(" | depth scale {:.2}–{:.2} m", n as f64 / 1000.0, f as f64 / 1000.0))
        .unwrap_or_default();
    format!(
        "k4a-viewer | {} | depth {fps:.1} fps, decode {decode_ms:.0} ms{color} | {reading} | {:.1} °C{range}",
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
