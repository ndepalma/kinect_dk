# kinect_dk

A pure-Rust SDK for the **Azure Kinect DK** depth camera. It talks to the device over USB
with [`nusb`](https://crates.io/crates/nusb) and decodes depth with its own engine. It
needs no libk4a, no libusb, no ROS and no Microsoft depth engine, so it also runs on
macOS, including Apple Silicon, where Microsoft never shipped one.

The Azure Kinect computes depth on the host: the camera sends raw time-of-flight phase
captures, and the SDK turns them into depth and IR images. `k4a::depth` does that on the
CPU, fast enough on a recent Mac for every mode at the camera's full frame rate
(see [Benchmarks](#benchmarks)).

To see it working with your camera, install the [live viewer](#live-viewer):
`cargo install k4a --features viewer`, then run `k4a-viewer`.

> Not affiliated with or endorsed by Microsoft. "Azure Kinect" is a Microsoft trademark.

## Features

| Area | Module | Status |
|---|---|---|
| Device discovery, serial, firmware versions | `k4a::usb`, `k4a` | ✅ tested on hardware (macOS) |
| Factory calibration (intrinsics, extrinsics, IMU) | `k4a::calib` | ✅ |
| IMU streaming (accelerometer, gyroscope) | `k4a` | ✅ |
| Raw depth capture, all 5 modes, 5/15/30 fps | `k4a::usb`, `k4a` | ✅ tested on hardware, no dropped frames |
| Depth engine: raw → depth (mm) + IR | `k4a::depth` | ✅ IR identical to Microsoft's engine; depth within Microsoft's own frame-to-frame noise ([accuracy](#accuracy-vs-microsofts-depth-engine)) |
| Camera model, unprojection, point clouds | `k4a::transform` | ✅ port of libk4a's transformation code |
| Depth↔color point conversions (all depth modes × color resolutions) | `k4a::transform::Transformation` | ✅ bit-identical to libk4a ([verification](#verification)) |
| Live depth + IR + color viewer, with a depth-fade mode | `k4a-viewer` binary (feature `viewer`) | ✅ tested on hardware (macOS) |
| Color camera: all 6 resolutions (720p to 4096×3072), 5/15/30 fps | `k4a::color` (feature `color`) | ✅ macOS (AVFoundation), tested on hardware; other platforms not yet. Running alongside depth fails on ASMedia USB controllers ([details](#requirements)) |
| Color image → depth camera (each depth pixel gets its color) | `Transformation::color_image_to_depth_camera` | ✅ bit-identical to libk4a; tested on hardware |
| Depth image → color camera, with IR or other per-pixel data carried along | `Transformation::depth_image_to_color_camera[_custom]` | ✅ bit-identical to libk4a's CPU path; tested on hardware |
| Capture sync (pairing depth and color frames by time) | | not yet |
| GPU depth backend, MKV recording | | not yet |

### Platforms

| Platform | Status |
|---|---|
| macOS on Apple Silicon | Tested with a device |
| Linux x86_64 / aarch64 / armv7 | Expected to work (`nusb` + usbfs); not yet tested with a device |
| Windows | Untested |

## Requirements

- **Rust 1.88** or newer (`rustup` recommended).
- **A USB 3 (SuperSpeed) connection.** Over USB 2 the Kinect exposes only a webcam
  fallback without its command interface, and opening it fails with
  `NotSuperSpeed`. Avoid USB 2 hubs, extension cables and USB-A→C adapters.
- **For color and depth together, avoid ASMedia USB controllers.** Microsoft lists
  them as a [known issue](https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/troubleshooting).
  On one, color runs at full rate on its own but stops for good within a second of
  depth starting, even at the lightest depth mode; depth itself is unaffected. **On a
  Mac Studio the USB-A ports are on an ASMedia controller, so use a USB-C port**, with
  a cable that carries USB 3 data. On the Mac Studio's USB-C ports, with or without a
  USB 3 hub, 4096×3072 color at 15 fps ran alongside the heaviest depth mode with no
  dropped frames. To see which controller a port uses, run
  `system_profiler SPUSBHostDataType`: ASMedia shows `PCI Vendor ID: 0x1b21`.
- The Kinect's own power supply.
- To run the tests: a C compiler, because they build a C reference implementation
  (see [Verification](#verification)).

## Live viewer

A small window for checking that a camera works: depth, IR and color side by side.
It is optional and not built unless you ask for it:

```sh
cargo install k4a --features viewer
k4a-viewer                  # NFOV unbinned at 30 fps, color at 720p
k4a-viewer wfov             # modes: nfov (default), nfov2x2, wfov, wfov2x2, pir
k4a-viewer nfov 15          # optional frame rate: 5, 15 or 30
k4a-viewer --color 2160p    # color resolution: 720p (default) up to 3072p
k4a-viewer --no-color       # depth and IR only
k4a-viewer --fade           # start with the depth fade on (see below)
```

- **Depth** is coloured over the mode's operating range: red is near, blue is far, black
  means no reading.
- **Hover** over the depth or IR image to read the depth in metres at that pixel in the
  title bar, along with the frame rates, decode time and sensor temperature.
- **Color** is shown on macOS; the first run asks for camera permission. Elsewhere the
  viewer shows depth and IR only.
- **F** toggles the **depth fade**: the color image keeps its full brightness up close and
  fades to black with distance (and where there is no depth), like a light that only
  reaches nearby things. It renders the depth from the color camera's viewpoint
  (`Transformation::depth_image_to_color_camera`) to dim each color pixel. **[** and **]**
  move the distance where it reaches black (2.5 m to start); hovering over the color image
  then shows its depth too.
- **Esc** or closing the window quits.

It uses [`minifb`](https://crates.io/crates/minifb): 3 crates in total on macOS and 6 on
Linux, counting `minifb` itself. On Linux it needs an X11 session or XWayland; so far it
is tested only on macOS. From a checkout, run it with
`cargo run --release --features viewer --bin k4a-viewer`.

## Using the library

```toml
[dependencies]
k4a = "0.1"
```

### Cargo features

| Feature | Default | Adds |
|---|---|---|
| `usb` | on | Device access over USB (via `nusb`): `Device`, depth and IMU streams |
| `color` | off | Color camera capture, `Device::start_color` (macOS via AVFoundation; other platforms return an error for now); turns on `usb` |
| `viewer` | off | The `k4a-viewer` binary (via `minifb`); turns on `color` |

Library users never build the viewer or its dependencies; it only exists for
`cargo install k4a --features viewer`. To use only the depth engine, calibration parsing
and transforms, for example to decode frames recorded on another machine, turn off the
defaults and skip the USB stack:

```toml
[dependencies]
k4a = { version = "0.1", default-features = false }
```

## Building from source

```sh
git clone https://github.com/ndepalma/kinect_dk kinect_dk
cd kinect_dk
cargo build --release
cargo test --workspace
```

## Quick start

```rust
use k4a::{DepthConfig, DepthMode, Device, Fps, XyTable};
use std::time::Duration;

fn main() -> Result<(), k4a::Error> {
    let dev = Device::open(0)?;
    println!("serial {}", dev.serial_number());

    let mode = DepthMode::NfovUnbinned;
    let table = XyTable::for_depth_mode(&dev.calibration()?.depth, mode)?;
    let mut stream = dev.start_depth(DepthConfig::new(mode, Fps::F30))?;

    if let Some(cap) = stream.next(Duration::from_secs(2))? {
        let depth = cap.depth_mm.expect("ToF modes have depth");
        let points = table.points(&depth)?; // (pixel index, [x, y, z] in mm)
        println!("{} points, sensor {:.1} °C", points.len(), cap.sensor_temp_c);
    }
    Ok(())
}
```

## Examples

With a Kinect connected:

```sh
cargo run --release --example info                                # serial, firmware, calibration
cargo run --release --example imu -- 5                            # IMU samples for 5 s
cargo run --release --example depth -- nfov 30 60 out/            # 60 decoded depth + IR frames → PGM
cargo run --release --example pointcloud -- --live nfov           # one frame → pointcloud.ply
cargo run --release --example raw_dump -- nfov 30 30 dumps/nfov   # raw frames + calibration
cargo run --release --example descriptors                         # USB speed and interfaces
cargo run --release --features color --example color -- 1080p 30 60 frame.bmp  # color → BMP
cargo run --release --features color --example registration -- nfov 720p out/  # depth ↔ color registration → BMPs
```

Without a device, from a `raw_dump` folder:

```sh
cargo run --release --example decode -- dumps/nfov nfov           # depth + IR → PGM
cargo run --release --example pointcloud -- dumps/nfov nfov 10    # frame 10 → PLY
```

Modes: `nfov2x2`, `nfov`, `wfov2x2`, `wfov` (15 fps max) and `pir` (passive IR).
Point clouds are in millimetres in the depth camera's frame (+x right, +y down,
+z forward) and open in MeshLab, CloudCompare or Blender.

## Platform notes

### macOS

Depth and IMU use vendor-specific USB interfaces that macOS does not claim, so no root or
driver is needed. The color camera is a standard UVC webcam owned by macOS's camera
service, so `k4a` reads it through AVFoundation (feature `color`). The first time, macOS
asks for camera permission for the app running your program (Terminal, VS Code, ...);
it can be changed later in System Settings > Privacy & Security > Camera.

AVFoundation does not pass on the camera's own per-frame timestamps, so color frames
carry a host-clock capture time (`ColorFrame::host_time`) rather than a device timestamp.

Color capture is the crate's only `unsafe` code (calls into Apple's frameworks), confined
to one module; everything else denies `unsafe`.

### Linux

Give your user access to the device with a udev rule, for example
`/etc/udev/rules.d/99-k4a.rules`:

```
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="097[a-e]", MODE="0666"
```

Then run `sudo udevadm control --reload-rules && sudo udevadm trigger`, and replug the device.

usbfs limits memory for in-flight USB transfers to 16 MB by default, about three NFOV
frames. For the larger modes or high frame rates, raise it:

```sh
echo 1000 | sudo tee /sys/module/usbcore/parameters/usbfs_memory_mb
export K4A_MAX_LIBUSB_POOL=60000000   # bytes of transfers kept in flight (default 10 MB on Linux)
```

## Layout

Everything ships as one crate, `k4a`. The top level holds the high-level API (`Device`,
depth and IMU streams); the layers underneath are public modules:

| Module | Purpose |
|---|---|
| `k4a::proto` | Wire protocol types and parsing, no I/O |
| `k4a::calib` | Factory calibration JSON |
| `k4a::color` | Color resolutions and frames; capture via AVFoundation on macOS (feature `color`, the only module with `unsafe`) |
| `k4a::usb` | USB transport over `nusb`: commands, bulk streaming, the two microcontrollers (feature `usb`) |
| `k4a::depth` | Depth engine: unpacking, calibration, filtering, phase unwrapping, lens model |
| `k4a::transform` | Mode-specific intrinsics, project/unproject, point clouds, depth↔color registration |

The viewer is `src/bin/k4a-viewer.rs`.

Three helper crates under `dev/` are part of the workspace but never published:

| Crate | Purpose |
|---|---|
| `dev/k4a-depth-ref` | Test-only: builds the vendored C reference for differential tests |
| `dev/k4a-transform-ref` | Test-only: builds libk4a's vendored CPU transformation code for differential tests |
| `dev/k4a-depth-msft` | Comparison-only: loads Microsoft's proprietary depth engine |

## Verification

The depth engine started as a Rust port of the MIT-licensed clean-room decoder from
[azure-kinect-macos](https://github.com/DarianPiro/azure-kinect-macos). Its C source is
vendored in `third_party/` and built only by the tests. The tests feed both versions the
same inputs and require **bit-identical** output, from the unpacking of every 11-bit and
8-bit sample, through each stage, to the whole engine in all five modes.

Comparing against Microsoft's engine on real captures then showed four places where the
C decoder differs from Microsoft. `k4a::depth` follows Microsoft in all four by default:

| Difference | What Microsoft does |
|---|---|
| Field of view | Outputs nothing outside a per-mode mask stored in the device calibration (the NFOV hexagon, the WFOV circle) |
| Depth | Uses only the 198 and 189 MHz frequencies for distance; 54 MHz only picks the wrap |
| IR | Normalises all three frequencies' amplitudes by frequency 0's demodulation scale, × 2/3 |
| Confidence | Drops pixels whose high frequencies disagree, whose signal is too weak, or that stand out from their neighbours |

The bit-identical tests run with these turned off (a hidden `reference_compat` option).
Accuracy against Microsoft is measured with `k4a-depth-msft`, which runs Microsoft's
`libdepthengine` (x86_64/arm64 Linux, or Windows, with an OpenGL 4.4 driver) on the same
raw captures:

```sh
cargo run --release -p k4a-depth-msft --example compare -- dumps/nfov nfov /path/to/libdepthengine.so.2.0
```

Microsoft's engine is not included and is under Microsoft's own license.

`k4a::transform` is checked the same way against libk4a's own CPU transformation code
(vendored in `third_party/Azure-Kinect-Sensor-SDK`): mode-specific intrinsics,
depth↔color extrinsics, every point conversion, and both image mappings (color → depth,
and depth → color with 8- and 16-bit custom images) must be bit-identical, for every depth
mode and color resolution. libk4a's default depth → color path runs on the GPU through
Microsoft's closed depth engine; the open CPU path in `rgbz.c` is the reference here. To
include your own device's calibration:

```sh
cargo run --example info -- --save-calibration my_calibration.json
K4A_CALIBRATION_JSON=my_calibration.json cargo test --test diff_transform
```

## Contributing

Issues and pull requests are welcome. Before submitting:

```sh
cargo fmt --all
cargo clippy --workspace --all-targets
cargo test --workspace
```

## License

MIT, see [LICENSE](LICENSE). Code ported from the Azure Kinect Sensor SDK and from
azure-kinect-macos keeps their MIT notices in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Benchmarks

Measured on two machines:

- **Mac mini:** Apple M4, 10 cores (4 performance + 6 efficiency).
- **Mac Studio:** Apple M5 Max, 18 cores (6 Super + 12 Performance), 64 GB.

### Depth decoding (CPU, all cores)

Time for `k4a::depth` to turn one raw frame into depth and IR, release build. These are
synthetic frames; real captures decode about as fast or faster.

| Mode | Resolution | Camera max | Mac mini (M4) | Mac Studio (M5 Max) |
|---|---|---|---|---|
| NFOV 2×2 | 320×288 | 30 fps | 17.2 ms (58 fps) | 8.9 ms (112 fps) |
| NFOV unbinned | 640×576 | 30 fps | 41.1 ms (24 fps) ❌ | 18.3 ms (55 fps) |
| WFOV 2×2 | 512×512 | 30 fps | 28.6 ms (35 fps) | 13.6 ms (73 fps) |
| WFOV unbinned | 1024×1024 | 15 fps | 124 ms (8 fps) ❌ | 46.7 ms (21 fps) |
| Passive IR | 1024×1024 | 30 fps | 4.2 ms (240 fps) | 3.5 ms (282 fps) |

❌ = slower than the camera's frame rate. On the Mac Studio every mode keeps up with the
camera. On real captures from the Mac Studio, decoding took 8.0, 18.4, 12.7, 42.8 and
1.7 ms per frame for the five modes respectively.

About 70% of the decode time is the bilateral phase filter. `DepthOptions { enable_filter:
false, .. }` makes decoding about 3× faster at the cost of noisier depth.

### Capture (Mac Studio)

All five modes were captured for 30 frames at the camera's maximum rate. The camera's own
timestamps (in each frame's footer) show every frame arriving exactly one frame period
apart (33.33 ms, or 66.67 ms for WFOV unbinned), with no gaps or duplicates.

### Accuracy vs. Microsoft's depth engine

`k4a::depth` and Microsoft's `libdepthengine` 2.1.3 decoded the same 30 raw frames per
mode, captured on the Mac Studio. Microsoft's engine ran on x86_64 Ubuntu 24.04 under
Mesa's CPU OpenGL renderer (llvmpipe). A GPU driver may differ from it in floating-point
rounding; that has not been measured.

Depth differences are measured over pixels both engines consider valid.

| Mode | Valid-pixel agreement | Median \|Δdepth\| | p90 | p99 | IR pixels identical | Microsoft vs. itself, next frame |
|---|---|---|---|---|---|---|
| NFOV 2×2 | 95.7 % | 2 mm | 4 mm | 9 mm | ≥ 99.99 % | 95.8 %, 2 mm |
| NFOV unbinned | 94.1 % | 2 mm | 5 mm | 19 mm | ≥ 99.99 % | 93.6 %, 4 mm |
| WFOV 2×2 | 94.9 % | 4 mm | 7 mm | 15 mm | ≥ 99.99 % | 93.8 %, 7 mm |
| WFOV unbinned | 94.5 % | 4 mm | 7 mm | 14 mm | ≥ 99.99 % | 92.8 %, 9 mm |
| Passive IR | n/a | n/a | n/a | n/a | 100 % | n/a |

The last column is the yardstick. Even on a static scene, Microsoft's own output changes
from frame to frame: noisy pixels switch between valid and invalid, and depth moves by a
few millimetres. In every mode `k4a::depth` differs from Microsoft by about as much as
Microsoft differs from itself, or less.

The median signed difference is 0 mm in every mode, so there is no bias, only per-pixel
noise. The scene was not perfectly still in later frames, which inflates the yardstick.
On the steadiest stretch (frames 1–9), Microsoft agrees with itself on 96.6 % of NFOV 2×2
pixels, 0.8 points more than `k4a::depth` agrees with it. In the other modes, and for depth
in every mode, `k4a::depth` stays at or within Microsoft's own frame-to-frame variation on
those frames too.

### Reproducing

```sh
cargo test --release --test bench -- --ignored --nocapture --test-threads=1 per_frame_cost
cargo run --release --example decode -- dumps/nfov nfov
```

Set `RAYON_NUM_THREADS` to limit the number of cores.
