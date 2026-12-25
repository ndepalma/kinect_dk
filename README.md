# kinect_dk_rust

A pure-Rust SDK for the **Azure Kinect DK** depth camera. It talks to the device over USB
with [`nusb`](https://crates.io/crates/nusb) and decodes depth with its own engine. It
needs no libk4a, no libusb, no ROS and no Microsoft depth engine, so it also runs on
macOS, including Apple Silicon, where Microsoft never shipped one.

The Azure Kinect computes depth on the host: the camera sends raw time-of-flight phase
captures, and the SDK turns them into depth and IR images. `k4a-depth` does that on the
CPU, fast enough on a recent Mac for every mode at the camera's full frame rate
(see [Benchmarks](#benchmarks)).

> Not affiliated with or endorsed by Microsoft. "Azure Kinect" is a Microsoft trademark.

## Features

| Area | Crate | Status |
|---|---|---|
| Device discovery, serial, firmware versions | `k4a-usb`, `k4a` | ✅ tested on hardware (macOS) |
| Factory calibration (intrinsics, extrinsics, IMU) | `k4a-calib` | ✅ |
| IMU streaming (accelerometer, gyroscope) | `k4a` | ✅ |
| Raw depth capture, all 5 modes, 5/15/30 fps | `k4a-usb`, `k4a` | ✅ tested on hardware, no dropped frames |
| Depth engine: raw → depth (mm) + IR | `k4a-depth` | ✅ bit-identical to its C reference; accuracy vs. Microsoft's engine [pending](#accuracy-vs-microsofts-depth-engine) |
| Camera model, unprojection, point clouds | `k4a-transform` | ✅ port of libk4a's transformation code |
| Color camera, depth↔color registration, capture sync | | not yet |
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
- The Kinect's own power supply.
- To run the tests: a C compiler, because they build a C reference implementation
  (see [Verification](#verification)).

## Building

```sh
git clone <repository-url> kinect_dk_rust
cd kinect_dk_rust
cargo build --release
cargo test --workspace
```

The crates are not on crates.io yet. To use the library from another project, depend on
it by path or git:

```toml
[dependencies]
k4a = { git = "<repository-url>" }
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
cargo run --release -p k4a-usb --example descriptors              # USB speed and interfaces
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
driver is needed. The color camera is a standard UVC device owned by macOS's camera
service; reading it with device timestamps will need root (not implemented yet).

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

## Crates

| Crate | Purpose |
|---|---|
| `k4a` | High-level API: `Device`, depth and IMU streams, examples |
| `k4a-proto` | Wire protocol types and parsing, no I/O |
| `k4a-calib` | Factory calibration JSON |
| `k4a-usb` | USB transport over `nusb`: commands, bulk streaming, the two microcontrollers |
| `k4a-depth` | Depth engine: unpacking, calibration, filtering, phase unwrapping, lens model |
| `k4a-transform` | Mode-specific intrinsics, project/unproject, point clouds |
| `k4a-depth-ref` | Test-only: builds the vendored C reference for differential tests |
| `k4a-depth-msft` | Optional: loads Microsoft's proprietary depth engine for comparison |

## Verification

The depth engine is a Rust port of the MIT-licensed clean-room decoder from
[azure-kinect-macos](https://github.com/DarianPiro/azure-kinect-macos). Its C source is
vendored in `third_party/` and built only by the tests. The tests feed both versions the
same inputs and require **bit-identical** output, from the unpacking of every 11-bit and
8-bit sample, through each stage, to the whole engine in all five modes.

That proves the port is faithful to the C decoder. Whether the decoder matches Microsoft's
engine is measured separately with `k4a-depth-msft`, which runs Microsoft's
`libdepthengine` (x86_64/arm64 Linux, or Windows, with an OpenGL 4.4 driver) on the same
raw captures:

```sh
cargo run --release -p k4a-depth-msft --example compare -- dumps/nfov nfov /path/to/libdepthengine.so.2.0
```

Microsoft's engine is not included and is under Microsoft's own license.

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

Time for `k4a-depth` to turn one raw frame into depth and IR, release build. These are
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

*Pending:* `k4a-depth` against Microsoft's `libdepthengine` on an NVIDIA GPU, on the same
raw captures.

| Mode | Valid-pixel agreement | Median \|Δdepth\| | p90 | p99 | IR ratio (ours / Microsoft) | Target |
|---|---|---|---|---|---|---|
| NFOV 2×2 | — | — | — | — | — | ≥ 97 %, ≤ 1 mm |
| NFOV unbinned | — | — | — | — | — | ≥ 97 %, ≤ 1 mm |
| WFOV 2×2 | — | — | — | — | — | ≥ 97 %, ≤ 3 mm |
| WFOV unbinned | — | — | — | — | — | ≥ 97 %, ≤ 3 mm |
| Passive IR | n/a | n/a | n/a | n/a | — | |

### Reproducing

```sh
cargo test -p k4a-depth --release --test bench -- --ignored --nocapture --test-threads=1 per_frame_cost
cargo run --release --example decode -- dumps/nfov nfov
```

Set `RAYON_NUM_THREADS` to limit the number of cores.
