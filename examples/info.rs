//! List attached Kinects and print identity, firmware and calibration.
//!
//! `cargo run --example info [-- --json] [-- --save-calibration FILE]`
//!
//! `--json` prints the raw calibration JSON; `--save-calibration FILE` writes the
//! first device's calibration JSON to FILE (e.g. for `K4A_CALIBRATION_JSON`).

use k4a::Device;

fn run() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let args: Vec<String> = std::env::args().skip(1).collect();
    let dump_json = args.iter().any(|a| a == "--json");
    let save_to = args
        .iter()
        .position(|a| a == "--save-calibration")
        .map(|i| args.get(i + 1).cloned().ok_or("--save-calibration needs a file name"));
    let save_to = save_to.transpose()?;

    let list = Device::list()?;
    println!("{} Azure Kinect(s) found", list.len());
    for (i, info) in list.into_iter().enumerate() {
        println!(
            "\n[{i}] depth {:?} (speed {:?}), color/IMU {}",
            info.depth.id(),
            info.depth.speed(),
            info.color.as_ref().map_or("NOT PAIRED".into(), |c| format!("{:?}", c.id()))
        );
        let dev = Device::open_info(info)?;
        let fw = dev.firmware();
        println!("  serial        {}", dev.serial_number());
        println!("  firmware      rgb {}  depth {}  audio {}", fw.rgb, fw.depth, fw.audio);
        println!(
            "  depth sensor  cfg {}.{}  build {}  signature {}",
            fw.depth_sensor_cfg.0,
            fw.depth_sensor_cfg.1,
            if fw.build_config == 0 { "release" } else { "debug" },
            ["msft", "test", "unsigned"].get(fw.signature_type as usize).unwrap_or(&"?")
        );
        if let Some(c) = dev.color_mcu() {
            match c.jack_state() {
                Ok(j) => println!("  sync jacks    in {}  out {}", j.sync_in_connected, j.sync_out_connected),
                Err(e) => println!("  sync jacks    error: {e}"),
            }
        }

        let cal = dev.calibration()?;
        for (name, cam) in [("depth", &cal.depth), ("color", &cal.color)] {
            let p = &cam.intrinsics;
            println!(
                "  {name:<6} {}x{} {:?}  fx {:.4} fy {:.4} cx {:.4} cy {:.4}  t(mm) {:?}",
                cam.width, cam.height, cam.model, p.fx, p.fy, p.cx, p.cy, cam.extrinsics.translation_mm
            );
        }
        println!("  calibration JSON {} bytes", dev.calibration_json().len());
        if dump_json {
            println!("{}", String::from_utf8_lossy(dev.calibration_json()));
        }
        if let (0, Some(path)) = (i, &save_to) {
            std::fs::write(path, dev.calibration_json())?;
            println!("  saved calibration JSON to {path}");
        }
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
