//! Stream the IMU for a few seconds and report rate + latest values.
//!
//! `cargo run --example imu [-- <seconds>]`

use k4a::Device;
use std::time::{Duration, Instant};

fn run() -> Result<(), Box<dyn std::error::Error>> {
    env_logger::init();
    let secs: u64 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(5);

    let dev = Device::open(0)?;
    let mut imu = dev.start_imu()?;
    let start = Instant::now();
    let (mut n, mut last_print, mut first_ts) = (0u64, Instant::now(), None);

    while start.elapsed() < Duration::from_secs(secs) {
        let Some(s) = imu.next(Duration::from_secs(1))? else {
            println!("timeout waiting for IMU data");
            continue;
        };
        n += 1;
        let t0 = *first_ts.get_or_insert(s.accel_timestamp_usec);
        if last_print.elapsed() >= Duration::from_millis(500) {
            last_print = Instant::now();
            let g = s.accel.iter().map(|a| a * a).sum::<f32>().sqrt();
            println!(
                "t={:>8.3}s  {:5.1}°C  acc [{:+7.3} {:+7.3} {:+7.3}] |a|={:.3} m/s²  gyro [{:+7.4} {:+7.4} {:+7.4}] rad/s",
                (s.accel_timestamp_usec - t0) as f64 / 1e6,
                s.temperature,
                s.accel[0],
                s.accel[1],
                s.accel[2],
                g,
                s.gyro[0],
                s.gyro[1],
                s.gyro[2]
            );
        }
    }
    let st = imu.stats();
    println!(
        "{n} samples in {:.1}s ({:.0} Hz); packets {} dropped {} errors {}",
        start.elapsed().as_secs_f64(),
        n as f64 / start.elapsed().as_secs_f64(),
        st.completed.load(std::sync::atomic::Ordering::Relaxed),
        st.dropped_backpressure.load(std::sync::atomic::Ordering::Relaxed),
        st.errors.load(std::sync::atomic::Ordering::Relaxed),
    );
    imu.stop()?;
    Ok(())
}

fn main() {
    // Print errors with Display (main's `Result` would use Debug and hide the message).
    if let Err(e) = run() {
        eprintln!("error: {e}");
        std::process::exit(1);
    }
}
