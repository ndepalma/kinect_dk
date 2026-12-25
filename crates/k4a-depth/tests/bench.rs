//! `cargo test -p k4a-depth --release --test bench -- --ignored --nocapture`

mod common;

use common::{random_frame, realistic_blob};
use k4a_depth::mode::ModeInfo;
use k4a_depth::{DepthEngine, DepthOptions};
use k4a_proto::DepthMode;
use std::time::Instant;

#[test]
#[ignore]
fn per_frame_cost() {
    for mode in [
        DepthMode::NfovBinned,
        DepthMode::NfovUnbinned,
        DepthMode::WfovBinned,
        DepthMode::WfovUnbinned,
        DepthMode::PassiveIr,
    ] {
        let info = ModeInfo::of(mode);
        let blob = if info.calibration_mode.is_some() { realistic_blob(&info, 1) } else { Vec::new() };
        let raw = random_frame(&info, 2);
        let t = Instant::now();
        let mut e = DepthEngine::new(&blob, mode, DepthOptions::default()).unwrap();
        let create = t.elapsed();
        let n = e.pixel_count();
        let (mut d, mut ir) = (vec![0u16; n], vec![0u16; n]);
        let tof = info.calibration_mode.is_some();
        let iters = 5;
        let t = Instant::now();
        for _ in 0..iters {
            e.process(&raw, tof.then_some(&mut d[..]), Some(&mut ir)).unwrap();
        }
        let per = t.elapsed() / iters;
        println!("{mode:?}: create {create:?}, process {per:?}/frame ({:.1} fps)", 1.0 / per.as_secs_f64());
    }
}

#[test]
#[ignore]
fn stage_breakdown_nfov_unbinned() {
    use k4a_depth::calib::Blob;
    use k4a_depth::mode::MODULATION_FREQ_10KHZ;
    use k4a_depth::stages::{self, FilterParams, FilterScratch};
    use k4a_depth::wire;
    let mode = DepthMode::NfovUnbinned;
    let info = ModeInfo::of(mode);
    let blob = realistic_blob(&info, 1);
    let raw = random_frame(&info, 2);
    let b = Blob::new(&blob).unwrap();
    let n = (info.width * info.height) as usize;
    let dims = (info.width, info.height);
    let time = |name: &str, f: &mut dyn FnMut()| {
        let t = Instant::now();
        for _ in 0..5 {
            f();
        }
        println!("  {name:<28} {:?}", t.elapsed() / 5);
    };
    let mut planes = Vec::new();
    time("decode 9 planes", &mut || {
        planes = (0..9).map(|i| wire::decode_plane(&info, &raw, i / 3, i % 3).unwrap()).collect();
    });
    let footer = wire::footer(&info, &raw).unwrap();
    let basis = stages::demod_basis(&[1.0, 1.0, 1.0], &[0.0, 0.1, 0.2], 0).unwrap();
    let (mut r, mut im) = (vec![0.0; n], vec![0.0; n]);
    time("demodulate x3", &mut || {
        for f in 0..3 {
            stages::demodulate(
                &basis,
                [&planes[f * 3].samples, &planes[f * 3 + 1].samples, &planes[f * 3 + 2].samples],
                &mut r,
                &mut im,
            );
        }
    });
    let sp = b.spatial_temp(4, 0).unwrap();
    let p0 = b.p0_table(4, 0).unwrap().phase_rad;
    let (mut ph, mut amp) = (vec![0.0; n], vec![0.0; n]);
    time("calibrate x3", &mut || {
        for _ in 0..3 {
            stages::calibrate(&sp, &p0, footer.sensor_temp_c as f64, dims, &r, &im, &mut ph, &mut amp).unwrap();
        }
    });
    let fp = FilterParams::for_mode(mode).unwrap();
    let mut sc = FilterScratch::default();
    let mut inv = vec![0u8; n];
    let ph0 = ph.clone();
    time("filter x3", &mut || {
        for _ in 0..3 {
            ph.copy_from_slice(&ph0);
            stages::filter(&fp, &mut ph, &amp, dims, Some(&mut inv), &mut sc).unwrap();
        }
    });
    let mut out = vec![0.0; n];
    time("unwrap", &mut || stages::unwrap([&ph, &ph0, &ph], &MODULATION_FREQ_10KHZ, &mut out).unwrap());
}
