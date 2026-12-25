//! Differential tests: Rust stages and the whole engine vs the C reference.

mod common;

use common::{LENS, Rng, random_frame, realistic_blob};
use k4a::depth::calib::Blob;
use k4a::depth::mode::{MODULATION_FREQ_10KHZ, ModeInfo};
use k4a::depth::stages::{self, FilterParams, FilterScratch};
use k4a::depth::{DepthEngine, DepthOptions};
use k4a::proto::DepthMode;
use k4a_depth_ref::{self as c, RefEngine};

fn count_bit_diffs(a: &[f64], b: &[f64]) -> usize {
    a.iter().zip(b).filter(|(x, y)| x.to_bits() != y.to_bits()).count()
}

#[test]
fn demodulation_matches() {
    let mut r = Rng(5);
    for shift in [0u32, 2] {
        let gain = [r.d(0.9, 1.1), r.d(0.9, 1.1), r.d(0.9, 1.1)];
        let off = [r.d(-0.3, 0.3), r.d(-0.3, 0.3), r.d(-0.3, 0.3)];
        let ours = stages::demod_basis(&gain, &off, shift).unwrap();
        let mut theirs = c::kinect_demod_basis_t::default();
        assert_eq!(unsafe { c::kinect_demod_basis(gain.as_ptr(), off.as_ptr(), shift, &mut theirs) }, 0);
        assert_eq!((ours.r, ours.i), (theirs.r, theirs.i), "basis, shift {shift}");

        let n = 4096;
        let taps: Vec<Vec<i32>> = (0..3).map(|_| (0..n).map(|_| (r.next() as i32) >> 18).collect()).collect();
        let (mut or, mut oi) = (vec![0.0; n], vec![0.0; n]);
        stages::demodulate(&ours, [&taps[0], &taps[1], &taps[2]], &mut or, &mut oi);
        let (mut cr, mut ci) = (vec![0.0; n], vec![0.0; n]);
        unsafe {
            c::kinect_stage_demodulate(
                &theirs,
                taps[0].as_ptr(),
                taps[1].as_ptr(),
                taps[2].as_ptr(),
                n,
                cr.as_mut_ptr(),
                ci.as_mut_ptr(),
            );
        }
        assert_eq!(count_bit_diffs(&or, &cr) + count_bit_diffs(&oi, &ci), 0);
    }
    // Degenerate gains are rejected by both.
    assert!(stages::demod_basis(&[0.0; 3], &[0.0; 3], 0).is_err());
}

#[test]
fn unwrap_matches() {
    let mut r = Rng(9);
    let n = 20_000;
    let ph: Vec<Vec<f64>> = (0..3).map(|_| (0..n).map(|_| r.d(0.0, std::f64::consts::TAU)).collect()).collect();
    let mut ours = vec![0.0; n];
    stages::unwrap([&ph[0], &ph[1], &ph[2]], &MODULATION_FREQ_10KHZ, &mut ours).unwrap();
    let mut theirs = vec![0.0; n];
    unsafe {
        c::kinect_stage_unwrap(
            ph[0].as_ptr(),
            ph[1].as_ptr(),
            ph[2].as_ptr(),
            MODULATION_FREQ_10KHZ.as_ptr(),
            n,
            theirs.as_mut_ptr(),
        );
    }
    assert_eq!(count_bit_diffs(&ours, &theirs), 0);
    assert_eq!(stages::wrap_search_count(&MODULATION_FREQ_10KHZ), 6);
}

#[test]
fn unwrap_recovers_true_distance_from_consistent_phases() {
    // Phases generated from a known distance must unwrap back to it.
    for d_mm in [300.0, 757.0, 1234.5, 2500.0, 3860.0, 5460.0] {
        let ph: Vec<Vec<f64>> = MODULATION_FREQ_10KHZ
            .iter()
            .map(|&f| vec![(d_mm / stages::unambiguous_range_mm(f)).fract() * std::f64::consts::TAU])
            .collect();
        let mut out = [0.0];
        stages::unwrap([&ph[0], &ph[1], &ph[2]], &MODULATION_FREQ_10KHZ, &mut out).unwrap();
        assert!((out[0] - d_mm).abs() < 1e-6, "{d_mm} → {}", out[0]);
    }
}

#[test]
fn filter_matches() {
    let mut r = Rng(13);
    let (w, h) = (96u32, 80u32);
    let n = (w * h) as usize;
    // Smooth field with a step edge, plus noise, plus some zero-amplitude pixels.
    let phase: Vec<f64> = (0..n)
        .map(|k| {
            let x = (k % w as usize) as f64;
            (if x < 48.0 { 1.0 } else { 4.0 } + r.d(-0.2, 0.2)).rem_euclid(std::f64::consts::TAU)
        })
        .collect();
    let amp: Vec<f64> = (0..n).map(|_| if r.next().is_multiple_of(17) { 0.0 } else { r.d(0.0, 60.0) }).collect();
    for mode in [DepthMode::NfovUnbinned, DepthMode::WfovUnbinned] {
        let p = FilterParams::for_mode(mode).unwrap();
        let mut ours = phase.clone();
        let mut ours_inv = vec![0u8; n];
        stages::filter(&p, &mut ours, &amp, (w, h), Some(&mut ours_inv), &mut FilterScratch::default()).unwrap();

        let mut cp = c::kinect_filter_params_t::default();
        unsafe { c::kinect_filter_default_params(ModeInfo::of(mode).reference_index(), &mut cp) };
        assert_eq!((cp.window, cp.low_ab, cp.ab_scale), (p.window, p.low_ab, p.ab_scale));
        let mut theirs = vec![0.0; n];
        let mut theirs_inv = vec![0u8; n];
        let mut scratch = vec![0.0; 3 * n];
        unsafe {
            c::kinect_stage_filter(
                &cp,
                phase.as_ptr(),
                amp.as_ptr(),
                w,
                h,
                theirs.as_mut_ptr(),
                theirs_inv.as_mut_ptr(),
                scratch.as_mut_ptr(),
                scratch.len(),
            );
        }
        assert_eq!(count_bit_diffs(&ours, &theirs), 0, "{mode:?} phase");
        assert_eq!(ours_inv, theirs_inv, "{mode:?} edge mask");
        assert!(ours_inv.iter().any(|&v| v != 0), "step edge should be flagged");
    }
}

#[test]
fn lens_cos_map_matches() {
    let mut bb = common::BlobBuilder::new();
    bb.block(k4a::depth::calib::BLOCK_GEOMETRIC, 3, &common::geometric_block(&LENS).0);
    let g = Blob::new(&bb.bytes).unwrap().geometry().unwrap();
    let cg = k4a_depth_ref::calib::geometry(&bb.bytes).unwrap();
    assert_eq!(stages::lens_branch_limit_r2(&g).to_bits(), unsafe { c::kinect_lens_branch_limit_r2(&cg) }.to_bits());

    for mode in [DepthMode::NfovBinned, DepthMode::NfovUnbinned, DepthMode::WfovBinned, DepthMode::WfovUnbinned] {
        let info = ModeInfo::of(mode);
        let (ox, oy) = common::window_offset(&info);
        let ours = stages::lens_cos_map(&g, (ox as u32, oy as u32), info.grid_bin, (info.width, info.height)).unwrap();
        let mut theirs = vec![0.0; ours.len()];
        let rc = unsafe {
            c::kinect_lens_cos_map(
                &cg,
                ox as u32,
                oy as u32,
                info.grid_bin,
                info.width,
                info.height,
                theirs.as_mut_ptr(),
                theirs.len(),
            )
        };
        assert_eq!(rc, 0);
        assert_eq!(count_bit_diffs(&ours, &theirs), 0, "{mode:?}");
        // Centre pixel looks straight down the axis.
        let centre = ours[(info.height / 2 * info.width + info.width / 2) as usize];
        assert!(centre > 0.999, "{mode:?} centre cos {centre}");
    }
}

/// The headline test: identical blob + raw capture through both engines.
#[test]
fn whole_engine_matches_reference_for_every_mode() {
    for (i, mode) in DepthMode::ALL.into_iter().enumerate() {
        let info = ModeInfo::of(mode);
        let n = (info.width * info.height) as usize;
        let blob = if info.calibration_mode.is_some() { realistic_blob(&info, 100 + i as u64) } else { Vec::new() };
        let raw = random_frame(&info, 200 + i as u64);
        let tof = info.calibration_mode.is_some();

        // The C reference has no FOV mask and averages all three frequencies.
        let base = DepthOptions {
            enable_fov_mask: false,
            reference_compat: true,
            enable_confidence_mask: false,
            ..DepthOptions::default()
        };
        for opts in [base, DepthOptions { enable_filter: false, enable_edge_mask: false, ..base }] {
            let mut ours = DepthEngine::new(&blob, mode, opts).unwrap_or_else(|e| panic!("{mode:?}: {e}"));
            let mut theirs = RefEngine::new(&blob, info.reference_index(), opts.enable_filter, opts.enable_edge_mask)
                .unwrap_or_else(|e| panic!("{mode:?}: C create failed {e}"));

            let mut depth = vec![0u16; n];
            let mut ir = vec![0u16; n];
            let footer = ours.process(&raw, tof.then_some(&mut depth[..]), Some(&mut ir)).unwrap();
            let (cdepth, cir) = theirs.process(&raw, n, tof).unwrap();

            let ir_diff = ir.iter().zip(&cir).filter(|(a, b)| a != b).count();
            assert_eq!(ir_diff, 0, "{mode:?} {opts:?}: {ir_diff} IR pixels differ");
            if let Some(cd) = cdepth {
                let d_diff = depth.iter().zip(&cd).filter(|(a, b)| a != b).count();
                assert_eq!(d_diff, 0, "{mode:?} {opts:?}: {d_diff} depth pixels differ");
                assert!(depth.iter().any(|&d| d > 0), "{mode:?}: all-zero depth");
                assert_eq!(footer.center_of_exposure_ticks, 123_456_789);
            }
        }
    }
}
