//! Differential tests: Rust `wire` vs the vendored C reference, on random frames.

use k4a::depth::mode::{FRAME_FOOTER_BYTES, ModeInfo};
use k4a::depth::wire;
use k4a::proto::DepthMode;
use k4a_depth_ref::safe as cref;

mod common;
use common::random_frame;

#[test]
fn plane_offsets_samples_and_footer_match_reference() {
    for (seed, mode) in DepthMode::ALL.into_iter().enumerate() {
        let info = ModeInfo::of(mode);
        let raw = random_frame(&info, 0x9E37_79B9 + seed as u64);
        let mi = info.reference_index();

        for freq in 0..3 {
            for tap in 0..3 {
                let r = wire::plane_body(&info, &raw, freq, tap);
                let c = cref::frame_plane(mi, &raw, freq, tap);
                match (r, c) {
                    (Err(_), None) => continue, // both reject (e.g. passive IR beyond plane 0)
                    (Ok(body), Some((off, len))) => {
                        assert_eq!(body.as_ptr() as usize - raw.as_ptr() as usize, off, "{mode:?} f{freq} t{tap}");
                        assert_eq!(body.len(), len);
                        let ours = match info.wire_format {
                            k4a::depth::WireFormat::E12 => wire::decode_e12(body).unwrap(),
                            k4a::depth::WireFormat::E8Dpcm => wire::decode_e8_dpcm(body, info.sensor_width).unwrap(),
                        };
                        let theirs = match info.wire_format {
                            k4a::depth::WireFormat::E12 => cref::decode_e12(body).unwrap(),
                            k4a::depth::WireFormat::E8Dpcm => cref::decode_e8(body, info.sensor_width).unwrap(),
                        };
                        assert!(ours.samples == theirs.0, "{mode:?} f{freq} t{tap}: samples differ");
                        assert!(ours.saturated == theirs.1, "{mode:?} f{freq} t{tap}: saturation differs");
                    }
                    (r, c) => panic!("{mode:?} f{freq} t{tap}: rust {r:?} vs C {c:?} disagree on validity"),
                }
            }
        }

        let ft = wire::footer(&info, &raw).unwrap();
        let ct = cref::frame_temps(mi, &raw).unwrap();
        assert_eq!(ft.sensor_temp_c as f64, ct.sensor_temp_c);
        assert_eq!(ft.laser_temp0_c as f64, ct.laser_temp0_c);
        assert_eq!(ft.laser_temp1_c as f64, ct.laser_temp1_c);
    }
}

#[test]
fn footer_without_magic_is_rejected_by_both() {
    let info = ModeInfo::of(DepthMode::NfovUnbinned);
    let mut raw = random_frame(&info, 7);
    raw[info.raw_frame_bytes - FRAME_FOOTER_BYTES] = b'X';
    assert!(wire::footer(&info, &raw).is_err());
    assert!(cref::frame_temps(info.reference_index(), &raw).is_none());
}

#[test]
fn short_frames_are_rejected_by_both() {
    let info = ModeInfo::of(DepthMode::WfovBinned);
    let raw = random_frame(&info, 3);
    let short = &raw[..info.raw_frame_bytes - 1];
    assert!(wire::plane_body(&info, short, 0, 0).is_err());
    assert!(cref::frame_plane(info.reference_index(), short, 0, 0).is_none());
}

#[test]
fn bin_2x2_matches_reference() {
    let info = ModeInfo::of(DepthMode::NfovBinned);
    let raw = random_frame(&info, 11);
    let body = wire::plane_body(&info, &raw, 1, 2).unwrap();
    let mut p = wire::decode_e12(body).unwrap();
    p.samples.truncate(info.sensor_pixels());
    p.saturated.truncate(info.sensor_pixels());
    let ours = wire::bin_2x2(&p, info.sensor_width, info.sensor_height).unwrap();
    let theirs = cref::bin_2x2(&p.samples, &p.saturated, info.sensor_width, info.sensor_height).unwrap();
    assert!(ours.samples == theirs.0);
    assert!(ours.saturated == theirs.1);
    assert_eq!(ours.samples.len(), (info.width * info.height) as usize);

    // decode_plane applies the same binning end-to-end.
    let via = wire::decode_plane(&info, &raw, 1, 2).unwrap();
    assert!(via == ours);
}

#[test]
fn every_11bit_and_8bit_code_matches_reference() {
    // Exhaustive: all 2048 11-bit codes (via E12 lane 0) and all 256 bytes (via E8 row 0).
    for code in 0u32..2048 {
        let w0 = code >> 4; // lane 0 high 8 bits (bits 10:4 + sign land in byte 0)
        let w1 = (code & 0xf) << 8; // lane 0 low nibble
        let mut g = [0u8; 8];
        g[..4].copy_from_slice(&w0.to_le_bytes());
        g[4..].copy_from_slice(&w1.to_le_bytes());
        let ours = wire::decode_e12(&g).unwrap();
        let theirs = cref::decode_e12(&g).unwrap();
        assert_eq!(ours.samples, theirs.0, "code {code}");
        assert_eq!(ours.saturated, theirs.1, "code {code}");
    }
    let all: Vec<u8> = (0..=255).collect();
    let ours = wire::decode_e8_dpcm(&all, 256).unwrap();
    let theirs = cref::decode_e8(&all, 256).unwrap();
    assert_eq!(ours.samples, theirs.0);
    assert_eq!(ours.saturated, theirs.1);
}
