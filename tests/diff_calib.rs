//! Differential tests: Rust `calib` vs the C reference on synthetic blobs.

use k4a::depth::calib::{self, Blob};
use k4a_depth_ref::calib as cref;

mod common;
use common::{BlobBuilder, Body, Rng};

fn geometric(r: &mut Rng) -> Body {
    let mut b = Body::new(96);
    b.u16(0x18, 1024).u16(0x1a, 1024);
    b.f32(0x28, r.f(500.0, 520.0)).f32(0x2c, r.f(500.0, 520.0));
    for i in 2..14 {
        b.f32(0x28 + i * 4, r.f(-1.0, 1.0));
    }
    b
}

fn global(r: &mut Rng, mode: u8, freq: u8, capture: u8) -> Body {
    let mut b = Body::new(96);
    b.u8(0x18, mode).u8(0x19, freq).u8(0x1a, capture);
    for i in 0..8 {
        b.f32(0x20 + i * 4, r.f(-2.0, 2.0)).f32(0x40 + i * 4, r.f(-2.0, 2.0));
    }
    b
}

fn spatial(r: &mut Rng, mode: u8, freq: u8, n_cols: u16) -> Body {
    let mut b = Body::new(0x90 + 2 * n_cols as usize);
    b.u8(0x18, mode).u8(0x19, freq).u16(0x1a, 19800).u16(0x20, 576).u16(0x22, n_cols).u16(0x24, 3).u16(0x26, 5);
    for i in 0..4 {
        b.f32(0x48 + i * 4, r.f(-1.0, 1.0));
    }
    for i in 0..10 {
        b.f32(0x58 + i * 4, r.f(-1.0, 1.0));
    }
    for i in 0..3 {
        b.f32(0x80 + i * 4, r.f(20.0, 40.0));
    }
    for c in 0..n_cols as usize {
        b.i16(0x90 + c * 2, (r.next() as i16) >> 4);
    }
    b
}

fn p0(r: &mut Rng, mode: u8, freq1: u8, n_rows: u16, n_cols: u16) -> Body {
    let mut b = Body::new(0x30 + 4 * (n_rows as usize + 3 * n_cols as usize));
    b.u8(0x18, mode).u8(0x19, freq1).u16(0x1a, 5400).u8(0x1e, 1).u8(0x1f, 3).u16(0x28, n_rows).u16(0x2a, n_cols);
    // Phase-like magnitudes (radians-scale, both signs) so fmod wrap and negative handling are exercised.
    for i in 0..(n_rows as usize + 3 * n_cols as usize) {
        b.f32(0x30 + i * 4, r.f(-8.0, 8.0));
    }
    b
}

fn sample_blob() -> Vec<u8> {
    let mut r = Rng(0xC0FFEE);
    let mut bb = BlobBuilder::new();
    bb.block(calib::BLOCK_GEOMETRIC, 3, &geometric(&mut r).0);
    for mode in [1u8, 4] {
        for freq in 0..3u8 {
            // captures out of order on purpose: the reader must sort them
            for cap in [2u8, 0, 1] {
                bb.block(calib::BLOCK_GLOBAL_TEMP, 1, &global(&mut r, mode, freq, cap).0);
            }
            bb.block(calib::BLOCK_SPATIAL_TEMP, 1, &spatial(&mut r, mode, freq, 64).0);
            bb.block(calib::BLOCK_P0_TABLE, 1, &p0(&mut r, mode, freq + 1, 36, 40).0);
        }
    }
    bb.bytes
}

#[test]
fn geometry_matches() {
    let blob = sample_blob();
    let g = Blob::new(&blob).unwrap().geometry().unwrap();
    let c = cref::geometry(&blob).unwrap();
    assert_eq!((g.fx, g.fy, g.cx, g.cy, g.codx, g.cody), (c.fx, c.fy, c.cx, c.cy, c.codx, c.cody));
    assert_eq!((g.k, g.p1, g.p2), (c.k, c.p1, c.p2));
    assert_eq!((g.calib_width, g.calib_height), (c.calib_width, c.calib_height));
}

#[test]
fn global_spatial_and_p0_match_for_every_key() {
    let blob = sample_blob();
    let b = Blob::new(&blob).unwrap();
    for mode in [1u8, 4, 5] {
        for freq in 0..3u8 {
            let (ours, theirs) = (b.global_temp(mode, freq), cref::global_temp(&blob, mode as i32, freq as u32));
            assert_eq!(ours.is_ok(), theirs.is_ok(), "global m{mode} f{freq}");
            if let (Ok(o), Ok(t)) = (ours, theirs) {
                assert_eq!(o.len(), t.len());
                for (o, t) in o.iter().zip(&t) {
                    assert_eq!((o.mode, o.frequency_index, o.capture_num), (t.mode, t.frequency_index, t.capture_num));
                    assert_eq!((o.amplitude_coeff, o.phase_coeff), (t.amplitude_coeff, t.phase_coeff));
                }
                assert!(o.windows(2).all(|w| w[0].capture_num <= w[1].capture_num));
            }

            let (ours, theirs) = (b.spatial_temp(mode, freq), cref::spatial_temp(&blob, mode as i32, freq as u32));
            assert_eq!(ours.is_ok(), theirs.is_ok(), "spatial m{mode} f{freq}");
            if let (Ok(o), Ok((h, t))) = (ours, theirs) {
                assert_eq!(
                    (o.n_rows, o.n_cols, o.offset_rows, o.offset_cols),
                    (h.n_rows, h.n_cols, h.offset_rows, h.offset_cols)
                );
                assert_eq!(o.frequency_raw_10khz, h.frequency_raw_10khz);
                assert_eq!(
                    (o.row_temp_coeff, o.column_temp_coeff, o.base_cal_temperature),
                    (h.row_temp_coeff, h.column_temp_coeff, h.base_cal_temperature)
                );
                assert_eq!(o.column_offsets, t);
            }

            let (ours, theirs) = (b.p0_table(mode, freq), cref::p0_table(&blob, mode as i32, freq as u32));
            assert_eq!(ours.is_ok(), theirs.is_ok(), "p0 m{mode} f{freq}");
            if let (Ok(o), Ok((h, t))) = (ours, theirs) {
                assert_eq!(
                    (o.n_rows, o.n_cols, o.frequency_index, o.frequency_raw_10khz),
                    (h.n_rows, h.n_cols, h.frequency_index, h.frequency_raw_10khz)
                );
                assert_eq!(o.phase_rad.len(), t.len());
                let bitwise = o.phase_rad.iter().zip(&t).filter(|(a, b)| a.to_bits() != b.to_bits()).count();
                assert_eq!(bitwise, 0, "p0 m{mode} f{freq}: {bitwise} entries differ");
                assert!(o.phase_rad.iter().all(|&p| (0.0..=std::f32::consts::TAU).contains(&p)));
            }
        }
    }
}

#[test]
fn malformed_blocks_rejected_by_both() {
    let mut r = Rng(1);
    // Geometry with an unknown version.
    let mut bb = BlobBuilder::new();
    bb.block(calib::BLOCK_GEOMETRIC, 4, &geometric(&mut r).0);
    assert!(Blob::new(&bb.bytes).unwrap().geometry().is_err());
    assert!(cref::geometry(&bb.bytes).is_err());

    // Four GLOBAL_TEMP captures for one key: more than any device has.
    let mut bb = BlobBuilder::new();
    for cap in 0..4 {
        bb.block(calib::BLOCK_GLOBAL_TEMP, 1, &global(&mut r, 4, 0, cap).0);
    }
    assert!(Blob::new(&bb.bytes).unwrap().global_temp(4, 0).is_err());
    assert!(cref::global_temp(&bb.bytes, 4, 0).is_err());

    // P0 block whose size disagrees with its declared dimensions.
    let mut body = p0(&mut r, 4, 1, 8, 8);
    body.u16(0x2a, 9);
    let mut bb = BlobBuilder::new();
    bb.block(calib::BLOCK_P0_TABLE, 1, &body.0);
    assert!(Blob::new(&bb.bytes).unwrap().p0_table(4, 0).is_err());
    assert!(cref::p0_table(&bb.bytes, 4, 0).is_err());

    // A zero-size block terminates the walk for both.
    let mut bb = BlobBuilder::new();
    bb.bytes.extend([0u8; 24]);
    bb.block(calib::BLOCK_GEOMETRIC, 3, &geometric(&mut r).0);
    assert!(Blob::new(&bb.bytes).unwrap().geometry().is_err());
    assert!(cref::geometry(&bb.bytes).is_err());
}
