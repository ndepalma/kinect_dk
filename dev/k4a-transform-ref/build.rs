use std::path::PathBuf;

fn main() {
    let here = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let sdk = here.join("../../third_party/Azure-Kinect-Sensor-SDK");
    let mut b = cc::Build::new();
    // The stub logging.h must shadow the SDK's, so its directory comes first.
    b.std("c11").include(here.join("csrc/stub")).include(sdk.join("include")).warnings(false).opt_level(2);
    // Rust never fuses a*b+c; keep the reference's floating-point ops identical.
    b.flag_if_supported("-ffp-contract=off");
    let mut files = vec![here.join("csrc/shim.c"), sdk.join("src/math/math.c")];
    for f in
        ["extrinsic_transformation", "intrinsic_transformation", "mode_specific_calibration", "rgbz", "transformation"]
    {
        files.push(sdk.join(format!("src/transformation/{f}.c")));
    }
    for f in &files {
        println!("cargo:rerun-if-changed={}", f.display());
        b.file(f);
    }
    println!("cargo:rerun-if-changed={}", here.join("csrc/stub").display());
    b.compile("k4atransformref");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        println!("cargo:rustc-link-lib=m");
    }
}
