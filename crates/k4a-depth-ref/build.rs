use std::path::PathBuf;

fn main() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../third_party/azure-kinect-macos/CKinectDepth");
    let mut b = cc::Build::new();
    b.std("c99").include(root.join("include")).include(root.join("calib")).warnings(false).opt_level(2);
    // Rust never fuses a*b+c; keep the oracle's floating-point ops identical.
    b.flag_if_supported("-ffp-contract=off");
    for dir in ["", "wire", "calib", "stages"] {
        for e in std::fs::read_dir(root.join(dir)).unwrap() {
            let p = e.unwrap().path();
            if p.extension().is_some_and(|x| x == "c") {
                println!("cargo:rerun-if-changed={}", p.display());
                b.file(p);
            }
        }
    }
    b.compile("ckinectdepth");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows") {
        println!("cargo:rustc-link-lib=m");
    }
}
