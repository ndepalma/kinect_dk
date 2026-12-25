# Vendored: azure-kinect-macos / CKinectDepth

Source: https://github.com/DarianPiro/azure-kinect-macos (MIT, see LICENSE)
Commit: 3b5eaf00fc5ed11f6f6dedb5454d777d4ca235e9
Path:   Sources/CKinectDepth (unmodified)

Used **only** as a test oracle: `crates/k4a-depth-ref` compiles it so the
pure-Rust `k4a-depth` crate can be differentially tested stage by stage.
None of this C is linked into the shipping crates.
