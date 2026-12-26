# Azure Kinect Sensor SDK (vendored subset, test-only)

Unmodified files from <https://github.com/microsoft/Azure-Kinect-Sensor-SDK>
at commit `5f79890933e1c81e325633152b2f2799df825b8b` (MIT, see `LICENSE`).

Only the CPU transformation code (`src/transformation`, `src/math`) and the headers it
needs. `dev/k4a-transform-ref` compiles it as a reference for differential tests of
`k4a::transform`; it replaces `k4ainternal/logging.h` (which needs the SDK's C++ logger)
with a no-op stub. Not part of the published crate.
