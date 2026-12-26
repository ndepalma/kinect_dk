# Third-party notices

This project is MIT-licensed (see [LICENSE](LICENSE)). Parts of it are ported from, or
vendor, other MIT-licensed projects, whose notices are reproduced below as their licenses
require. Cargo dependencies are not vendored; each is used under its own license
(MIT, Apache-2.0, ISC, Unlicense, BSD-2-Clause or Unicode-3.0, depending on the crate).

## Azure Kinect Sensor SDK

<https://github.com/microsoft/Azure-Kinect-Sensor-SDK>

Ported (rewritten in Rust):

- USB command protocol, device IDs, firmware, IMU and sync structures
  (`k4a::proto`, `k4a::usb`);
- factory calibration parsing (`k4a::calib`), including the test fixture
  `tests/fixtures/TestCalibration.json`, copied unmodified;
- mode-specific intrinsics, projection, unprojection, point clouds and depth↔color
  point conversions (`k4a::transform`);
- the depth-engine plugin ABI layout (`dev/k4a-depth-msft`, not published).

Vendored (test-only): `third_party/Azure-Kinect-Sensor-SDK/` holds the SDK's CPU
transformation code and the headers it needs, unmodified, at commit
`5f79890933e1c81e325633152b2f2799df825b8b`. `dev/k4a-transform-ref` compiles it for
differential tests only; it is not linked into the `k4a` crate and is not part of the
published package.

```
Copyright (c) Microsoft Corporation. All rights reserved.

MIT License

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED *AS IS*, WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

Microsoft's depth engine (`libdepthengine.so.2.0` / `depthengine_2_0.dll`) is proprietary
and is **not** included. The comparison-only `dev/k4a-depth-msft` crate (not published)
only loads a copy that the user has obtained and accepted the license for.

## azure-kinect-macos (CKinectDepth)

<https://github.com/DarianPiro/azure-kinect-macos>, commit
`3b5eaf00fc5ed11f6f6dedb5454d777d4ca235e9`

- `k4a::depth` is a Rust port of its clean-room depth decoder (`Sources/CKinectDepth`).
- `third_party/azure-kinect-macos/` vendors that C code unmodified; `dev/k4a-depth-ref`
  compiles it for differential tests only. It is not linked into the `k4a` crate and is
  not part of the published package.

```
MIT License

Copyright (c) 2026 azure-kinect-macos contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
