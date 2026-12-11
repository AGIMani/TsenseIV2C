# A3.2 kinematics and SDK 2.0.0 commands

`A32StrokeMapper` now implements the SDK 2.0.0 calibrated closed-loop conversion for
both A3.2 models and both hands. Its input remains 20 named URDF angles in
radians, with 14 named millimetre outputs and 6 degree outputs. The pure Python
`sdk_stroke.py` uses the upstream `Stroke.cpp` coefficients recorded in
`sdk_stroke_data.py`; tests compare it with the compiled upstream function.
Feedback uses the inverse of the same monotonic curves. The SDK assigns three curves by motor size. At 90 degrees the four finger MCPs
reach 19.627779 mm, the four PIPs and thumb MCP reach 16.939022 mm, and the
four DIPs and thumb IP reach 12.437477 mm. At the project's 1.57 rad endpoint
the pinky PIP command is 16.928186 mm. Feedback inverts the same curve.

Application flexion matches the active URDF at 0..1.57 rad, including index/ring MCP. Swing
remains signed and is converted directly to degrees. The old `lut`/`exact`
method arguments remain accepted metadata; both use the new formula, identified
by `conversion="sdk-2.0.0"`. The offline mapper never loads a native library.

The original `A32Converter`, `a32_fast.py`, reference solver, geometry constants
and source URDF retain their original degree-input/SI-output behavior. A3.0
still uses that original geometry; it is not migrated to the A3.2 SDK formula.
The original solver's source provenance is recorded in `source_snapshot.json`.

See [SDK integration](../../docs/A32_NATIVE_SDK.md) for stroke caps, hardware
mapping, feedback signs and build instructions.
