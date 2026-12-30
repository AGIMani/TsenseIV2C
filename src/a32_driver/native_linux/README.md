# A3.2 Linux adapter — SDK 2.0.0, C ABI v2

The adapter links the bundled v2 SDK at commit `75068daa34c80b8692ea09bee6e94f0da377564b`.
The upstream source hashes and local CAD angle limits are recorded separately in
`vendor/a3-cpp-sdk/sdk-source.json`.

The SDK provides packet encoding, CRC, telemetry decoding, actuator limits and
an offline joint-angle conversion oracle. The project's POSIX USB/TCP transport,
locking, send timing and local-stop behavior remain in this adapter. It does not
run SDK examples, a bridge service or a Qt application.

## Build

From the project root on native Linux:

```bash
bash src/a32_driver/build_native_linux.sh
```

The base driver requires CMake, a C++17 compiler, pthreads and Python 3. With
the track environment installed, the script also builds `a32_tracker` with
C++20 and the Ruckig library from that environment. The separate
`liba32_mink.so` requires a C compiler for the bundled DAQP sources and
uses the MuJoCo headers and library from the track environment. Python
applies motor gains, then calls this library for Mink-equivalent contact
projection, rolling Ruckig planning and path checks in the solver process.
The native writer forecasts a future position, velocity and acceleration
based on successful writes. The solver checks a tracking prefix of up to
16 ticks plus its entire jerk-limited stopping tail. Only verified splices
are submitted. A missed deadline leaves the previous stop in place.
A new path can replace the remaining samples
at that exact state and revision. The writer checks motion limits and plays
the supplied samples without loading a collision model or reapplying gains. Set `TRACK_PYTHON`
to the track interpreter when the environment is in a custom location. A
play-only installation builds and tests just `liba32_native.so`. Use
`A32_BUILD_TRACKER=OFF` to select this mode explicitly (or configure CMake with
`-DA32_BUILD_TRACKER=OFF`). Each selected binary is published to
`src/a32_driver/bin` after its offline tests pass. `A32_NATIVE_BUILD_DIR`
selects the build directory and `A32_NATIVE_LIBRARY` selects the Python
runtime library.

Stop control and restart each track/play service after updating: a running
process retains its old loaded library and Python modules. The two Python
environments remain separate. Both deployment bundles contain the source
needed to rebuild this library after relocation.

## Project lifecycle contract

- Connect starts RX and sends the SDK firmware query for identification and rotary mode. It
  does not wait for firmware, reject its version, enable, home or send targets.
  This intentionally differs from the vendor `A3HandApi::connect*` handshake.
- USB auto-selection requires exactly one H7 VID/PID `0483:5740`. Explicit paths
  also permit PTY tests. `TIOCEXCL`/`TIOCNXCL` enforce serial ownership; no DTR/RTS
  pulse is issued. TCP uses the supplied host and port, without subnet scans.
- Position writes in the native tracker use a 4 ms backpressure deadline.
  Other adapter users default to 250 ms. Writes handle partial frames and EINTR/EAGAIN. TCP uses
  `MSG_NOSIGNAL`; receive handles fragmented frames and checks device ID/CRC.
  TCP connect has a 1500 ms deadline after DNS resolution.
- A finite complete target batch is required after each connection or local
  stop. Invalid batches leave all targets unchanged. Self targets use SDK caps:
  slots 0/3/8/11/16: 0..12.437477 mm; 1/4/9/12/17: 0..16.939022 mm;
  2/5/10/13: 0..19.63 mm; rotary 6/7/14/15: -20..20 degrees.
  External targets use output-axis -180..180 degrees. Firmware reports the
  encoding in `rot_abs`: legacy MIT uses 50:1 and absolute rotary uses 1:1.
  Without a reply, both directions use the SDK default for this A3.2 v1.2
  hand (50:1 MIT). Firmware validity stays false. A late absolute-mode reply
  clears cached MIT feedback and switches subsequent batches to 1:1.
  Absolute rotary hardware needs its mode reply before motion because the
  default would encode external positions at 50 times the expected scale.
- Track's explicit emergency stop retires the writer generation and calls
  `a32_disable_drivers` to broadcast SDK driver-off (0x21, FF FF 02 03).
  This confirms a local write only. It does not reset homing, switch the
  12 V load or confirm the physical hand has stopped.
- `a32_stop_sending`, compatibility `a32_estop`, and `a32_enable_all(false)`
  only discard host targets. They never call vendor `estop` or send disable.
  Disconnect/destruction is also silent. These actions do not confirm a
  physical stop or cancel a command already accepted by firmware.
- RX is joined before descriptors are closed. Link loss clears online state.
  Firmware `hand_side` is exposed as metadata (0 unset, 1 right, 2 left).
  MIT `valid` and `online` remain separate; position decoding retains the
  adapter's accurate int64-centered arithmetic near zero.
- The application owns its trajectory loop; `streaming` remains false. The
  additive timed `a32_send_targets` API keeps at least 1 ms between send
  boundaries and reports monotonic timestamps. This is not a hard realtime
  guarantee. `rx_hz`/`tx_hz` use adjacent packet/send timestamps.

State reports `sdk_version=2.0.0` and
`native_implementation=a3-sdk-protocol-linux-abi2/1.0`. Existing ABI-v2 functions
remain available. `a32_angles_to_actuators(const float*, float*)` is a stateless
addition that invokes upstream `anglesDegToActuator` for all 20 joints without
connecting; it is used to verify the pure Python command mapper.

SELF `iq` and `iq_ref` now arrive in amperes from the SDK decoder: linear
counts × 0.001374, rotary slots 6/7/14/15 counts / 819 (already zero-subtracted).
The adapter does not convert a second time. State identifies these units with
`telemetry_format=a32-native-sdk-state/v2`, `telemetry_units` and each row's
`current_unit=A`. Historical v1 recordings retain their native-unit meaning.
Homing current remains `IqSeekCounts`, not amperes. The SDK's OpenSpin classifier
now requires both byte0 in 1..4 and byte3 in 0..4; an ordinary electrical-angle
float with low byte 1..4 is no longer classified as OpenSpin solely for that byte.

## Offline checks

```bash
python3 src/a32_driver/native_linux/tests/test_offline.py src/a32_driver/bin/liba32_native.so
.venvs/track/bin/python -m pytest tests/test_a32_sdk_stroke.py tests/test_a32_driver.py
```

Coverage includes exact wire bytes and per-slot caps, all-or-nothing target
validation, MIT precision/validity, firmware hand side, fragmented/corrupt
telemetry, optional late/absent/incompatible firmware replies, reconnect,
serial ownership and stop/disconnect paths that emit no command.

SDK calibrated closed-loop conversion changes actual linear travel for saved angles.
Three actuator sizes share their respective calibrated curves; thumb MCP uses
the medium 16.939022 mm curve, as does pinky PIP (slot 1). The Python mapper and feedback inverse use these curves; CAD
assets, calibrated directions, thumb origins and MIT ratios remain unchanged.
Real USB, physical motion, homing and sustained throughput require separate
hardware verification.
