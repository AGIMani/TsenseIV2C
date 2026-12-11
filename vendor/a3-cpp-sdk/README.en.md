# A3 C++ SDK 2.0.0

Host library for the H723 A3 dexterous hand over **USB CDC** or **ETH TCP 5001** (AA55 + CRC16-Modbus). The SDK does not speak CAN. Hosts: **Windows x64** and **Linux** (x64 or arm64, glibc).

H7 firmware with static fallback tries DHCP first. If it has no lease after about 8 seconds, the controller switches to a device-specific address on `192.168.192.0/24`. For a direct Ethernet connection, set the PC adapter to `192.168.192.1/24`. Use the device's current IPv4 address with `connectEth()` or let `connectEthAuto()` scan the local subnet for a device that passes the FUN `0x01` handshake. With multiple devices, select an address from `listEthHosts()` or check the device log for `eth dhcp ip=...` or `eth static ip=...`.

Ship customers the packed tree (headers, lib, examples). Do **not** send the firmware repository. Windows: `pack.bat` → `dist/a3-cpp-sdk/`. Linux: `pack.sh` → `dist/a3-cpp-sdk-linux/`.

This release has no motor IAP or H7 OTA. The Python library is `../a3-python-sdk`. The ROS 2 driver is `../a3-ros-sdk`. CAN sleep/wake is `setCanSleep`, described below.

## Compatibility

| SDK | Host proto | H7 APP |
|-----|------------|--------|
| 2.0.x | proto 1.0 | 1.0.0.x with FUN `0x01` |
| 1.1.x | proto 1.0 | Same APP. Pinky PIP still uses the old 0–11.761490 mm linkage |

`connectUsb` / `connectEth` query firmware and fail on mismatch. See `COMPAT.md`.

## Slots

| Slots | Bus | Nodes | Joint | Clamp |
|-------|-----|-------|-------|-------|
| 0, 3 | CAN1 | 1, 4 | little / ring DIP | 0–12.437477 mm |
| 1 | CAN1 | 2 | little PIP | 0–16.939022 mm |
| 4 | CAN1 | 5 | ring PIP | 0–16.939022 mm |
| 2, 5 | CAN1 | 3, 6 | MCP | 0–19.627779 mm |
| 6–7 | CAN1 | 7–8 | little / ring rotary | ±20 deg |
| 8, 11 | CAN2 | 1, 4 | middle / index DIP | 0–12.437477 mm |
| 9 | CAN2 | 2 | middle PIP | 0–16.939022 mm |
| 12 | CAN2 | 5 | index PIP | 0–16.939022 mm |
| 10, 13 | CAN2 | 3, 6 | MCP | 0–19.627779 mm |
| 14–15 | CAN2 | 7–8 | middle / index rotary | ±20 deg |
| 16 | CAN3 | 1 | thumb DIP | 0–12.437477 mm |
| 17 | CAN3 | 2 | thumb MCP | 0–16.939022 mm |
| MIT 0/1 | CAN3 | — | thumb rotary; output-axis deg/rpm, SDK applies ×50 | ±180 deg |

Pass the mask for the motors you actually have to `waitOnline`. Do not use `kSelfOnlineMaskAll` unless all 18 slots are populated.

Slot #17 is commanded as USB node 2. A confirm whose motor id is 5 still matches that slot. Do not pass 5 as the command address; H7 accepts only CAN3 nodes 1 and 2.

## Joint order

`setJointAnglesDeg` takes 20 angles indexed by `a3::Joint`. The thumb has no PIP. Index 3 is the thumb DIP.

| Index | Enumerator | Joint | Destination | Range |
|-------|------------|-------|-------------|-------|
| 0 | `JointThumbRoll` | thumb roll | MIT 1 | about 0–119.7° |
| 1 | `JointThumbFlex` | thumb flex | MIT 0 | about 0–99.7° |
| 2 | `JointThumbMcp` | thumb MCP | slot #17 | 0–90° |
| 3 | `JointThumbDip` | thumb DIP | slot #16 | 0–90° |
| 4–7 | `JointIndex*` | index MCP / yaw / PIP / DIP | slots #13 / #15 / #12 / #11 | yaw about ±20° |
| 8–11 | `JointMiddle*` | middle MCP / yaw / PIP / DIP | slots #10 / #14 / #9 / #8 | yaw about ±20° |
| 12–15 | `JointRing*` | ring MCP / yaw / PIP / DIP | slots #5 / #7 / #4 / #3 | yaw about ±20° |
| 16–19 | `JointPinky*` | little MCP / yaw / PIP / DIP | slots #2 / #6 / #1 / #0 | yaw about ±20° |

Indexes 0 and 1 are output-axis degrees. `setJointAnglesDeg` commits them together with the 18 self slots through `setHandTargets`, with zero velocity and current feedforward, and rewrites both external motors on every call. `setMit` itself accepts ±180°: `setMit(0)` is joint index 1, and `setMit(1)` is joint index 0. Call `setMit` alone when the command needs a nonzero feedforward or an angle outside the table above.

## Single-point commands

USB requests do not carry the origin byte; H7 writes it onto CAN. The motor changes that byte to `0x02`, and H7 forwards it on the same FUN. `enable`, `home`, `homeReset`, `setPosPid`, `setCurPid`, `setOtThresh` and `setCanSleep` wait for every targeted motor, 300 ms, and fail with `motor did not confirm with origin 0x02`.

| API | FUN | Request | Confirm |
|-----|-----|---------|---------|
| `enable` / `enableSlot` / `enableBusKind` | `0x21` | 4 B bus, node, cmd, drv | 5 B, last byte `0x02` |
| `home` / `homeReset` | `0x22` | 12 B | 4 B bus, node, cmd, `0x02` |
| `setPosPid` | `0x23` | 16 B | 3 B bus, node, `0x02` |
| `setCurPid` | `0x24` | 28 B | 3 B bus, node, `0x02` |
| `setCanSleep` / `setCanSleepSlot` | `0x26` | 4 B bus, node, cmd, 0 | 4 B bus, node, cmd, `0x02` |
| `setOtThresh` / `setOtThreshSlot` | `0x27` | 12 B | 3 B bus, node, `0x02` |
| `clearMitOvercurrent` | `0x28` | 1 B: `0` MIT1, `1` MIT2, `0xFF` both | none. H7 handles it locally |
| `queryMotorVersion` | `0x29` | 4 B bus, node | 12 B. Linear: version, bank, image. Rotary: image, APP, Boot |
| `readCurrentLimit` | `0x2A` | 4 B, op=0 | 28 B. A non-zero status fails the call and still fills the struct |
| `saveCurrentLimit` | `0x2A` | 24 B, op=1 | same. Current must be `> 0` and `≤ 5.62653` A |

`queryMotorVersion` waits 800 ms. `readCurrentLimit` / `saveCurrentLimit` wait 1500 ms and accept one slot only. `clearMitOvercurrent` returns true when the frame is written. If fault bit 3 is still set, H7 keeps the latch and does not enable that drive.

## Continuous sending and communication rates

Windows and Linux share the same `a3::A3HandApi` interface for USB CDC and TCP connections.

| API | Description |
| --- | --- |
| `setHandTargets(const float self_pos[kSelfMotorNum], const MitCmd mit[kMitMotorNum])` | Writes the 18 self slots and both external motors together. A non-finite value leaves the whole group unchanged. A streamed frame contains one complete submission. |
| `startStream(int hz = 500, std::string *err = nullptr)` | After connecting, continuously sends the current setpoints at the target rate. Defaults to 500 Hz and clamps the requested rate to 1–1000 Hz. Call it again while streaming to change the rate. Returns `true` on success or `false` on failure, with optional error details in `err`. |
| `stopStream()` | Stops the SDK's continuous sender and leaves the connection open. |
| `streaming()` | Reports whether continuous sending is active. |
| `streamHz()` | Returns the configured target send rate in Hz. |
| `txHz()` | Returns the latest measured send rate in Hz. |
| `rxHz()` | Returns the latest measured receive rate in Hz. |

For example, after connecting and setting the target values, call `hand.startStream(250, &err)` to send continuously at a target rate of 250 Hz. Rate measurements update about every 0.5 seconds. Actual rates depend on system scheduling and the link.

The SDK exposes no API to configure the device feedback rate or USB CDC baud rate. Both Windows and Linux configure USB CDC at 115200.

## Touch IQ feedforward

`setTouchIqFeed` sends FUN `0x12`, 91 bytes: sequence, 18 touch flags, and 18 little-endian int32 codes. This is self-motor current feedforward, not the tactile skin and not the two external motors. A flag must be 0 or 1. Codes are sent as-is, not as amperes. A flag of 0 cancels that slot; the motor ignores the code. There is no reply. True means the frame was written.

H7 sends one CAN `0x212` frame on each bus, NUM=8, 48 bytes. CAN1 slots `#00`–`#07` are nodes 1–8, and CAN2 slots `#08`–`#15` are the same. On CAN3, `#16` is node 1 and `#17` is written to both node 2 and node 5. Every other CAN3 flag is 0.

`setCanSleep` uses cmd 1 to sleep and cmd 2 to wake. With `node=0xFF`, H7 expands `0x21` per node; `0x26` and `0x27` are one broadcast frame per bus. A hand-wide or bus-wide call waits for every real node: CAN1/CAN2 nodes 1–8, CAN3 nodes 1–2. One missing motor fails the call.

## Build

Visual Studio 2022 or 2026:

```bat
build.bat
pack.bat
```

HTML teach pendant binds **127.0.0.1** by default (no auth). `--lan` listens on all interfaces.

## Linux

CMake ≥ 3.15 and a C++17 compiler. Output is `build-linux/` so it does not collide with a Windows `build/` in the same tree.

```bash
bash build.sh
bash pack.sh
./build-linux/a3_example --list
./build-linux/a3_web_bridge
```

`--list` tags VID `0483` PID `5740` as `[H7]`. Do not open the ST-Link VCP. USB and ETH must not both be the control link.

```bash
sudo cp linux/99-a3-h7-cdc.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout "$USER"   # log in again; Arch often uses group uucp
```

Pass `/dev/ttyACM*` to `--usb`. If sysfs has no VID/PID, the port is not tagged `[H7]` and `connectUsbAuto` will not pick it; pass the path from `--list` yourself.

## Embed

```cpp
#include "a3/A3.h"
#include <iostream>

int main() {
    a3::A3HandApi hand;
    std::string err;
    if (!hand.connectUsbAuto(&err)) {
        std::cerr << err << '\n';
        return 1;
    }
    float pos[a3::kSelfMotorNum]{};
    constexpr uint32_t kMyHand = 0xFFFFu; // slots 0-15, adjust to actual hardware
    if (!hand.setPositions(pos) || !hand.startStream(500, &err) ||
        !hand.waitOnline(kMyHand, 2000, &err) ||
        !hand.enable(a3::kBusAll, a3::kNodeAll, true, a3::kPwrDrvAll, &err) ||
        !hand.homeSlot(0, a3::IqSeekCounts{80.f}, &err) ||
        !hand.waitHomeDone(0, 15000, &err)) {
        std::cerr << hand.lastError() << '\n';
        hand.estop();
        hand.disconnect();
        return 1;
    }
    const auto snapshot = hand.telemetrySnapshot();
    const bool stopped = hand.estop(&err); // requires a live link
    if (!stopped) std::cerr << err << '\n';
    hand.disconnect();
    return stopped ? 0 : 1;
}
```

`enable`, `home`, `homeReset`, PID, `setOtThresh` and `setCanSleep` return true only after every targeted motor confirms with origin `0x02`. A frame leaving USB/TCP is not success. Broadcasts wait for every node, with a 300 ms timeout. `clearMitOvercurrent` returns true when the frame is written. `queryMotorVersion` and the current-limit calls wait for a reply; a non-zero limit status fails the call. `estop()` cannot stop motors if the link is already dead. `setPositions` clamps to the slot table. `setJointAnglesDeg` converts mechanism angles to actuator commands. Linear joints use the current left-hand linkage: large for the four-finger MCPs, medium for every PIP and thumb MCP, and small for DIP and thumb IP. Forward stroke and feedback both use uniform lookup tables. Interpolation error is at most 1e-9 m for angle to stroke, and 1e-6° for stroke to angle. Linear angles outside 0–90° use the nearer endpoint. 0° is 0 mm and 90° is that linkage's stroke cap. A yaw or thumb-rotation angle outside the joint-order table makes the whole call return false. `actuatorToAnglesDeg` inverts actuator feedback. Float32 values within 0.00001 mm of a linear cap, or 1e-6 rad of a rotary limit, are clamped before the inverse.

Application code should use `A3HandApi`. Wire packing lives in `a3/detail/Protocol.h`.

Telemetry validity expires after 1000 ms. Use `telemetrySnapshot()` for a consistent copy of values, sequence, tick and freshness. Target setters return bool and reject invalid batches without changing targets. Commands and lifecycle operations are serialized; waits do not block stop/disconnect. Telemetry callbacks run on RX; disconnect callbacks may run on RX, TX or the sending caller. Callbacks may only read state, set targets or register callbacks; commands/waits are rejected and exceptions become CallbackFailed. Do not destroy the hand inside a callback.
