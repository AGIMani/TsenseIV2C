# SDK ↔ firmware compatibility

Host protocol is independent of the C++ SDK patch version. `connectUsb` / `connectEth` send FUN `0x01` and require:

- `proto_major == 1`
- `app_major == 1` (H7 `APP_VERSION`)

| SDK | Host proto | H7 APP_VERSION | Notes |
|-----|------------|----------------|-------|
| 2.0.x | 1.0 | 1.0.0.0+ with FUN 0x01 | Current. Same wire protocol as 1.1.x. Pinky PIP uses the medium linkage. |
| 1.1.x | 1.0 | 1.0.0.0+ with FUN 0x01 | Pinky PIP uses the old 0–11.761490 mm linkage. |
| 1.0.0 | (none) | any AA55 APP | No handshake; do not mix with 1.1.x or 2.0.x clients |

## FUN 0x01

Host → H7 (8 B, optional): SDK major/minor/patch, proto major/minor.

H7 → host (8 B):

| Offset | Field |
|--------|--------|
| 0 | proto_major |
| 1 | proto_minor |
| 2 | app_major |
| 3 | app_minor |
| 4 | app_patch |
| 5 | app_build |
| 6 | hand side: 0 unset, 1 right, 2 left |
| 7 | reserved |

Mismatch or no reply → `Err::FwIncompatible` or `Err::FwTimeout`. `attach()` (custom transport) skips the query.

## Origin confirm

These commands wait for the motor to answer origin `0x02`. H7 must forward that answer on the same FUN. An APP that only transmits the request will make the SDK time out after 300 ms (`motor did not confirm with origin 0x02`).

| FUN | CAN | USB confirm |
|-----|-----|-------------|
| `0x21` | `0x221` | 5 B: bus, node, cmd, drv, `0x02` |
| `0x22` | `0x222` | 4 B: bus, node, cmd, `0x02` |
| `0x23` | `0x223` | 3 B: bus, node, `0x02` |
| `0x24` | `0x224` | 3 B: bus, node, `0x02` |
| `0x26` | `0x226` | 4 B: bus, node, cmd, `0x02` |
| `0x27` | `0x209` | 3 B: bus, node, `0x02` |

`0x28` is one byte and has no confirm. `0x12` is 91 bytes and has no confirm; H7 sends CAN `0x212` and the motor does not answer. `0x29` waits up to 800 ms for a 12-byte reply. `0x2A` waits up to 1500 ms for a 28-byte reply; status other than 0 fails the call. CAN3 commands use USB node 2 for slot #17. A reply motor id of 2 or 5 is that slot. `0x212` writes slot #17 into both node 2 and node 5.

`a3::sdkVersion()` is the host library. `A3HandApi::firmware()` is the H7 APP.
