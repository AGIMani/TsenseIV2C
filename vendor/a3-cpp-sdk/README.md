# A3 C++ SDK 2.0.0

经 **USB CDC** 或 **ETH TCP 5001** 控制 H723 A3 灵巧手。线格式 AA55 + CRC16-Modbus，不直接发 CAN。主机支持 **Windows x64** 和 **Linux**（x64 / arm64，glibc）。

发给客户的是打包目录（头文件 + 库 + 示例），**不要**把整个 H7 固件仓库交出去。Windows 用 `pack.bat` 得到 `dist/a3-cpp-sdk/`；Linux 用 `pack.sh` 得到 `dist/a3-cpp-sdk-linux/`。

本版本不含电机 IAP / H7 OTA。升级仍用既有工具。Python 见 `../a3-python-sdk`。ROS 2 驱动见 `../a3-ros-sdk`。CAN 休眠/唤醒见下文 `setCanSleep`。

安装集成、设备连接、遥测和数据录制见 [A3 C++ SDK 开发手册](SDK_GUIDE.md)。串口枚举、以太网地址发现和连接故障排查见 [设备发现与连接](DEVICE_CONNECTION.md)。

## 兼容

| SDK | 主机协议 | H7 APP |
|-----|----------|--------|
| 2.0.x | proto 1.0 | 1.0.0.x（须支持 FUN `0x01`） |
| 1.1.x | proto 1.0 | 同上。小拇指 PIP 仍是旧的 0–11.761490 mm 连杆 |

`connectUsb` / `connectEth` 会查询固件版本，对不上会失败。旧 APP 请先升级。详见 `COMPAT.md`。

## 槽位

| 槽 | 总线 | 节点 | 关节 | 行程钳位 |
|---|---|---|---|---|
| 0、3 | CAN1 | 1、4 | 小拇指 / 无名指 DIP | 0–12.437477 mm |
| 1 | CAN1 | 2 | 小拇指 PIP | 0–16.939022 mm |
| 4 | CAN1 | 5 | 无名指 PIP | 0–16.939022 mm |
| 2、5 | CAN1 | 3、6 | MCP | 0–19.627779 mm |
| 6–7 | CAN1 | 7–8 | 小拇指 / 无名指旋转 | ±20 deg |
| 8、11 | CAN2 | 1、4 | 中指 / 食指 DIP | 0–12.437477 mm |
| 9 | CAN2 | 2 | 中指 PIP | 0–16.939022 mm |
| 12 | CAN2 | 5 | 食指 PIP | 0–16.939022 mm |
| 10、13 | CAN2 | 3、6 | MCP | 0–19.627779 mm |
| 14–15 | CAN2 | 7–8 | 中指 / 食指旋转 | ±20 deg |
| 16 | CAN3 | 1 | 大拇指 DIP | 0–12.437477 mm |
| 17 | CAN3 | 2 | 大拇指 MCP | 0–16.939022 mm |
| MIT 0/1 | CAN3 | — | 大拇指旋转，输出轴 deg / rpm，SDK 内部 ×50 | ±180 deg |

`waitOnline` 传入**本机实际槽位 mask**，不要对缺电机的手使用 `kSelfOnlineMaskAll`。

17 号槽的下发地址是 USB 节点 2。确认帧里的电机号如果是 5，SDK 仍算这一槽。不要把 5 当作命令地址，H7 只接受 CAN3 节点 1 和 2。

## 关节顺序

`setJointAnglesDeg` 的 20 个数用 `a3::Joint` 下标。大拇指没有 PIP，下标 3 是拇指 DIP。

| 下标 | 枚举 | 关节 | 去向 | 允许范围 |
|------|------|------|------|----------|
| 0 | `JointThumbRoll` | 拇指旋转块 | MIT 1 | 约 0°–119.7° |
| 1 | `JointThumbFlex` | 拇指屈伸 | MIT 0 | 约 0°–99.7° |
| 2 | `JointThumbMcp` | 拇指 MCP | 槽 #17 | 0°–90° |
| 3 | `JointThumbDip` | 拇指 DIP | 槽 #16 | 0°–90° |
| 4–7 | `JointIndex*` | 食指 MCP / 侧摆 / PIP / DIP | 槽 #13 / #15 / #12 / #11 | 侧摆约 ±20° |
| 8–11 | `JointMiddle*` | 中指 MCP / 侧摆 / PIP / DIP | 槽 #10 / #14 / #9 / #8 | 侧摆约 ±20° |
| 12–15 | `JointRing*` | 无名指 MCP / 侧摆 / PIP / DIP | 槽 #5 / #7 / #4 / #3 | 侧摆约 ±20° |
| 16–19 | `JointPinky*` | 小拇指 MCP / 侧摆 / PIP / DIP | 槽 #2 / #6 / #1 / #0 | 侧摆约 ±20° |

下标 0、1 写出去的是输出轴角度，和 18 路自研槽一起由 `setHandTargets` 一次提交，速度和电流前馈为 0。`setMit` 本身允许 ±180°：`setMit(0)` 对应下标 1，`setMit(1)` 对应下标 0。需要非零速度、电流，或上表以外的角度时，只调用 `setMit`。`setJointAnglesDeg` 每次都会重写两台外置电机的目标。

## 单点命令

USB 请求不含发起方字节，由 H7 写入 CAN。电机把该字节改成 `0x02` 后，H7 用同一个 FUN 转发。`enable`、`home`、`homeReset`、`setPosPid`、`setCurPid`、`setOtThresh`、`setCanSleep` 会等到每台目标电机确认，超时 300 ms，失败说明为 `motor did not confirm with origin 0x02`。

| 接口 | FUN | 请求 | 确认 |
|------|-----|------|------|
| `enable` / `enableSlot` / `enableBusKind` | `0x21` | 4 字节 bus, node, cmd, drv | 5 字节，末字节 `0x02` |
| `home` / `homeReset` | `0x22` | 12 字节 | 4 字节 bus, node, cmd, `0x02` |
| `setPosPid` | `0x23` | 16 字节 | 3 字节 bus, node, `0x02` |
| `setCurPid` | `0x24` | 28 字节 | 3 字节 bus, node, `0x02` |
| `setCanSleep` / `setCanSleepSlot` | `0x26` | 4 字节 bus, node, cmd, 0 | 4 字节 bus, node, cmd, `0x02` |
| `setOtThresh` / `setOtThreshSlot` | `0x27` | 12 字节 | 3 字节 bus, node, `0x02` |
| `clearMitOvercurrent` | `0x28` | 1 字节：`0` MIT1，`1` MIT2，`0xFF` 两台 | 无。H7 自己处理，不进 CAN |
| `queryMotorVersion` | `0x29` | 4 字节 bus, node | 12 字节。直线是版本、槽位、镜像；旋转是镜像、APP、Boot |
| `readCurrentLimit` | `0x2A` | 4 字节，op=0 | 28 字节。status 非 0 时调用失败，结构里仍是电机当前值 |
| `saveCurrentLimit` | `0x2A` | 24 字节，op=1 | 同上。限流须 `> 0` 且 `≤ 5.62653` A |

`queryMotorVersion` 默认等 800 ms。`readCurrentLimit` / `saveCurrentLimit` 默认等 1500 ms，并且只允许当前这一台。`clearMitOvercurrent` 返回 true 只表示帧已写出。故障位 Bit3 仍为 1 时，H7 不清除锁存，也不使能。

## 连续发送与通信频率

Windows 和 Linux 使用相同的 `a3::A3HandApi` 接口，适用于 USB CDC 和 TCP 连接。

| 接口 | 说明 |
| --- | --- |
| `setHandTargets(const float self_pos[kSelfMotorNum], const MitCmd mit[kMitMotorNum])` | 一次写入 18 路自研槽和两台外置电机。任一输入不是有限数时整组保持原值。连续发送读到的是同一次提交的整组目标。 |
| `startStream(int hz = 500, std::string *err = nullptr)` | 连接成功后，按目标频率连续发送当前设定值。默认 500 Hz，传入值会限制在 1–1000 Hz。发送中可再次调用以修改频率。成功返回 `true`，失败返回 `false`，可通过 `err` 获取错误信息。 |
| `stopStream()` | 停止 SDK 的连续发送线程，连接保持打开。 |
| `streaming()` | 查询连续发送是否正在运行。 |
| `streamHz()` | 返回配置的目标发送频率，单位为 Hz。 |
| `txHz()` | 返回最近一次统计的实际发送频率，单位为 Hz。 |
| `rxHz()` | 返回最近一次统计的实际接收频率，单位为 Hz。 |

例如，连接并设置目标值后，调用 `hand.startStream(250, &err)` 可按目标频率 250 Hz 连续发送。收发统计约每 0.5 秒更新一次，实际频率会受系统调度和链路影响。

SDK 没有设置设备回传频率或 USB CDC 波特率的公开接口。Windows 和 Linux 的 USB CDC 实现均固定配置为 115200。

## 触键 IQ 前馈

`setTouchIqFeed` 走 FUN `0x12`，91 字节：序号、18 个触键标志、18 个 int32 小端码值。这是自研电机的电流前馈，不是皮肤触觉，也不进两台外置电机。标志只能是 0 或 1。码值原样下发，不是安培。标志为 0 时，电机撤销该槽前馈，码值被忽略。电机不回复，返回 true 只表示帧已写出。

H7 在三条总线上各发一帧 CAN `0x212`，都是 NUM=8、48 字节。CAN1 的槽 `#00`–`#07` 对应节点 1–8，CAN2 的 `#08`–`#15` 同样。CAN3 的 `#16` 写入节点 1；`#17` 同时写入节点 2 和节点 5，其余节点标志为 0。

`setCanSleep` 的 cmd 为 1 进入休眠、2 唤醒。`node=0xFF` 时，`0x21` 由 H7 按节点展开；`0x26` 和 `0x27` 是每条总线一帧广播。全手或整条总线要等每个真实节点：CAN1/CAN2 为 1–8，CAN3 为 1–2。缺一台电机，整次调用失败。

## 构建（开发本库）

Visual Studio 2022 或 2026：

```bat
cd a3-cpp-sdk-v2
build.bat
```

或：

```bat
cmake --preset vs2022-x64
cmake --build --preset vs2022-x64-release
```

客户交付包：

```bat
pack.bat
```

得到 `dist/a3-cpp-sdk/`。

```bat
build\Release\a3_example.exe --list
build\Release\a3_example.exe --usb auto --hold
build\Release\a3_example.exe --eth auto --hold
```

`--list` 把 H7 CDC（VID `0483` PID `5740`）标成 `[H7]`。不要连 ST-Link 的 Virtual COM。USB 与 ETH 不要两路同时当控制口（H7 上行优先 ETH）。

支持静态回退的 H7 固件会优先使用 DHCP。约 8 秒未取得租约时，设备切换到 `192.168.192.x/24`。网线直连时将电脑网卡设为 `192.168.192.1/24`。`connectEthAuto()` 和 `--eth auto` 在本机 IPv4 子网扫描 TCP 5001，连接第一台通过 FUN `0x01` 握手的设备。多台设备接入时，用 `listEthHosts()` 或示教器的「扫描」查看候选地址，也可以按 H7 调试日志中的 `eth dhcp ip=...` 或 `eth static ip=...` 指定目标。

## 构建（Linux）

需要 CMake ≥ 3.15、C++17 编译器（gcc 或 clang）。产物在 `build-linux/`，和 Windows 的 `build/` 分开，同一份目录可以两边各编一次。

```bash
cd a3-cpp-sdk-v2
bash build.sh
bash pack.sh
```

或：

```bash
cmake --preset linux-release
cmake --build --preset linux-release
```

```bash
./build-linux/a3_example --list
./build-linux/a3_example --usb auto --hold
./build-linux/a3_web_bridge
```

打开 CDC 需要串口权限。Debian/Ubuntu 把用户加入 `dialout` 后重新登录。规则只匹配 H7（`0483:5740`），不会改 ST-Link：

```bash
sudo cp linux/99-a3-h7-cdc.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout "$USER"
```

Arch 等发行版的串口组常是 `uucp`，改规则里的 `GROUP` 后再安装。端口名是 `/dev/ttyACM*`（USB 转串口芯片则是 `/dev/ttyUSB*`）。读不到 sysfs 的 VID/PID 时不会标成 `[H7]`，`connectUsbAuto` 会失败，这时把 `--list` 里的路径直接传给 `--usb`。

## HTML 示教器

```bat
build\Release\a3_web_bridge.exe
```

默认只绑 **127.0.0.1:8080**，无鉴权。`--lan` 才会听所有网卡（可远程使能电机，仅实验室使用）。

## 嵌入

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

`a3::sdkVersion()` 是本库版本。H7 版本见 `hand.firmware()`。

遥测回调在 RX 线程；断线回调可能在 RX、TX 或发送命令的调用线程。回调只允许读取状态、修改目标和设置回调；命令、连接启停和等待操作会被拒绝。回调异常会被捕获为 `Err::CallbackFailed`，请保持回调简短，不要在回调中销毁对象。

CMake：

```cmake
add_subdirectory(a3-cpp-sdk-v2)
target_link_libraries(your_app PRIVATE A3::a3_sdk)
```

安装后：

```cmake
find_package(a3-cpp-sdk 2.0 CONFIG REQUIRED)
target_link_libraries(your_app PRIVATE A3::a3_sdk)
```

组包层（仿真/录包）用 `a3/detail/Protocol.h`。应用代码只用 `A3HandApi`。MIT 输出轴请走 `setMit()`，不要自己 ×50 再调 `packHandBatch`。

## 安全

- `enable`、`home`、`homeReset`、PID、`setOtThresh`、`setCanSleep` 返回 true 表示目标电机都已用发起方 `0x02` 确认。只写出 USB/TCP 还不算成功。广播要等齐每一台，300 ms 超时。
- `clearMitOvercurrent` 返回 true 只表示帧已写出。`queryMotorVersion` 和限流命令要等应答；限流 status 非 0 算失败。
- `estop()` 在掉线时不能保证电机停下。
- 进程崩溃后电机保持最后位置（无主机看门狗）。
- `setPositions` 按上表钳位，仍须在上层做轨迹规划。
- `setJointAnglesDeg` 把机构角换成执行器指令。直线关节用当前左手连杆：四指 MCP 为大电机，四指 PIP 与拇指 MCP 为中电机，四指 DIP 与拇指 IP 为小电机。下发和反馈都用均匀查表。角度→行程的插值误差不超过 1e-9 m，行程→角度不超过 1e-6°。直线角度限制在 0°–90°，超出端点按端点计算。0° 对应 0 mm，90° 对应上表行程上限。侧摆和两路拇指旋转超出上表范围时，整次调用返回 false。
- `actuatorToAnglesDeg` 把执行器反馈反算回关节角。直线限位附近 0.00001 mm、旋转限位附近 1e-6 rad 以内先钳回再反算，再往外视为越界。

## 错误

`lastErr()` 为 `a3::Err` 枚举；`lastError()` / `errMessage()` 为英文说明。

遥测超过 1000 ms 未更新时，在线/有效标志会失效。用 `telemetrySnapshot()` 一次读取数据、序号、时间和新鲜度。目标设置接口现在返回 bool，非法输入不会改变目标。并发命令会串行执行；等待接口不会阻塞停止或断开。
