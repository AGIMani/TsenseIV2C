# A3 C++ SDK 开发手册

本手册以 A3 C++ SDK 2.0.0 为准，适用于在 Windows 或 Linux 上接入 A3 灵巧手的开发者。首次接入可以先完成安装、连接和遥测验证。需要录制数据或控制关节时，再查阅对应的开发指南。

## 阅读指引

| 开发任务 | 从这里开始 |
| --- | --- |
| 第一次连接设备 | [安装与环境](#安装与环境)、[设备发现与连接](#设备发现与连接) |
| 读取状态或保存数据 | [数据订阅机制](#数据订阅机制)、[数据录制](#数据录制)、[通用数据类型](#通用数据类型) |
| 接入外部跟踪系统 | [时间同步与坐标变换](#时间同步与坐标变换)、[手部重定向](#手部重定向) |
| 验证整套接入流程 | [SDK 使用实践](#sdk-使用实践) |

## 入门

### SDK 概览

SDK 通过 USB CDC 或以太网 TCP 5001 与 H7 控制板通信。应用通过 `a3::A3HandApi` 管理连接、读取遥测和下发控制命令。每台灵巧手使用一个实例。

- 用 `a3::sdkVersion()` 读取主机 SDK 版本，用 `hand.firmware()` 读取握手获得的 H7 固件信息。
- 用 `hand.telemetrySnapshot()` 获取自研电机、外置电机、板级状态、保护事件和触觉数据。
- 用 `hand.setJointAnglesDeg()` 提交按 A3.2 机构顺序排列的 20 路关节角。直接按执行器控制时，使用 `setHandTargets()`、`setPositions()` 或 `setMit()`。

SDK 2.0.x 连接时会验证 H7 对版本查询的响应，以及协议和 APP 的主版本。版本要求见 [固件兼容性](COMPAT.md)。

### 安装与环境

| 平台 | 交付包 | 源码构建环境 |
| --- | --- | --- |
| Windows x64 | `a3-cpp-sdk.zip` | Visual Studio 2022 或 2026，安装 C++ 工具链，使用支持相应生成器的 CMake |
| Linux x64 / arm64 | `a3-cpp-sdk-linux.tar.gz` | glibc、支持 C++17 的 GCC 或 Clang、CMake 3.15 或更新版本 |

解压对应平台的交付包。根目录下的 `include/` 存放公开头文件，`lib/` 存放库和 CMake 包配置，`bin/` 存放示例程序。应用项目使用 C++17 或更新的语言标准。以下内容可放入应用的 `CMakeLists.txt`，应用源码从 `#include "a3/A3.h"` 开始。

```cmake
cmake_minimum_required(VERSION 3.15)
project(my_a3_app LANGUAGES CXX)

find_package(a3-cpp-sdk 2.0.0 CONFIG REQUIRED)
add_executable(my_a3_app main.cpp)
target_link_libraries(my_a3_app PRIVATE A3::a3_sdk)
```

配置时用 `CMAKE_PREFIX_PATH` 指向已解压的 SDK 根目录。在 Windows 上使用 Release 配置链接交付的 Release 库。

```text
cmake -S . -B build -DCMAKE_PREFIX_PATH="<已解压的 SDK 根目录>"
cmake --build build --config Release
```

使用 SDK 源码时，可通过 `add_subdirectory(a3-cpp-sdk-v2)` 引入相同的 `A3::a3_sdk` 目标。构建脚本和 Linux 串口权限设置见 [SDK 使用说明](README.md) 和 [设备连接指南](DEVICE_CONNECTION.md#linux-串口权限)。

### Docker 部署

在 Linux Docker Engine 上，可以把解压后的 Linux SDK 只读挂载到容器内。以下示例从 SDK 根目录执行，`a3-runtime` 代表你已有的 Linux 运行镜像，镜像架构及 glibc、C++ 运行库需与 SDK 产物兼容。请将示例 IP 和串口替换为实际值。

- **以太网。** 先在宿主机配置能访问设备的网卡。容器使用 `--network host` 时，自动发现会扫描宿主机可见的 IPv4 网段。下例按已知 IP 验证连接。 [Docker 主机网络](https://docs.docker.com/engine/network/drivers/host/)

```bash
docker run --rm --network host \
  --mount "type=bind,src=$PWD,dst=/sdk,readonly" \
  a3-runtime /sdk/bin/a3_example --eth 192.168.1.42 5001
```

- **USB CDC。** 先在宿主机确认实际串口，再通过 `--device` 映射给容器。若容器使用非 root 用户，确认容器进程也有权限打开映射的串口。 [Docker 设备映射](https://docs.docker.com/reference/cli/docker/container/run/#device)

```bash
docker run --rm --device=/dev/ttyACM0 \
  --mount "type=bind,src=$PWD,dst=/sdk,readonly" \
  a3-runtime /sdk/bin/a3_example --usb /dev/ttyACM0
```

## 开发指南

### 设备发现与连接

1. USB 用 `a3::listUsbPorts()` 查找 H7 CDC 串口，再调用 `connectUsb(port, &err)`。以太网用 `connectEth(ip, 5001, &err)` 连接设备当前的 IP，或用 `connectEthAuto(5001, &err)` 扫描本机 IPv4 网段。
2. 连接成功后，用 `firmware()` 核对 H7 APP 版本及左右手标记，再用 `telemetrySnapshot()` 查看实际电机的上线状态。
3. 使用完毕后调用 `disconnect()`。应用可以注册 `setDisconnectCallback()`，在检测到意外掉线时记录原因，并通知应用线程处理重连。

支持静态回退的 H7 固件优先尝试 DHCP。网线直连时，电脑网卡可设为 `192.168.192.1/24`，等设备切换到本机网段中的静态地址后再扫描。设备选择、地址设置和故障排查见 [设备发现与连接](DEVICE_CONNECTION.md)。

### 数据订阅机制

连接后，SDK 的接收线程解析设备上报的数据。应用可以定时读取快照，也可以通过回调获知手部遥测更新。

| 读取方式 | 用法 |
| --- | --- |
| 定时读取 | 应用线程调用 `telemetrySnapshot()` 取得一次加锁复制的快照，适用于界面刷新、定频处理和采样录制。 |
| 遥测回调 | 用 `setTelemCallback(cb)` 注册回调。每次接收并解析手部遥测帧（FUN `0x02`）后，在 RX 线程调用回调。回调可以读取快照并把数据交给应用线程。 |

`fresh` 表示手部遥测仍在有效时间窗口内，当前窗口为 1000 毫秒。在读取板级或触觉数据时，还需检查各自的 `valid` 或 `online`。快照可能同时包含不同到达时刻的手部、板级和触觉数据。

回调应尽快返回，文件写入放在应用线程。回调可读状态、设置目标或设置回调。发送命令、连接启停和等待操作应在回调外执行。

### 数据录制

应用可以把遥测快照写入 CSV 或自己的记录格式。下面的函数接收一个已连接的 `A3HandApi` 实例，在调用线程采样 10 秒，每 20 毫秒检查一次最新快照。每行记录一个在线自研电机槽位，包含主机采样时刻、H7 时间戳、帧序号、槽位、位置、位置单位和电流。相同的帧只记录一次。该函数返回 `true` 表示至少写入一条槽位数据且文件保存成功。

```cpp
#include "a3/A3.h"

#include <chrono>
#include <cstdint>
#include <fstream>
#include <string>
#include <thread>

bool recordTelemetry(a3::A3HandApi &hand, const std::string &path) {
    using namespace std::chrono;
    std::ofstream csv(path);
    if (!csv) return false;

    csv << "host_elapsed_ms,device_tick_ms,seq,slot,position,unit,current_a\n";
    const auto start = steady_clock::now();
    bool has_frame = false;
    bool wrote_sample = false;
    std::uint16_t previous_seq = 0;
    std::uint32_t previous_tick = 0;
    while (hand.connected() && steady_clock::now() - start < seconds(10) && csv) {
        const auto snap = hand.telemetrySnapshot();
        const auto elapsed = duration_cast<milliseconds>(steady_clock::now() - start).count();
        if (snap.fresh && (!has_frame || snap.seq != previous_seq || snap.tick_ms != previous_tick)) {
            for (int slot = 0; slot < a3::kSelfMotorNum; ++slot) {
                const auto &motor = snap.self[slot];
                if (!motor.online) continue;
                csv << elapsed << ',' << snap.tick_ms << ',' << snap.seq << ',' << slot
                    << ',' << motor.pos_act << ',' << a3::slotUnit(slot) << ','
                    << motor.iq_meas << '\n';
                wrote_sample = true;
            }
            previous_seq = snap.seq;
            previous_tick = snap.tick_ms;
            has_frame = true;
        }
        std::this_thread::sleep_for(milliseconds(20));
    }
    csv.close();
    return wrote_sample && static_cast<bool>(csv);
}
```

连接成功后可调用 `recordTelemetry(hand, "a3-telemetry.csv")`。该示例按固定间隔取最新值，采样间隔内可能收到多帧。需要逐帧处理时，可在遥测回调中复制所需数据，并用有界队列交给写盘线程，同时记录队列溢出计数。

### 通用数据类型

| 类型 | 常用字段与单位 |
| --- | --- |
| `FwInfo` | H7 协议版本、APP 版本和 `hand_side`。左右手标记为 `Right`、`Left` 或 `Unset`。 |
| `TelemetrySnapshot` | `seq` 为手部帧序号，`tick_ms` 为 H7 毫秒计数，`age_ms` 为距主机收到最近一帧手部遥测的毫秒数，`rx_mask` 的每一位对应一个自研电机槽位。 |
| `SelfTelem` | 自研电机的实际位置 `pos_act`，直线槽以 mm 表示，旋转槽以度表示。`iq_meas` 和 `iq_ref` 以 A 表示。 |
| `MitTelem` | 外置电机输出轴角度 `pos_out_deg`、转速 `vel_out_rpm`、电流 `iq_a` 和故障位 `fault`。读取前查看 `valid` 和 `online`。 |
| `BoardTelem` | 板级温度字段单位为 0.01 °C，`vin24_mV` 单位为 mV。使用前查看 `valid`，并按字段检查 `kTempInvalid` 或 `kVinInvalid`。 |
| `TouchSlot`、`TouchPart` | 触觉槽位、采集模式、部位、矩阵尺寸和样点。按 `mode` 解释数据，检查部位的 `valid` 并跳过无效样点 `NaN`。 |
| `Err` | 多数操作以 `bool` 报告结果。失败时用 `lastErr()` 获取枚举，用 `lastError()` 或输出参数 `err` 获取文字说明。 |

字段定义见 [Types.h](include/a3/Types.h)。槽位、执行器和关节之间的对应关系见 [关节顺序](README.md#关节顺序)。

### SDK 用户与标定数据

应用通过本地 `A3HandApi` 实例访问设备。应用项目可自行管理设备别名、操作员信息和标定文件，并将记录与实际设备及其固件版本关联。

| 标定任务 | 对应接口与数据范围 |
| --- | --- |
| 确认左右手 | `firmware().hand_side` 返回握手读到的标记。用 `queryHandSide(&side)` 重新读取 H7 保存的标记。 |
| 电机回零 | 通过 `homeSlot()` 发出回零命令，再用 `waitHomeDone()` 等待对应槽位返回结果。命令会驱动执行器，须按设备调试流程执行。 |
| 触觉基准 | `zeroTouch()` 默认采集 3000 毫秒，以窗口内各有效点的最大值作为当前连接的基准。后续读数使用相对基准的增量。新建连接后需重新采集，也可以用 `clearTouchZero()` 清除当前基准。 |

### 时间同步与坐标变换

- **时间。** H7 的 `tick_ms` 来自 32 位毫秒计数，应用的采样时间可用 `std::chrono::steady_clock` 单独记录。跨设备对齐时，在应用侧估计各设备时钟与主机时钟的对应关系，并识别设备重启和计数回绕。SDK 快照中的 `age_ms` 可用于判断通信新鲜度。
- **机构换算。** `anglesDegToActuator()` 将 A3.2 机构关节角转换为执行器量，直线关节为 mm，旋转关节为度。`actuatorToAnglesDeg()` 执行反向转换，输入需要按 `a3::Joint` 顺序排列。外部传感器、机器人基座或世界坐标系的变换由应用维护。 [机构换算接口](include/a3/Stroke.h)

### 手部重定向

外部手套、视觉跟踪器或其他模型给出的关节数据，可以由应用映射为 A3.2 的 20 路关节角，再交给 SDK。接入时按以下顺序处理。

1. 确认目标设备的左右手，并建立外部输入关节与 `a3::Joint` 的对应关系。
2. 根据输入设备的坐标系和零位，统一旋转方向、单位和关节零位，产出以度表示的 A3 关节角。
3. 在应用层处理丢帧、滤波和轨迹，并按 A3 关节范围检查输入。提交时检查 `setJointAnglesDeg()` 返回值。
4. 用实时遥测核对方向和幅值。建议从单个关节的有限幅值测试开始，再接入整手轨迹。

SDK 提供机构角到执行器命令的换算。第三方输入的解算、对应关系和运动规划由应用实现。关节排列及允许范围见 [关节顺序](README.md#关节顺序)。

## SDK 使用实践

1. **确认通信。** 从交付目录运行 `a3_example --list` 查找 USB 串口，或按 [以太网连接步骤](DEVICE_CONNECTION.md#以太网发现与连接) 确认设备地址。
2. **验证反馈。** 按实际串口或 IP 运行 `a3_example --usb COM7` 或 `a3_example --eth 192.168.1.42 5001`。Windows 下运行 `a3_example.exe`。示例会显示 H7 固件版本并读取约 2 秒遥测，然后断开。
3. **接入应用。** 验证 `firmware()`、`telemetrySnapshot().fresh` 和目标槽位的在线状态。需要保存数据时，在连接成功后调用 [CSV 录制示例](#数据录制)。
4. **处理停机和掉线。** 控制应用应在关闭链路之前按自身停机流程处理电机。掉线后，重新连接并确认设备状态和遥测，再决定是否恢复下发。停机接口的行为见 [SDK 安全说明](README.md#安全)。
