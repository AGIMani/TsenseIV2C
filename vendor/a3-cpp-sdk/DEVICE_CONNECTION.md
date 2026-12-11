# A3 灵巧手设备发现与连接

A3 C++ SDK 支持在 Windows x64 和 Linux（x64、arm64，glibc）上通过 USB CDC 或以太网连接 A3 灵巧手。先确定设备的串口或 IP 地址，再建立连接并读取 H7 固件信息。每台手选择一条控制链路。USB 和以太网同时接入时，H7 优先通过以太网回传数据。

## 选择连接方式

| 你的场景 | 连接方式 |
| --- | --- |
| USB 接入一台手，已确认只有一个 H7 串口候选 | 调用 `connectUsbAuto(&err)` |
| USB 接入多台手，或已知道目标串口 | 调用 `listUsbPorts()` 确认端口，再用 `connectUsb(port, &err)` |
| 同一网段内只有一台目标设备，且 IP 未知 | 调用 `connectEthAuto(5001, &err)` |
| 局域网内有多台手，或已知道目标 IP | 用设备当前的 IPv4 地址调用 `connectEth(ip, 5001, &err)` |

## USB CDC 发现与连接

给灵巧手供电，通过支持数据传输的 USB 线将 H7 控制板接入电脑。Windows 上在设备管理器的「端口（COM 和 LPT）」中查看端口，例如 `COM7`。Linux 上通常显示为 `/dev/ttyACM0` 一类的设备节点。请选择 A3 的 H7 CDC 串口（VID/PID 为 `0483:5740`），避开 ST-Link 的虚拟串口。SDK 固定以 115200 配置串口。

`a3::listUsbPorts()` 返回本机串口列表。每个 `a3::ComPort` 包含 `name`（连接时使用的端口名）、`desc`（系统提供的描述）和 `h7_cdc`（SDK 识别标记）。Windows 也会依据设备描述识别候选串口，Linux 依赖 sysfs 提供的 USB 标识。标记只用于筛选，连接时还会校验 H7 固件。运行 `a3_example --list` 可在终端查看同一列表，候选项标为 `[H7]`。

USB 自动连接只尝试列表中第一个标记为 H7 的串口。识别失败或同时插入多台设备时，可以逐台插拔并观察端口变化，再按实际端口名连接。

### Linux 串口权限

连接前确认当前用户有权读写设备节点。Debian 和 Ubuntu 上可从 SDK 解压目录安装随包提供的 udev 规则，并将当前用户加入 `dialout` 组。

```bash
sudo install -m 0644 99-a3-h7-cdc.rules /etc/udev/rules.d/99-a3-h7-cdc.rules
sudo udevadm control --reload-rules
sudo usermod -aG dialout "$USER"
```

重新登录并重新插入 USB 线，使组权限和规则生效。从源码仓库执行时，规则文件位于 `linux/99-a3-h7-cdc.rules`。使用其他串口组的发行版，请将规则中的 `GROUP` 和命令中的组名改为系统实际使用的值，例如 `uucp`。

## 以太网发现与连接

H7 以太网服务端口为 TCP `5001`。支持静态回退的固件会在网口链路建立后先尝试 DHCP。如果约 8 秒内没有获得租约，设备会切换到 `192.168.192.2` 至 `192.168.192.254` 中由控制板 UID 决定的静态地址，子网掩码为 `255.255.255.0`。

- **通过路由器连接。** 将灵巧手和电脑接入同一 IPv4 网段。可在路由器的 DHCP 租约列表或 H7 调试日志的 `eth dhcp ip=...` 中找到设备地址。
- **用网线直连。** 将电脑用于直连的网卡设为 `192.168.192.1/24`。网口链路建立后，等设备完成 DHCP 超时和静态地址切换，再扫描设备，或从 H7 调试日志的 `eth static ip=...` 读取设备地址。
- **按 IP 连接。** 将设备当前的 IPv4 地址和 TCP 端口分别传入 `connectEth(ip, 5001, &err)`。两种地址使用相同的连接接口。
- **查找候选地址。** `a3::listEthHosts(5001)` 探测本机网卡所在的 IPv4 子网，返回目标 TCP 端口可连接的 IP。对于比 `/24` 更大的子网，扫描仅覆盖本机地址所在的 `/24`。列表中可能有其他使用同一端口的主机，连接时会通过 H7 握手验证固件兼容性。
- **自动连接。** `connectEthAuto(5001, &err)` 会依次尝试候选地址，使用第一台通过 H7 固件握手的设备。多台手同时接入时，通过已确认的 IP 指定目标。

## 用命令行验证连接

在解压后的 SDK 根目录运行以下命令。将 `COM7`、`/dev/ttyACM0` 和示例 IP `192.168.1.42` 替换为实际值。

**Windows PowerShell**

```powershell
.\bin\a3_example.exe --list
.\bin\a3_example.exe --usb COM7
.\bin\a3_example.exe --eth 192.168.1.42 5001
```

**Linux**

```bash
./bin/a3_example --list
./bin/a3_example --usb /dev/ttyACM0
./bin/a3_example --eth 192.168.1.42 5001
```

单台设备可将串口名或 IP 替换为 `auto`。连接成功后，示例会打印链路名、H7 APP 版本和协议版本，读取约 2 秒遥测，然后断开。以上命令仅用于发现设备或验证通信，不会使能电机。

也可以启动交付包 `bin/` 中的 `a3_web_bridge`（Windows 使用 `a3_web_bridge.exe`），在浏览器打开 `http://127.0.0.1:8080/`。选择 USB CDC 后点「刷新」并选定串口。选择 ETH 5001 后可以点「扫描」或输入设备当前的 IP 地址。以太网扫描会将第一个候选填入「主机」，请核对地址，再点「连接」。

## 在 C++ 中连接设备

使用 `a3/A3.h`，将程序链接到 CMake 目标 `A3::a3_sdk`。项目集成方式见 [SDK 使用说明](README.md#嵌入)。

下面的程序按串口或 IP 连接，读取固件版本与左右手标记，然后释放连接。第一个参数选择 `usb` 或 `eth`，第二个参数传入具体串口或 IP。

```cpp
#include "a3/A3.h"

#include <iostream>
#include <string>

int main(int argc, char **argv) {
    if (argc != 3) {
        std::cerr << "Usage: a3_connect <usb|eth> <port|ip>\n";
        return 2;
    }

    const std::string transport = argv[1];
    if (transport != "usb" && transport != "eth") {
        std::cerr << "Expected usb or eth\n";
        return 2;
    }

    a3::A3HandApi hand;
    std::string err;
    const bool ok = transport == "usb"
        ? hand.connectUsb(argv[2], &err)
        : hand.connectEth(argv[2], 5001, &err);

    if (!ok) {
        std::cerr << "Connect failed: " << err << '\n';
        return 1;
    }

    const auto fw = hand.firmware();
    std::cout << hand.linkName()
              << " H7 APP " << int(fw.app_major) << '.' << int(fw.app_minor)
              << '.' << int(fw.app_patch) << '.' << int(fw.app_build)
              << " proto " << int(fw.proto_major) << '.' << int(fw.proto_minor)
              << " hand_side " << int(fw.hand_side) << '\n';

    hand.disconnect();
    return 0;
}
```

连接接口会打开传输链路，再通过 `FUN 0x01` 查询固件。握手超时为 1500 毫秒，从传输链路打开后开始计时。SDK 1.1.x 要求 H7 响应固件查询，且协议主版本和 APP 主版本均为 `1`。握手失败时，SDK 会关闭刚打开的链路。版本要求见 [固件兼容性](COMPAT.md)。

`firmware().hand_side` 是握手时读到的左右手标记。`HandSide::Right` 为右手（1），`HandSide::Left` 为左手（2），`HandSide::Unset` 为未设置或旧固件未提供（0）。连接后可用 `queryHandSide(&side)` 重新读取标记。

## 多台设备与断开连接

- 每台手使用独立的 `a3::A3HandApi` 实例，并传入各自的串口或 IP。左右手标记用于连接后核对。同一个实例会先关闭已有连接，再尝试打开新链路。
- `connected()` 查询当前链路是否仍打开且 SDK 尚未检测到掉线。要确认电机反馈，读取 `telemetrySnapshot()` 的 `fresh` 与 `rx_mask`，或用 `waitOnline(mask, timeout_ms, &err)` 等待实际安装的自研电机槽位上线。
- 用 `disconnect()` 停止连续发送并关闭当前链路。实例析构时也会释放连接。对于正在运行的设备，应先按应用的停机流程处理电机，再关闭链路。
- 可用 `setDisconnectCallback()` 接收 SDK 检测到的意外掉线。回调中记录原因或通知应用控制线程，回调返回后再由控制线程发起重连。重连成功后重新确认遥测和设备状态，再由应用决定是否恢复发送。

## 常见问题

连接接口返回 `false` 时，可以通过输出参数 `err` 或 `lastError()` 查看错误说明，通过 `lastErr()` 获取 `a3::Err` 枚举。

| 现象或错误 | 排查方法 |
| --- | --- |
| `Err::NoPort` | 自动连接未识别到 H7 串口。检查数据线和端口列表。如果系统能看到目标串口，可直接传入端口名。 |
| `Err::NoEth` | 扫描范围内未找到目标 TCP 端口。确认 H7 已取得 IP，电脑和设备在同一网段。网线直连时，检查电脑网卡是否设为 `192.168.192.1/24`，并等待设备切换到静态地址后重试。已知 IP 时可直接连接。 |
| `Err::Io` | 如果连接在打开链路时失败，检查串口名、串口权限和占用情况，或检查 IP、端口和网线。 |
| `Err::FwTimeout` | 已尝试查询 H7 固件，但未在限时内收到应答。核对连接端点，确认同一台手只用一条控制链路，并检查固件是否支持 `FUN 0x01`。 |
| `Err::FwIncompatible` | 设备已应答。核对 H7 APP 和协议主版本，使用与 SDK 兼容的固件。 |
| 已连接但示例显示无电机在线 | H7 握手已经完成。检查电机供电、CAN 连接以及最新遥测中的槽位在线状态。 |
