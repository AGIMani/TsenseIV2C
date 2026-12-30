# 达显身手 · Ubuntu 网页版

适用环境为 **Ubuntu 24.04 LTS、x86_64、Python 3.12**。Track 和 Play 使用独立的 Python 环境，均无需 Qt。

- **Track** 支持 A3.2 v1.2 和 A3.2 PIP295 的左右手跟踪、21 点标定、反馈和下发。PIP295 右手由左手镜像生成，使用独立标定文件。首次使用请在动态标定页核对标定点。
- **Play** 支持 A3.2 v1.2 左右手动作编辑和播放。碰撞避让仅在 Track 中提供。

## 从 GitHub 安装

先安装 Git，再获取项目。在项目目录运行以下命令，查看并安装缺少的系统依赖。

```bash
git clone https://github.com/AGIMani/TsenseIV2C.git
cd TsenseIV2C
bash scripts/install.sh --help
```

按 [Ubuntu 安装说明](README-UBUNTU.txt) 装好系统依赖后，以普通用户安装并自检。自检无需连接设备。

```bash
bash scripts/install.sh all
bash scripts/start-track.sh --check
bash scripts/start-play.sh --check
```

只需一个工作台时，将 `all` 换成 `track` 或 `play`，只运行对应的自检和启动命令。Python 和网页依赖需要联网下载。[运行库安装包](vendor/sdk-packages) 已包含 Retarget `3feab70` 和 Manus 3.1.1，模型和标定随仓库提供，无需访问其他私有仓库。安装器会核对 SDK 包及文件清单。

## 启动

| 工作台 | 命令 | 本机地址 |
| --- | --- | --- |
| Track | `bash scripts/start-track.sh` | [手势工作台](https://127.0.0.1:8766/) |
| Play | `bash scripts/start-play.sh` | [动作播放](http://127.0.0.1:8765/) |

两个服务可在不同终端启动。使用机械手时，同一台手只连接一个控制服务。请先检查模型、手别和标定，再按需手动开启下发。

- **网线直连**。在新电脑上用 `nmcli connection show` 确认专用有线连接名称。启动 Track 时通过 `HAND_ETH_PROFILE` 指定该名称，默认使用 `Wuji Left`。脚本在匹配的有线配置中保留原地址并追加 `192.168.192.1/24`。在网页选择 ETH TCP，填写机械手实际 IP，端口为 5001。详见 [Ubuntu 安装说明第四节](README-UBUNTU.txt)。
- **Manus**。在[手套页面](https://127.0.0.1:8766/?source=manus)选择手别。Manus 提供原始骨架，工作台提取 21 个关键点交给共用的 Retarget 求解，录制保留原始数据。
- **其他设备**。Wuji、Quest、相机、Leap Motion 和 USB 权限配置见 [Ubuntu 安装说明](README-UBUNTU.txt)。Leap Motion 还需要单独安装厂商的 Linux 服务。

网页部署请参阅 [Track 部署说明](online_control/online_motion_track/DEPLOY.md)。本机虚拟环境、录制日志、证书和设备权限不会随 Git 迁移。
