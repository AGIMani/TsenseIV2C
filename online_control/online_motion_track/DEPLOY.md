# A3.2 手势网页部署

手势工作台支持 `A3.2_v1.2` 和 `A3.2_PIP295`，左右手均可选择。碰撞选项为 Mink 自碰撞避让和关闭检测；选择直控时固定关闭碰撞检测。Mink 由网页求解进程调用 C++ 库 `liba32_mink.so` 完成，使用 track 环境的 MuJoCo 和 Ruckig，原生下发进程不加载碰撞模型。动作播放独立运行，不提供碰撞避让。

## 本机运行

在 Ubuntu 项目根目录按 `README-UBUNTU.txt` 安装，分别使用 `.venvs/track` 和 `.venvs/play`。手势服务使用：

```bash
bash scripts/start-track.sh
```

浏览器访问 `https://127.0.0.1:8766/`。原生 SDK、USB 权限及输入设备说明见根目录安装文档。控制机械手需要在运行 Python 服务的本机页面连接 SDK；不需要 Qt 或浏览器串口桥接。

## 生成部署包

先安装手势网页的浏览器依赖和 track 环境，然后在项目根目录构建并打包：

```bash
bash src/a32_driver/build_native_linux.sh
.venvs/track/bin/python online_control/online_motion_track/package.py --stage /tmp/tsensei-hand-full --full
```

`--full` 包含 C++ Mink 求解库、随附的 DAQP 源码与许可以及两种手型的左右手模型和标定。新建目标目录后，在部署环境安装包内 `requirements-full.txt`，并运行：

```bash
python server.py --check --collision-mode mink
```

`--output` 生成的归档包含配套的 Retarget 二进制安装包。`--stage` 和 `deploy.sh` 在本地校验并安装运行库，用 A3.2 v1.2 左右手各试算一帧。部署账号无需私有仓库权限。

离线部署时还需将 Manus 3.1.1 的 ZIP 放在解压目录的 `app/vendor/sdk-packages/`，缺包时安装器将从 V2C 的固定提交下载。

`deploy.sh` 还会安装系统依赖并在服务虚拟环境中编译 Manus 绑定。手动使用 `--stage` 时，若要启用 Manus，请安装 Python 开发头文件、CMake、C++ 编译器、libudev1、libusb-1.0-0 和 libzmq5，进入生成目录，使用服务环境执行以下命令。

```bash
python -m pip install -r app/requirements-manus.txt
bash app/scripts/build_manus.sh "$(command -v python)"
```

不带 `--full` 的轻量包仅支持关闭碰撞检测，适用于无需避碰的预览；其中不包含完整的碰撞检查模块。两个包都不包含旧型号的网页控制实现和模型资源。

## 服务器部署

`deploy.sh` 提供 systemd 和可选 Caddy 配置，需要目标 Ubuntu 主机、DNS 和管理员权限。要部署包含 Mink 的完整包，在源码目录或从完整包运行：

```bash
sudo bash deploy.sh --domain hand.example.com --full
```

使用现有 HTTPS 代理时可附加 `--no-caddy`，并将请求代理到本机服务端口。脚本在切换服务前创建独立环境，安装依赖，验证左右手与 Mink，再检查健康状态。该脚本启用 `--public`：远程网页用于预览，服务端不提供实机 USB 控制或服务器端录制。需要本机 SDK 控制时使用上面的本机运行方式。

部署失败时查看 `systemctl status tsensei-hand-web` 和 `journalctl -u tsensei-hand-web`。这里的发布流程没有连接实体手或验证真实设备运动。
