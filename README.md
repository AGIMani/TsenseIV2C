# 达显身手 — 原生 Ubuntu 网页版

首先阅读 [Ubuntu 安装与启动说明](README-UBUNTU.txt)。此迁移副本面向 Ubuntu 24.04 LTS、x86_64、Python 3.12。

网页手势工作台、动作播放和标定仅支持 A3.2 v1.2，左右手均可选择。手势页面提供 Mink 自碰撞避让与关闭保护两种模式；动作播放页面不提供碰撞避让。动作播放的控制后台为纯 Python 会话、线程和事件循环，不依赖 Qt。

## 安装和启动

按照安装说明准备系统依赖后：

    bash scripts/install.sh all
    bash scripts/start-track.sh

只用手势工作台可将 `all` 改为 `track`。V2C 已包含 A3.2 v1.2 的左右手模型、标定和 Linux x86_64 版 Retarget 运行库（`3feab70`）。安装时会从 [本地安装包](vendor/sdk-packages) 校验并加载动态库，分别试算左右手。无需登录 GitHub 或下载其他手型仓库。Python 和网页依赖仍需联网安装。

可用 `bash scripts/start-track.sh --check` 离线检查左右手求解，检查时无需接入设备。

手势工作台地址：https://127.0.0.1:8766/ 。

另一个终端可运行：

    bash scripts/start-play.sh

动作播放地址：http://127.0.0.1:8765/ 。分别选择新机的实际设备和手别。

Wuji、Leap Motion、USB 权限和 A3.2 驱动重建步骤都在安装说明中。环境、历史运行日志和旧部署凭据不包含在包内。

## 主要目录

- online_control/online_motion_track：手势工作台、标定及浏览器输入。
- online_control/online_motion_play：动作管理和本机原生 SDK 播放。
- src：协议、驱动、运动学和重定向接口。
- vendor/sdk-packages：Retarget 与 Manus 运行库安装包。Retarget 的算法实现仅以动态库提供。
- assets、profiles、configs、motion：模型、标定、配置和动作。
- scripts/ 提供安装、启动和设备权限脚本。
- migration/ubuntu/ 保存依赖清单、设备规则和迁移记录。

[验证记录](migration/ubuntu/VALIDATION.txt) 说明重构范围与软件检查结果。真实设备在新机上的驱动、USB 采集及动作联动需要现场验收。
根目录的 docs、output、tests 和 tools 仅在开发机保留。安装和启动无需这些目录。
