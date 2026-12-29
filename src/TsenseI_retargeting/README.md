# 手部关键点与正向运动学

手势工作台通过 [手型配置](../hand_profiles.py) 选取对应手侧的 URDF 和 21 点标定文件。[SDK 适配器](../a32_kinematics/native_retarget.py) 调用 [TsenseIRetarget](../../vendor/tsensei-retarget) 求解关节角。

本目录提供标定和预览所需的工具。

- `landmarks.py` 定义 21 个点的编号、手指连接关系和掌宽计算。
- `fk/` 解析 URDF 和标定数据，按关节角计算连杆位姿、关键点位置及雅可比矩阵。

网页启动脚本已配置 `src` 导入路径。单独运行 Python 时，可在项目根目录用以下命令检查左手零位的 21 个点。

```bash
PYTHONPATH=src .venvs/track/bin/python - <<'PY'
from hand_profiles import load_hand_profile
from TsenseI_retargeting.fk import RobotKeypointFK

profile = load_hand_profile()
fk = RobotKeypointFK(profile.path("urdf", "left"), profile.path("keypoints", "left"))
print(fk.compute())
PY
```

在[手势工作台](../../README.md)中打开标定页，可预览和保存左右手的 21 个关键点。
