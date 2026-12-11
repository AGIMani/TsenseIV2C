#pragma once

#include "a3/A3Export.h"
#include "a3/Types.h"

namespace a3 {

/** A3.2 机构顺序的 20 个关节，与 a32 几何模型一致。 */
constexpr int kJointNum = 20;

/**
 * 20 路机构关节，可直接当作数组下标。大拇指没有 PIP，下标 3 是拇指 DIP（槽 #16）。
 *
 *  0 JointThumbRoll  拇指旋转块  MIT 1   0°–130°（项目 CAD）
 *  1 JointThumbFlex  拇指屈伸    MIT 0   0°–100°（项目 CAD）
 *  2 JointThumbMcp   拇指 MCP    槽 #17  0°–90°，中电机，0–16.939022 mm
 *  3 JointThumbDip   拇指 DIP/IP 槽 #16  0°–90°，小电机，0–12.437477 mm
 *  4–7  食指 MCP / 侧摆 / PIP / DIP     槽 #13 / #15 / #12 / #11
 *  8–11 中指 MCP / 侧摆 / PIP / DIP     槽 #10 / #14 / #9 / #8
 * 12–15 无名指 MCP / 侧摆 / PIP / DIP   槽 #5 / #7 / #4 / #3
 * 16–19 小拇指 MCP / 侧摆 / PIP / DIP   槽 #2 / #6 / #1 / #0
 *
 * 侧摆为 ±20°（项目 CAD）。四指 MCP 用大电机，四指 PIP 与拇指 MCP 用中电机，
 * 四指 DIP 与拇指 IP 用小电机。
 * 下标 0、1 的输出是外置电机输出轴角度，由 setJointAnglesDeg 交给 setMit。
 */
enum Joint : int {
    JointThumbRoll = 0,
    JointThumbFlex = 1,
    JointThumbMcp = 2,
    JointThumbDip = 3,
    JointIndexMcp = 4,
    JointIndexYaw = 5,
    JointIndexPip = 6,
    JointIndexDip = 7,
    JointMiddleMcp = 8,
    JointMiddleYaw = 9,
    JointMiddlePip = 10,
    JointMiddleDip = 11,
    JointRingMcp = 12,
    JointRingYaw = 13,
    JointRingPip = 14,
    JointRingDip = 15,
    JointPinkyMcp = 16,
    JointPinkyYaw = 17,
    JointPinkyPip = 18,
    JointPinkyDip = 19,
};

static_assert(JointPinkyDip + 1 == kJointNum, "Joint enumerators must cover kJointNum");

/**
 * 关节角（度）→ 执行器指令。下标见 Joint。
 * 直线关节输出毫米，为相对 0° 的正行程。三条连杆：四指 MCP（大）；四指 PIP 与拇指 MCP（中）；
 * 四指 DIP 与拇指 IP（小）。项目 CAD 将四指屈伸限制在 0–1.57 rad，拇指屈伸为 0°–90°，超出端点按端点计算。0° 为 0 mm，90° 为该连杆行程上限。
 * 下发和反馈都用均匀线性查表。角度→行程的插值误差不超过 1e-9 m，行程→角度不超过 1e-6°。
 * 旋转关节输出度。角度非有限，或旋转关节超出机构范围时返回 false，out 不变。
 */
A3_API bool anglesDegToActuator(const float angle_deg[kJointNum], float out[kJointNum]) noexcept;

/**
 * 执行器反馈 → 关节角（度）。直线为 mm，旋转为 deg。
 * 电机反馈是 float32。限位附近允许 1e-5 mm（直线）或 1e-6 rad（旋转）的边界容差，
 * 容差内先钳回行程再反算；超出容差返回 false，angle_deg 不变。
 */
A3_API bool actuatorToAnglesDeg(const float actuator[kJointNum], float angle_deg[kJointNum]) noexcept;

/**
 * 把 20 路执行器指令填进 USB 自研槽和两台外置电机。
 * 直线为 mm，旋转为 deg。映射与 A3.2 左手槽表一致。
 */
A3_API bool actuatorToHand(const float actuator[kJointNum],
                           float self_out[kSelfMotorNum],
                           float mit_out[kMitMotorNum]) noexcept;

}  // namespace a3
