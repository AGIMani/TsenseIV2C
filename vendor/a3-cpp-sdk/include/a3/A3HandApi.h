#pragma once

#include "a3/A3Export.h"
#include "a3/ITransport.h"
#include "a3/Stroke.h"
#include "a3/Types.h"
#include "a3/Version.h"

#include <array>
#include <functional>
#include <memory>
#include <string>

namespace a3 {

class A3_API A3HandApi {
public:
    using TelemCallback = std::function<void()>;
    using DisconnectCallback = std::function<void(Err code, const std::string &reason)>;

    A3HandApi();
    ~A3HandApi();
    A3HandApi(const A3HandApi &) = delete;
    A3HandApi &operator=(const A3HandApi &) = delete;
    A3HandApi(A3HandApi &&) = delete;
    A3HandApi &operator=(A3HandApi &&) = delete;

    bool connectUsb(const std::string &port, std::string *err = nullptr);
    /** First H7 CDC port (VID 0483:5740 / "USB Serial Device"). */
    bool connectUsbAuto(std::string *err = nullptr);
    bool connectEth(const std::string &host, uint16_t port = 5001, std::string *err = nullptr);
    /**
     * Scan local IPv4 subnets for TCP `port` and connect the first H7 that answers FUN 0x01.
     * With multiple devices on the subnet, confirm the target's IPv4 address and pass it to
     * connectEth().
     */
    bool connectEthAuto(uint16_t port = 5001, std::string *err = nullptr);
    /** Custom transport (sim / replay). Does not query firmware. */
    bool attach(std::unique_ptr<ITransport> t, std::string *err = nullptr);
    void disconnect();
    bool connected() const;

    /**
     * Query H7 FUN 0x01. connectUsb / connectEth already perform this query.
     * attach() skips this. Do not call from a telemetry callback.
     */
    bool handshake(int timeout_ms = 1500, std::string *err = nullptr);
    FwInfo firmware() const;

    /**
     * Read the left/right flag stored on the H7 (FUN 0x10, op=0).
     * Does not write Flash. Do not call from a telemetry callback.
     * 0=unset, 1=right, 2=left. After handshake, firmware().hand_side is the
     * same flag from FUN 0x01 byte 6.
     */
    bool queryHandSide(HandSide *side, int timeout_ms = 1500, std::string *err = nullptr);

    /** Linear mm / rotary deg; finite values are clamped. Invalid input leaves targets unchanged.
     * Setters return false and set lastErr() on invalid arguments. Success clears lastErr().
     */
    /**
     * 20 个机构关节角（度）。下标见 Stroke.h 的 Joint。
     * 直线换成毫米后写入自研槽。下标 0、1 换成输出轴角度后写入两台外置电机，速度和电流前馈为 0。
     * 下标 0 是 MIT 1，项目 CAD 范围 0°–130°；下标 1 是 MIT 0，项目 CAD 范围 0°–100°。
     * 换算结果经 setHandTargets 一次提交，18 路自研槽和两台外置电机同时生效。
     * 每次调用都重写这两台外置电机的目标。需要非零速度、电流，或上述范围以外的角度时，只调用 setMit。
     * 直线越界按端点计算。旋转越界返回 false，已有目标不变。
     */
    bool setJointAnglesDeg(const float angle_deg[kJointNum]);
    /**
     * 一次提交 18 路自研槽和两台外置电机。先校验并限幅，再在同一把锁里写入。
     * 空指针，或任一位置、速度、电流不是有限数时返回 false，两组目标都保持原值。
     * 自研槽按槽位表限幅，外置电机位置限幅 ±180°。速度、电流原样保存。
     * 只改其中一部分时仍用 setPositions、setMit 或 setMitAll。
     */
    bool setHandTargets(const float self_pos[kSelfMotorNum], const MitCmd mit[kMitMotorNum]);
    bool setPositions(const float self_pos[kSelfMotorNum]);
    /**
     * 外置电机输出轴角度（度）和转速（rpm）。减速比 ×50 在内部完成，位置允许 ±180°。
     * idx 0 对应关节下标 1（拇指屈伸），idx 1 对应关节下标 0（拇指旋转块）。
     * setJointAnglesDeg 会重写这两台电机的目标。
     */
    bool setMit(int idx, float pos_out_deg, float vel_out_rpm, float iq_a);
    bool setMitAll(const MitCmd mit[kMitMotorNum]);

    bool sendOnce(std::string *err = nullptr);
    bool startStream(int hz = 500, std::string *err = nullptr);
    void stopStream();
    bool streaming() const;
    int streamHz() const;
    double txHz() const;
    double rxHz() const;

    /**
     * Enable, home, position PID, current PID, CAN sleep and over-temp threshold return
     * after the motor confirms. H7 sends origin 0x01; the motor answers 0x02 on the same
     * CAN ID. H7 forwards that on the same USB FUN. Timeout is 300 ms.
     * CAN3 slot #17 is commanded as USB node 2. A confirm whose motor_id is 2 or 5 matches
     * that slot. Passing node 5 as the command address is rejected.
     * queryMotorVersion waits up to 800 ms. readCurrentLimit / saveCurrentLimit wait up to
     * 1500 ms. A non-zero limit status fails the call and still fills the result.
     * clearMitOvercurrent returns when the frame is written. H7 does not answer.
     * softPower waits up to timeout_ms (default 800 ms) for the FUN 0x2D reply.
     * A non-zero status fails the call and still fills *out when a reply arrived.
     */
    bool enable(uint8_t bus, uint8_t node, bool on, uint8_t drv = kPwrDrvAll, std::string *err = nullptr);
    bool enableSlot(int slot, bool on, uint8_t drv = kPwrDrvAll, std::string *err = nullptr);
    bool enableBusKind(int bus, bool rotary, bool on, uint8_t drv = kPwrDrvAll, std::string *err = nullptr);
    bool home(uint8_t bus, uint8_t node, IqSeekCounts iq, std::string *err = nullptr);
    bool homeSlot(int slot, IqSeekCounts iq, std::string *err = nullptr);
    bool homeBusKind(int bus, bool rotary, IqSeekCounts iq, std::string *err = nullptr);
    bool homeReset(uint8_t bus, uint8_t node, std::string *err = nullptr);
    bool homeResetSlot(int slot, std::string *err = nullptr);
    bool setPosPid(int slot, float kp, float ki, float kd, std::string *err = nullptr);
    bool setCurPid(int slot,
                   float id_kp, float id_ki, float id_kd,
                   float iq_kp, float iq_ki, float iq_kd,
                   std::string *err = nullptr);
    /**
     * Clear the MIT over-current latch (FUN 0x28, 1 byte). which is 0=MIT1, 1=MIT2,
     * or kMitOcAll. H7 does not forward this to CAN and does not answer.
     * While fault bit 3 is still set, H7 leaves the latch and does not enable that drive.
     * True means the frame was written.
     */
    bool clearMitOvercurrent(uint8_t which, std::string *err = nullptr);
    /**
     * FUN 0x2D。cmd 为 kSoftPowerQuery、kSoftPowerOff 或 kSoftPowerOn。
     * 关机卸力并关掉关节和手指 12V，USB/ETH 保持。恢复不重新使能电机。
     * 默认等 800 ms。不要在遥测回调里调用。
     */
    bool softPower(uint8_t cmd, SoftPower *out = nullptr, int timeout_ms = 800,
                   std::string *err = nullptr);
    /**
     * 批量触键 IQ 前馈，FUN 0x12 → CAN 0x212。18 个自研槽，不是皮肤触觉，也不是 MIT。
     * touched 只能是 0 或 1。iq_counts 是有符号码值，原样下发，不是安培。
     * 标志为 0 时电机撤销该槽前馈。电机不回复；返回 true 只表示帧已写出。
     * CAN1/CAN2 按节点 1–8 填 NUM=8。CAN3 的 #17 同时写入节点 2 和节点 5。
     */
    bool setTouchIqFeed(const TouchIqFeed slots[kSelfMotorNum], std::string *err = nullptr);
    /**
     * FUN 0x29, one slot. Linear motors answer on CAN 0x20A; rotary motors on 0x4FF.
     * Default wait is 800 ms. H7 itself drops the query after 50 ms with no reply.
     */
    bool queryMotorVersion(int slot, MotorVersion *out, int timeout_ms = 800,
                           std::string *err = nullptr);
    /** FUN 0x2A read. One slot. Default wait is 1500 ms. H7 drops the request after 1 s. */
    bool readCurrentLimit(int slot, CurrentLimit *out, int timeout_ms = 1500,
                          std::string *err = nullptr);
    /**
     * FUN 0x2A save. limit_a must be > 0 and <= kLimCurrentMaxA.
     * Temperatures must satisfy -40 <= recover_c < power_off_c <= 150.
     * On a reply with status != 0 the call fails and *out still holds the motor's current values.
     */
    bool saveCurrentLimit(int slot, float limit_a, float power_off_c, float recover_c,
                          uint32_t off_ms, uint32_t recover_ms, CurrentLimit *out = nullptr,
                          int timeout_ms = 1500, std::string *err = nullptr);
    /**
     * CAN 0x226 sleep/wake. enter=true is cmd 1. bus/node 0xFF is one broadcast frame per bus.
     * Returns after each motor's origin 0x02. Address is the USB node (CAN3 #17 is node 2).
     */
    bool setCanSleep(uint8_t bus, uint8_t node, bool enter, std::string *err = nullptr);
    bool setCanSleepSlot(int slot, bool enter, std::string *err = nullptr);
    /** Over-temp trip/recover °C. bus/node 0xFF is one CAN 0x209 broadcast per bus. Returns after each motor's origin 0x02. */
    bool setOtThresh(uint8_t bus, uint8_t node, float power_off_c, float recover_c,
                     std::string *err = nullptr);
    bool setOtThreshSlot(int slot, float power_off_c, float recover_c, std::string *err = nullptr);
    bool sendTouch(uint8_t src, uint8_t cmd, const uint8_t *data, size_t n, std::string *err = nullptr);
    /** 一键清零的采集窗口。这段时间内每个点的最高值作为基准。 */
    static constexpr int kTouchZeroWindowMs = 3000;
    /**
     * 采集 window_ms 内各手指有效部位的逐点最高值，存成基准。
     * 之后 touch() 返回相对基准的增量，小于 0 的点为 0。
     * 不发给 H7。窗口内没有有效数据时返回 false，已有基准保持不变。
     * 不要在遥测回调里调用。
     */
    bool zeroTouch(std::string *err = nullptr, int window_ms = kTouchZeroWindowMs);
    void clearTouchZero();
    /** 已保存基准的部位数。0 表示未清零。 */
    int touchZeroParts() const;

    /**
     * Wait until rx_mask covers every bit in mask. Use the slots your hand actually has,
     * not kSelfOnlineMaskAll unless all 18 motors are present. timeout_ms=0 is a poll.
     * Do not call from a telemetry callback.
     */
    bool waitOnline(uint32_t mask, int timeout_ms, std::string *err = nullptr);
    bool waitSlotOnline(int slot, int timeout_ms, std::string *err = nullptr);
    /**
     * Wait until this command's homing finishes: packed DONE, or electrical-angle
     * mode (Theta). On linear joints Theta is sent only after mechanical homing
     * locks the zero and enables the position loop. Rotary joints keep packed DONE.
     * After home / homeSlot / homeBusKind, a SEEK or RELEASE sample from this command
     * must arrive first. A SEEK already in progress does not count until the slot
     * leaves SEEK/RELEASE and enters it again. A DONE or theta value already on the
     * link does not count. After a successful homeReset, the homing state must change
     * before DONE counts.
     * ERR in telemetry fails immediately. Do not call from a telemetry callback.
     */
    bool waitHomeDone(int slot, int timeout_ms, std::string *err = nullptr);
    /**
     * Stop the 0x20 stream and broadcast driver-off (0x21 cmd=2, bus=node=0xFF).
     * This is "disable sent", not "motion settled" and not a homing reset.
     * Rotary firmware stops the bridge and, if it was SEEK, returns the status to WAIT.
     * Linear firmware only raises DRVOFF; the homing state machine keeps running and
     * can still reach DONE. Call homeResetSlot() before homing again. 0x02 keeps
     * arriving while the link is up; there is no separate disabled bit.
     * If the link is already dead, motors keep the last command.
     */
    bool estop(std::string *err = nullptr);

    std::array<SelfTelem, kSelfMotorNum> selfTelem() const;
    /** Atomic copy; stale data retains values but online/valid flags are cleared. */
    TelemetrySnapshot telemetrySnapshot() const;
    /** Last 0x06 per slot. Inactive when no frame for kProtectStaleMs. */
    std::array<ProtectEvent, kSelfMotorNum> protectTelem() const;
    std::array<MitTelem, kMitMotorNum> mitTelem() const;
    BoardTelem boardTelem() const;
    std::array<TouchSlot, kTouchSlotNum> touch() const;
    uint32_t rxMask() const;
    uint16_t telemSeq() const;
    uint32_t tickMs() const;
    uint64_t rxOk() const;
    Err lastErr() const;
    std::string lastError() const;
    static const char *version() noexcept { return sdkVersion(); }

    std::array<float, kSelfMotorNum> targetSelf() const;
    std::array<MitCmd, kMitMotorNum> targetMit() const;
    std::string linkName() const;

    /**
     * Called on the RX thread after 0x02 hand telemetry.
     * Only getters, target setters and callback setters may be called here.
     * Commands, lifecycle operations and waits are rejected while a callback is
     * running, including calls from another thread. Exceptions are caught.
     */
    void setTelemCallback(TelemCallback cb);
    /** Unexpected link loss; runs on RX, TX or sending caller. Same restrictions as telemetry callbacks.
     * Callback exceptions are caught and reported as Err::CallbackFailed.
     * Keep callbacks short; do not destroy the hand inside a callback.
     */
    void setDisconnectCallback(DisconnectCallback cb);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace a3
