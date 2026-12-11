#pragma once

#include "a3/A3Export.h"
#include "a3/Types.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace a3 {

constexpr uint8_t kDevTelem = 3;
constexpr uint8_t kFunHostInfo = 0x01;
constexpr uint8_t kFunHandTelem = 0x02;
constexpr uint8_t kFunBoardTelem = 0x03;
constexpr uint8_t kFunTouchData = 0x04;
constexpr uint8_t kFunTouchAck = 0x05;
constexpr uint8_t kFunProtect = 0x06;
constexpr uint8_t kFunHandSide = 0x10; /* 只读：payload op=0 */
constexpr uint8_t kFunTouchCmd = 0x30;
constexpr uint8_t kFunHandPosBatch = 0x20;
constexpr uint8_t kFunTouchIq = 0x12;
constexpr uint8_t kFunSelfPwr = 0x21;
constexpr uint8_t kFunSelfHoming = 0x22;
constexpr uint8_t kFunSelfPosPid = 0x23;
constexpr uint8_t kFunSelfCurPid = 0x24;
constexpr uint8_t kFunSelfSleep = 0x26;
constexpr uint8_t kFunSelfOtThresh = 0x27;
constexpr uint8_t kFunMitOcClear = 0x28;
constexpr uint8_t kFunSoftPower = 0x2D;
constexpr uint8_t kFunSelfVer = 0x29;
constexpr uint8_t kFunSelfLim = 0x2A;

constexpr uint16_t kHandBatchPayloadLen = 100;
/** FUN 0x12：seq + 18 个触键标志 + 18 个 int32 码值。 */
constexpr uint16_t kTouchIqPayloadLen = 91;
constexpr uint16_t kHandBatchWireLen = 108;
constexpr uint16_t kHandTelemHdrLen = 12;
constexpr uint16_t kHandTelemSlotBytes = 24;
constexpr uint16_t kHandTelemSelfLen = 444;
constexpr uint16_t kHandTelemPayloadLen = 484;
/** 仍接受的最短旧帧：seq + 两路 NTC + VIN。当前固件为 14 字节。 */
constexpr uint16_t kBoardTelemPayloadLen = 8;
constexpr uint16_t kBoardTelemPayloadLenFull = 14;
constexpr uint16_t kProtectPayloadLen = 8;
constexpr uint16_t kMitStatusBytes = 20;
constexpr uint16_t kHostInfoPayloadLen = 8;

inline float mitOutToMotor(float out_val) { return out_val * kMitGearRatio; }
inline float mitMotorToOut(float motor_val) { return motor_val / kMitGearRatio; }

A3_API uint16_t crc16Modbus(const uint8_t *data, size_t len);

A3_API std::vector<uint8_t> packAa55(uint8_t fun, const uint8_t *payload, size_t plen);

inline std::vector<uint8_t> packAa55(uint8_t fun, const std::vector<uint8_t> &payload) {
    return packAa55(fun, payload.empty() ? nullptr : payload.data(), payload.size());
}

A3_API std::vector<uint8_t> packHostInfo();

/** FUN 0x10 读取左右手。只组 op=0，不会写入 Flash。 */
A3_API std::vector<uint8_t> packHandSideQuery();

/** 解析 FUN 0x10 应答。status=0 且 side 为 0/1/2 时成功。 */
A3_API bool parseHandSide(const uint8_t *payload, size_t plen, HandSide *side, uint8_t *status = nullptr);

/**
 * FUN 0x12 → CAN 0x212。91 字节：seq，18 个触键标志，18 个 int32 小端码值。
 * 电机不回复。touched 须为 0 或 1，本函数不检查。
 */
A3_API std::vector<uint8_t> packTouchIq(uint8_t seq, const TouchIqFeed slots[kSelfMotorNum]);

/** Pack 108B 0x20. mit_* are motor-side (output-axis values must already be ×50). */
A3_API void packHandBatch(uint8_t *wire108,
                          uint8_t seq,
                          const float self_pos[kSelfMotorNum],
                          const float mit_pos_motor_deg[kMitMotorNum],
                          const float mit_vel_motor_rpm[kMitMotorNum],
                          const float mit_iq_a[kMitMotorNum]);

/**
 * USB requests below do not carry the CAN origin byte. H7 writes 0x01 at
 * 0x221[3], 0x222[6], 0x223[1], 0x224[1], 0x226[1] and 0x209[9]. The motor
 * confirms with 0x02 on the same ID. H7 forwards that on the same FUN:
 * 0x21 = 5B bus,node,cmd,drv,0x02; 0x22/0x26 = 4B bus,node,cmd,0x02;
 * 0x23/0x24/0x27 = 3B bus,node,0x02.
 */
A3_API std::vector<uint8_t> packSelfPwr(uint8_t bus, uint8_t node, uint8_t cmd, uint8_t drv = kPwrDrvAll);
A3_API std::vector<uint8_t> packSelfHoming(uint8_t bus, uint8_t node, uint8_t cmd, float iq_seek);
A3_API std::vector<uint8_t> packSelfPosPid(uint8_t bus, uint8_t node, float kp, float ki, float kd);
A3_API std::vector<uint8_t> packSelfCurPid(uint8_t bus, uint8_t node,
                                           float id_kp, float id_ki, float id_kd,
                                           float iq_kp, float iq_ki, float iq_kd);
/** FUN 0x26 → CAN 0x226. cmd 1 = sleep, 2 = wake. node 0xFF is one broadcast frame. Confirm is 4B bus,node,cmd,0x02. */
A3_API std::vector<uint8_t> packSelfSleep(uint8_t bus, uint8_t node, uint8_t cmd);
/** FUN 0x27 → CAN 0x209. Temps in °C. node 0xFF is a bus broadcast. Motor confirm is FUN 0x27, 3B bus,node,0x02. */
A3_API std::vector<uint8_t> packSelfOtThresh(uint8_t bus, uint8_t node,
                                             float power_off_c, float recover_c);
/** FUN 0x28. which is 0=MIT1, 1=MIT2, or 0xFF=both. H7 handles it and does not answer. */
A3_API std::vector<uint8_t> packMitOcClear(uint8_t which);
/** FUN 0x2D, 1 byte. cmd is kSoftPowerQuery / Off / On. H7 answers 2 bytes: status, state. */
A3_API std::vector<uint8_t> packSoftPower(uint8_t cmd);
A3_API bool parseSoftPower(const uint8_t *payload, size_t plen, SoftPower *out);
/** FUN 0x29, 4 B. One slot. Linear goes to CAN 0x20A; rotary to 0x311 / 0x4FF. */
A3_API std::vector<uint8_t> packSelfVerQuery(uint8_t bus, uint8_t node);
/**
 * 12 B FUN 0x29 reply. rotary selects the layout: linear is version/bank/image,
 * rotary is image/app/boot. image polarity differs; see MotorVersion.
 */
A3_API bool parseMotorVersion(const uint8_t *payload, size_t plen, bool rotary, MotorVersion *out);
/** FUN 0x2A read, 4 B, op=0. One slot. CAN 0x20D. */
A3_API std::vector<uint8_t> packSelfLimRead(uint8_t bus, uint8_t node);
/** FUN 0x2A save, 24 B, op=1. */
A3_API std::vector<uint8_t> packSelfLimSave(uint8_t bus, uint8_t node, float limit_a,
                                            float power_off_c, float recover_c,
                                            uint32_t off_ms, uint32_t recover_ms);
/** 28 B FUN 0x2A reply. */
A3_API bool parseCurrentLimit(const uint8_t *payload, size_t plen, CurrentLimit *out);
A3_API std::vector<uint8_t> packTouchCmd(uint8_t src, uint8_t cmd, const uint8_t *data, size_t n);

A3_API std::vector<std::vector<uint8_t>> popAa55Frames(std::vector<uint8_t> &buf,
                                                       size_t max_total = 2048);

struct FrameView {
    uint16_t plen = 0;
    uint8_t dev = 0;
    uint8_t fun = 0;
    const uint8_t *payload = nullptr;
};

A3_API bool parseFrame(const std::vector<uint8_t> &raw, FrameView *out);

A3_API bool parseHostInfo(const uint8_t *payload, size_t plen, FwInfo *out);

A3_API bool parseHandTelem(const uint8_t *payload, size_t plen,
                           std::array<SelfTelem, kSelfMotorNum> *self,
                           std::array<MitTelem, kMitMotorNum> *mit,
                           uint16_t *seq, uint32_t *tick_ms,
                           bool rot_abs = false);

A3_API bool parseBoardTelem(const uint8_t *payload, size_t plen, BoardTelem *out);
A3_API bool parseProtect(const uint8_t *payload, size_t plen, ProtectEvent *out);

A3_API bool parseTouchData(uint8_t cmd, const uint8_t *data, size_t n, TouchSlot *out);

A3_API std::string decodeHomingOrTheta(float value);
A3_API std::string decodeTempCenti(int16_t centi);
A3_API std::string decodeVinMv(uint16_t mv);
A3_API std::string decodeGravIq(int16_t ma);
A3_API std::string fmtMitState(uint8_t st);
A3_API std::string fmtMitCalib(uint8_t st);
A3_API std::string fmtMitMode(uint8_t mode);
A3_API std::string fmtMitType(uint8_t mtype);
A3_API std::string fmtMitFaults(uint32_t fault);
A3_API std::string fmtProtect(bool over_temp, bool over_current);
A3_API std::string fmtTouchAck(uint8_t ack);

} // namespace a3
