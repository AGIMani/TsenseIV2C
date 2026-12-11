#include "a3/A3.h"
#include "a3/detail/Protocol.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#ifndef _WIN32
#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>
#endif

using namespace a3;

namespace {

void appendOriginEcho(const uint8_t *p, size_t n, std::vector<uint8_t> *rx) {
    if (!p || n < 8 || !rx) return;
    std::vector<uint8_t> raw(p, p + n);
    FrameView fv;
    if (!parseFrame(raw, &fv) || !fv.payload) return;
    if (fv.fun == kFunSoftPower && fv.plen == 1 && fv.payload[0] <= kSoftPowerOn) {
        const uint8_t pl[2] = {0, static_cast<uint8_t>(fv.payload[0] == kSoftPowerOff ? 1 : 0)};
        const auto frame = packAa55(kFunSoftPower, pl, 2);
        rx->insert(rx->end(), frame.begin(), frame.end());
        return;
    }
    if (fv.plen < 2) return;
    const uint8_t bus = fv.payload[0];
    const uint8_t node = fv.payload[1];
    auto emit = [&](uint8_t b, uint8_t nd) {
        std::vector<uint8_t> pl;
        if (fv.fun == kFunSelfPwr && fv.plen >= 4)
            pl = {b, nd, fv.payload[2], fv.payload[3], 0x02};
        else if ((fv.fun == kFunSelfHoming || fv.fun == kFunSelfSleep) && fv.plen >= 3)
            pl = {b, nd, fv.payload[2], 0x02};
        else if ((fv.fun == kFunSelfPosPid || fv.fun == kFunSelfCurPid || fv.fun == kFunSelfOtThresh) &&
                 fv.plen >= 2)
            pl = {b, nd, 0x02};
        if (fv.fun == kFunSelfVer && fv.plen == 4) {
            uint8_t ver[12]{};
            ver[0] = b;
            ver[1] = nd;
            const bool rotary = b <= 1 && (nd == 7 || nd == 8);
            if (rotary) {
                ver[2] = 1;
                ver[4] = 0x04;
                ver[5] = 0x03;
                ver[6] = 0x02;
                ver[7] = 0x01;
                ver[10] = 0x01;
            } else {
                ver[2] = 0x04;
                ver[3] = 0x03;
                ver[4] = 0x02;
                ver[5] = 0x01;
            }
            pl.assign(ver, ver + 12);
        } else if (fv.fun == kFunSelfLim && (fv.plen == 4 || fv.plen == 24)) {
            uint8_t body[28]{};
            body[0] = b;
            body[1] = nd;
            body[2] = fv.payload[2];
            body[4] = 5;
            body[5] = 1;
            body[6] = 2;
            if (fv.plen == 24) {
                std::memcpy(body + 8, fv.payload + 4, 20);
            } else {
                const float amps = 1.5f;
                const float off_c = 85.f;
                const float rec_c = 70.f;
                const uint32_t ms = 1000;
                std::memcpy(body + 8, &amps, 4);
                std::memcpy(body + 12, &off_c, 4);
                std::memcpy(body + 16, &rec_c, 4);
                std::memcpy(body + 20, &ms, 4);
                std::memcpy(body + 24, &ms, 4);
            }
            pl.assign(body, body + 28);
        }
        if (pl.empty()) return;
        const auto frame = packAa55(fv.fun, pl);
        rx->insert(rx->end(), frame.begin(), frame.end());
    };
    if (bus == kBusAll && node == kNodeAll) {
        for (uint8_t b = 0; b <= 2; ++b) {
            const uint8_t nmax = b == 2 ? 2 : 8;
            for (uint8_t i = 1; i <= nmax; ++i) emit(b, i);
        }
    } else if (node == kNodeAll && bus <= 2) {
        const uint8_t nmax = bus == 2 ? 2 : 8;
        for (uint8_t i = 1; i <= nmax; ++i) emit(bus, i);
    } else {
        emit(bus, node);
    }
}


int g_fails = 0;

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        if (!(cond)) {                                                                               \
            std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << "  " << #cond << "\n";            \
            ++g_fails;                                                                               \
        }                                                                                            \
    } while (0)

void wr_u16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

void wr_u32(uint8_t *p, uint32_t v) {
    wr_u16(p, static_cast<uint16_t>(v));
    wr_u16(p + 2, static_cast<uint16_t>(v >> 16));
}

void wr_f32(uint8_t *p, float v) { std::memcpy(p, &v, 4); }

float packed_home(uint8_t st) {
    uint8_t raw[4] = {0, 0, 0, st};
    float v = 0.f;
    std::memcpy(&v, raw, 4);
    return v;
}

class ReplayTransport : public ITransport {
public:
    bool open() override {
        std::lock_guard<std::mutex> lock(mu_);
        open_ = true;
        return true;
    }
    void close() override {
        std::lock_guard<std::mutex> lock(mu_);
        open_ = false;
    }
    bool send(const uint8_t *p, size_t n) override {
        std::lock_guard<std::mutex> lock(mu_);
        if (!open_) return false;
        if (fail_tx_at_ > 0 && tx_n_ + 1 == fail_tx_at_) {
            ++tx_n_;
            return false;
        }
        last_tx_.assign(p, p + n);
        ++tx_n_;
        appendOriginEcho(p, n, &rx_);
        return true;
    }
    size_t recv(uint8_t *p, size_t n, int) override {
        std::lock_guard<std::mutex> lock(mu_);
        if (!open_ || rx_.empty() || n == 0) return 0;
        const size_t k = std::min(n, rx_.size());
        std::memcpy(p, rx_.data(), k);
        rx_.erase(rx_.begin(), rx_.begin() + static_cast<std::ptrdiff_t>(k));
        return k;
    }
    bool isOpen() const override {
        std::lock_guard<std::mutex> lock(mu_);
        return open_;
    }
    std::string name() const override { return "replay"; }

    void push(const std::vector<uint8_t> &f) {
        std::lock_guard<std::mutex> lock(mu_);
        rx_.insert(rx_.end(), f.begin(), f.end());
    }
    std::vector<uint8_t> lastTx() const {
        std::lock_guard<std::mutex> lock(mu_);
        return last_tx_;
    }
    int txCount() const {
        std::lock_guard<std::mutex> lock(mu_);
        return tx_n_;
    }
    /** 1-based index of a send that should fail. 0 disables it. */
    void failSendNumber(int n) {
        std::lock_guard<std::mutex> lock(mu_);
        fail_tx_at_ = n;
    }

private:
    mutable std::mutex mu_;
    bool open_ = false;
    std::vector<uint8_t> rx_;
    std::vector<uint8_t> last_tx_;
    int tx_n_ = 0;
    int fail_tx_at_ = 0;
};

std::vector<uint8_t> make_hand_telem(uint32_t rx_mask, int slot, float homing, float pos = 1.25f) {
    std::vector<uint8_t> pl(kHandTelemSelfLen, 0);
    wr_u16(pl.data(), 7);
    wr_u16(pl.data() + 2, 0);
    wr_u32(pl.data() + 4, 1234);
    wr_u32(pl.data() + 8, rx_mask);
    uint8_t *off = pl.data() + kHandTelemHdrLen + slot * kHandTelemSlotBytes;
    wr_f32(off, homing);
    wr_f32(off + 4, pos);
    wr_f32(off + 8, 0.1f);
    wr_f32(off + 12, 0.2f);
    wr_f32(off + 16, pos);
    wr_u16(off + 20, 0);
    wr_u16(off + 22, 0x7FFF);
    return packAa55(kFunHandTelem, pl);
}

void test_protect() {
    uint8_t bad[] = {0, 5, 0, 0, 4, 0, 0, 0};
    uint8_t undef[] = {0, 5, 2, 1, 4, 0, 0, 0};
    uint8_t ok[] = {0, 5, 1, 0, 4, 0, 0, 0};
    uint8_t both[] = {2, 5, 1, 1, 0xFF, 0, 0, 0};
    ProtectEvent ev;
    CHECK(!parseProtect(bad, sizeof(bad), &ev));
    CHECK(!parseProtect(undef, sizeof(undef), &ev));
    CHECK(parseProtect(ok, sizeof(ok), &ev));
    CHECK(ev.active && ev.over_temp && !ev.over_current && ev.slot == 4 && ev.motor_id == 5);
    CHECK(fmtProtect(true, false) == "过温");
    CHECK(parseProtect(both, sizeof(both), &ev));
    CHECK(ev.slot == 17 && ev.over_temp && ev.over_current);
    CHECK(fmtProtect(true, true) == "过温+过流");

    A3HandApi hand;
    auto tr = std::make_unique<ReplayTransport>();
    auto *raw = tr.get();
    CHECK(hand.attach(std::move(tr)));
    raw->push(packAa55(kFunProtect, std::vector<uint8_t>(ok, ok + sizeof(ok))));
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    auto got = hand.protectTelem();
    CHECK(got[4].active && got[4].over_temp && !got[0].active);
    hand.disconnect();
}

void test_slots() {
    CHECK(slotIsRotary(6) && slotIsRotary(7) && slotIsRotary(14) && slotIsRotary(15));
    CHECK(!slotIsRotary(0) && !slotIsRotary(5) && !slotIsRotary(8) && !slotIsRotary(16));
    CHECK(std::string(slotUnit(0)) == "mm");
    CHECK(std::string(slotUnit(6)) == "deg");
    CHECK(std::string(slotKind(16)) == "linear");
    uint8_t bus = 0xFF, node = 0xFF;
    CHECK(slotToBusNode(0, &bus, &node) && bus == 0 && node == 1);
    CHECK(slotToBusNode(5, &bus, &node) && bus == 0 && node == 6);
    CHECK(slotToBusNode(6, &bus, &node) && bus == 0 && node == 7);
    CHECK(slotToBusNode(8, &bus, &node) && bus == 1 && node == 1);
    CHECK(slotToBusNode(14, &bus, &node) && bus == 1 && node == 7);
    CHECK(slotToBusNode(16, &bus, &node) && bus == 2 && node == 1);
    CHECK(slotToBusNode(17, &bus, &node) && bus == 2 && node == 2);
    CHECK(busNodeToSlot(0, 1) == 0);
    CHECK(busNodeToSlot(1, 8) == 15);
    CHECK(busNodeToSlot(2, 1) == 16);
    CHECK(busNodeToSlot(2, 2) == 17);
    CHECK(busNodeToSlot(2, 5) == 17);
    CHECK(busNodeToSlot(2, 3) < 0);
    CHECK(!slotToBusNode(18, &bus, &node));
    auto lin1 = busKindNodes(0, false);
    CHECK(lin1.size() == 6 && lin1[0] == 1 && lin1[5] == 6);
    auto rot1 = busKindNodes(0, true);
    CHECK(rot1.size() == 2 && rot1[0] == 7 && rot1[1] == 8);
    CHECK(busKindNodes(2, true).empty());
    CHECK(busKindNodes(2, false).size() == 2);
}

void test_homing() {
    SelfTelem s;
    s.online = true;
    s.homing_or_theta = packed_home(0);
    CHECK(homingState(s.homing_or_theta) == HomingState::Wait);
    CHECK(!homingIsDone(s) && !homingFailed(s));
    s.homing_or_theta = packed_home(1);
    CHECK(homingState(s.homing_or_theta) == HomingState::Seek);
    s.homing_or_theta = packed_home(2);
    CHECK(homingIsDone(s));
    s.homing_or_theta = packed_home(3);
    CHECK(homingFailed(s) && !homingIsDone(s));
    s.homing_or_theta = 1.25f;
    CHECK(homingState(s.homing_or_theta) == HomingState::Theta);
    CHECK(homingIsDone(s));
    float theta_lsb = 0.f;
    const uint8_t theta_bytes[4] = {0x01, 0x00, 0x80, 0x3F};
    std::memcpy(&theta_lsb, theta_bytes, 4);
    CHECK(homingState(theta_lsb) == HomingState::Theta);
    CHECK(decodeHomingOrTheta(theta_lsb).find("θ=") == 0);
    float spin = 0.f;
    const uint8_t spin_bytes[4] = {0x01, 100, 0x00, 0x02};
    std::memcpy(&spin, spin_bytes, 4);
    s.homing_or_theta = spin;
    CHECK(homingState(s.homing_or_theta) == HomingState::OpenSpin);
    CHECK(!homingIsDone(s));
    s.online = false;
    CHECK(!homingIsDone(s));
    CHECK(decodeHomingOrTheta(packed_home(0)) == "WAIT");
    CHECK(decodeHomingOrTheta(packed_home(2)) == "DONE");
}

void test_crc_and_pack() {
    const char *abc = "123456789";
    CHECK(crc16Modbus(reinterpret_cast<const uint8_t *>(abc), 9) == 0x4B37);

    auto pwr = packSelfPwr(0, 3, kCmdEnable, kPwrDrvAll);
    CHECK(pwr.size() == 12);
    CHECK(pwr[0] == 0xAA && pwr[1] == 0x55);
    CHECK(pwr[4] == kDevTelem && pwr[5] == kFunSelfPwr);
    CHECK(pwr[6] == 0 && pwr[7] == 3 && pwr[8] == 1 && pwr[9] == 3);
    CHECK(crc16Modbus(pwr.data(), pwr.size() - 2) ==
          static_cast<uint16_t>(pwr[pwr.size() - 2] | (pwr[pwr.size() - 1] << 8)));

    auto home = packSelfHoming(1, 8, kCmdHome, 80.f);
    CHECK(home.size() == 20 && home[5] == kFunSelfHoming && home[8] == kCmdHome);
    float iq = 0.f;
    std::memcpy(&iq, home.data() + 10, 4);
    CHECK(iq == 80.f);

    auto rst = packSelfHoming(0, 1, kCmdHomeReset, 0.f);
    CHECK(rst[8] == kCmdHomeReset);

    auto pid = packSelfPosPid(0, 7, 400.f, 0.f, 1.f);
    CHECK(pid.size() == 24 && pid[5] == kFunSelfPosPid);
    auto cur = packSelfCurPid(0, 1, 0.4f, 0.f, 0.f, 0.4f, 0.f, 0.f);
    CHECK(cur.size() == 36 && cur[5] == kFunSelfCurPid);
    auto verq = packSelfVerQuery(0, 7);
    CHECK(verq.size() == 12 && verq[5] == kFunSelfVer && verq[6] == 0 && verq[7] == 7);
    uint8_t lin[12] = {0, 3, 0x04, 0x03, 0x02, 0x01, 1, 0, 0, 0, 0, 0};
    MotorVersion mv;
    CHECK(parseMotorVersion(lin, 12, false, &mv) && mv.valid && !mv.rotary);
    CHECK(mv.version == 0x01020304u && mv.bank == 1 && mv.image == 0);
    uint8_t rot[12] = {0, 7, 1, 0, 0x04, 0x03, 0x02, 0x01, 0x00, 0x00, 0x01, 0x00};
    CHECK(parseMotorVersion(rot, 12, true, &mv) && mv.rotary && mv.image == 1);
    CHECK(mv.version == 0x01020304u && mv.boot_version == 0x00010000u);
    lin[7] = 3;
    CHECK(!parseMotorVersion(lin, 12, false, &mv));
    auto oc = packMitOcClear(kMitOcAll);
    CHECK(oc.size() == 9 && oc[5] == kFunMitOcClear && oc[6] == kMitOcAll);
    auto sp = packSoftPower(kSoftPowerOff);
    CHECK(sp.size() == 9 && sp[5] == kFunSoftPower && sp[6] == kSoftPowerOff);
    SoftPower soft;
    const uint8_t rsp[2] = {0, 1};
    CHECK(parseSoftPower(rsp, 2, &soft) && soft.valid && soft.status == 0 && soft.state == 1);
    CHECK(!parseSoftPower(rsp, 1, &soft));
    auto limr = packSelfLimRead(2, 2);
    CHECK(limr.size() == 12 && limr[5] == kFunSelfLim && limr[8] == kLimOpRead);
    auto lims = packSelfLimSave(0, 1, 1.25f, 85.f, 70.f, 10, 20);
    CHECK(lims.size() == 32 && lims[5] == kFunSelfLim && lims[8] == kLimOpSave);
    CurrentLimit parsed;
    CHECK(!parseCurrentLimit(lims.data() + 6, 24, &parsed));
    uint8_t lim_body[28]{};
    std::memcpy(lim_body, lims.data() + 6, 4);
    std::memcpy(lim_body + 8, lims.data() + 10, 20);
    lim_body[3] = 0;
    lim_body[4] = 5;
    lim_body[5] = 1;
    lim_body[6] = 2;
    CHECK(parseCurrentLimit(lim_body, 28, &parsed));
    CHECK(parsed.limit_a == 1.25f && parsed.off_ms == 10 && parsed.recover_ms == 20);
    CHECK(parsed.source == 1 && parsed.version == 2 && parsed.status == 0);
    auto sleep = packSelfSleep(2, 2, kCmdCanSleep);
    CHECK(sleep.size() == 12 && sleep[5] == kFunSelfSleep);
    CHECK(sleep[6] == 2 && sleep[7] == 2 && sleep[8] == kCmdCanSleep && sleep[9] == 0);
    auto ot = packSelfOtThresh(0, 7, 85.f, 70.f);
    CHECK(ot.size() == 20 && ot[5] == kFunSelfOtThresh && ot[6] == 0 && ot[7] == 7);
    float ot_off = 0.f, ot_rec = 0.f;
    std::memcpy(&ot_off, ot.data() + 10, 4);
    std::memcpy(&ot_rec, ot.data() + 14, 4);
    CHECK(ot_off == 85.f && ot_rec == 70.f);
    uint8_t td[] = {1};
    auto touch = packTouchCmd(0, kTouchCmdMode, td, 1);
    CHECK(touch[5] == kFunTouchCmd && touch[6] == 0 && touch[7] == kTouchCmdMode);

    float self[kSelfMotorNum]{};
    self[6] = 12.5f;
    float mz[kMitMotorNum]{};
    uint8_t wire[kHandBatchWireLen];
    packHandBatch(wire, 9, self, mz, mz, mz);
    CHECK(wire[0] == 0xAA && wire[5] == kFunHandPosBatch);
    CHECK((wire[2] | (wire[3] << 8)) == kHandBatchPayloadLen);
    CHECK(wire[6] == 9);
    float slot6 = 0.f;
    std::memcpy(&slot6, wire + 7 + 6 * 4, 4);
    CHECK(slot6 == 12.5f);
    CHECK(crc16Modbus(wire, 106) == static_cast<uint16_t>(wire[106] | (wire[107] << 8)));

    TouchIqFeed feeds[kSelfMotorNum]{};
    feeds[4].touched = 1;
    feeds[4].iq_counts = -500;
    feeds[17].touched = 1;
    feeds[17].iq_counts = -100;
    auto tiq = packTouchIq(1, feeds);
    CHECK(tiq.size() == 8u + kTouchIqPayloadLen);
    CHECK(tiq[5] == kFunTouchIq);
    CHECK((tiq[2] | (tiq[3] << 8)) == kTouchIqPayloadLen);
    CHECK(tiq[6] == 1);
    CHECK(tiq[7 + 4] == 1);
    CHECK(tiq[7 + 17] == 1);
    CHECK(tiq[25 + 16] == 0x0C && tiq[26 + 16] == 0xFE && tiq[27 + 16] == 0xFF && tiq[28 + 16] == 0xFF);
    CHECK(tiq[25 + 17 * 4] == 0x9C && tiq[26 + 17 * 4] == 0xFF);
    CHECK(crc16Modbus(tiq.data(), 6 + kTouchIqPayloadLen) ==
          static_cast<uint16_t>(tiq[6 + kTouchIqPayloadLen] | (tiq[7 + kTouchIqPayloadLen] << 8)));
}

void test_pop_and_parse() {
    auto one = packSelfPwr(0, 1, kCmdDisable, kPwrDrvAll);
    std::vector<uint8_t> buf = {0x00, 0x11};
    buf.insert(buf.end(), one.begin(), one.end());
    buf.insert(buf.end(), one.begin(), one.end());
    auto frames = popAa55Frames(buf);
    CHECK(frames.size() == 2);
    CHECK(buf.empty());
    FrameView fv{};
    CHECK(parseFrame(frames[0], &fv) && fv.fun == kFunSelfPwr && fv.plen == 4);

    auto bad = one;
    bad[bad.size() - 1] ^= 0xFF;
    buf = bad;
    auto none = popAa55Frames(buf);
    CHECK(none.empty());

    uint8_t pl[kHandTelemSelfLen]{};
    wr_u16(pl, 3);
    wr_u32(pl + 8, 1u | (1u << 6));
    wr_f32(pl + kHandTelemHdrLen, packed_home(2));
    wr_f32(pl + kHandTelemHdrLen + 4, 3.5f);
    wr_f32(pl + kHandTelemHdrLen + 8, 80.f);
    wr_f32(pl + kHandTelemHdrLen + 12, -40.f);
    wr_f32(pl + kHandTelemHdrLen + 6 * kHandTelemSlotBytes + 8, 80.f);
    std::array<SelfTelem, kSelfMotorNum> self{};
    std::array<MitTelem, kMitMotorNum> mit{};
    uint16_t seq = 0;
    uint32_t tick = 0;
    CHECK(parseHandTelem(pl, sizeof(pl), &self, &mit, &seq, &tick));
    CHECK(seq == 3 && self[0].online && homingIsDone(self[0]));
    CHECK(self[0].pos_act == 3.5f);
    CHECK(std::fabs(self[0].iq_meas - static_cast<float>(80.0 * kLinearIqAmpPerCount)) < 1e-6f);
    CHECK(std::fabs(self[0].iq_ref - static_cast<float>(-40.0 * kLinearIqAmpPerCount)) < 1e-6f);
    CHECK(std::fabs(self[6].iq_meas - static_cast<float>(80.0 / kRotaryIqCountsPerAmp)) < 1e-6f);
    CHECK(!self[1].online);

    uint8_t board[8]{};
    wr_u16(board, 1);
    wr_u16(board + 2, 3650);
    wr_u16(board + 4, 3820);
    wr_u16(board + 6, 24120);
    BoardTelem b;
    CHECK(parseBoardTelem(board, 8, &b) && b.valid);
    CHECK(b.ntc_c_centi == 3650);
    CHECK(b.ntc_b_centi == 3820);
    CHECK(b.vin24_mV == 24120);
    CHECK(b.mcu_centi == kTempInvalid);
    CHECK(b.mit1_centi == kTempInvalid && b.mit2_centi == kTempInvalid);

    uint8_t board14[kBoardTelemPayloadLenFull]{};
    wr_u16(board14, 2);
    wr_u16(board14 + 2, 3650);
    wr_u16(board14 + 4, 3820);
    wr_u16(board14 + 6, 24120);
    wr_u16(board14 + 8, 4125);
    wr_u16(board14 + 10, 3560);
    wr_u16(board14 + 12, 3610);
    CHECK(parseBoardTelem(board14, sizeof(board14), &b) && b.valid);
    CHECK(b.mcu_centi == 4125);
    CHECK(b.mit1_centi == 3560);
    CHECK(b.mit2_centi == 3610);
}

void test_wait_estop() {
    {
        A3HandApi hand;
        std::string err;
        CHECK(!hand.waitOnline(1, 20, &err));
        CHECK(!err.empty());
        CHECK(!hand.estop(&err));
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>();
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        std::string err;
        CHECK(!hand.waitOnline(1u, 80, &err));
        raw->push(make_hand_telem(1u, 0, packed_home(2), 0.f));
        CHECK(hand.waitOnline(1u, 1000, &err));
        CHECK(hand.waitHomeDone(0, 1000, &err));
        CHECK(hand.estop(&err));
        CHECK(raw->txCount() >= 1);
        auto tx = raw->lastTx();
        FrameView fv{};
        CHECK(parseFrame(tx, &fv) && fv.fun == kFunSelfPwr);
        CHECK(fv.payload[0] == kBusAll && fv.payload[1] == kNodeAll && fv.payload[2] == kCmdDisable);
        CHECK(hand.homeResetSlot(6, &err));
        tx = raw->lastTx();
        CHECK(parseFrame(tx, &fv) && fv.fun == kFunSelfHoming && fv.payload[2] == kCmdHomeReset);
        CHECK(hand.homeSlot(0, IqSeekCounts{80.f}, &err));
        tx = raw->lastTx();
        CHECK(parseFrame(tx, &fv) && fv.fun == kFunSelfHoming);
        float iq = 0.f;
        std::memcpy(&iq, fv.payload + 4, 4);
        CHECK(iq == 80.f);
        hand.disconnect();
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>();
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        raw->push(make_hand_telem(1u, 0, packed_home(3)));
        std::string err;
        CHECK(!hand.waitHomeDone(0, 1000, &err));
        CHECK(err.find("homing failed") != std::string::npos);
        hand.disconnect();
    }
}

std::vector<uint8_t> make_host_info(uint8_t proto_maj, uint8_t proto_min, uint8_t app_maj,
                                    uint8_t app_min = 0, uint8_t app_pat = 0, uint8_t app_bld = 0) {
    uint8_t pl[kHostInfoPayloadLen] = {proto_maj, proto_min, app_maj, app_min, app_pat, app_bld, 0, 0};
    return packAa55(kFunHostInfo, pl, kHostInfoPayloadLen);
}

void test_product_api() {
    CHECK(clampSlotPos(0, -1.f) == 0.f);
    CHECK(clampSlotPos(0, 99.f) == kDipPosMaxMm);
    CHECK(clampSlotPos(1, 99.f) == kPipPosMaxMm);
    CHECK(clampSlotPos(4, 99.f) == kPipPosMaxMm);
    CHECK(clampSlotPos(2, 99.f) == kMcpPosMaxMm);
    CHECK(clampSlotPos(16, 99.f) == kDipPosMaxMm);
    CHECK(clampSlotPos(17, 20.f) == kPipPosMaxMm);
    CHECK(clampSlotPos(6, 200.f) == kRotaryPosMaxDeg);
    CHECK(std::string(errMessage(Err::NotConnected)) == "not connected");
    {
        A3HandApi hand;
        float pos[kSelfMotorNum]{};
        pos[0] = 99.f;
        pos[1] = 99.f;
        pos[17] = 99.f;
        pos[6] = -200.f;
        hand.setPositions(pos);
        auto t = hand.targetSelf();
        CHECK(t[0] == kDipPosMaxMm);
        CHECK(t[1] == kPipPosMaxMm);
        CHECK(t[17] == kPipPosMaxMm);
        CHECK(t[6] == kRotaryPosMinDeg);
        float ang[kJointNum];
        for (int i = 0; i < kJointNum; ++i) ang[i] = 20.f;
        float act[kJointNum];
        CHECK(anglesDegToActuator(ang, act));
        CHECK(std::fabs(act[2] - 3.694408f) < 2e-4f);
        CHECK(std::fabs(act[4] - 4.669581f) < 2e-4f);
        CHECK(std::fabs(act[4] - act[8]) < 1e-4f);
        CHECK(std::fabs(act[6] - act[2]) < 1e-4f);
        CHECK(std::fabs(act[3] - act[19]) < 1e-4f);
        CHECK(std::fabs(act[19] - 2.858646f) < 2e-4f);
        CHECK(std::fabs(act[7] - act[19]) < 1e-4f);
        CHECK(std::fabs(act[18] - 3.694408f) < 2e-4f);
        CHECK(std::fabs(act[18] - act[2]) < 1e-4f);
        CHECK(std::fabs(act[5] - 20.f) < 1e-3f);
        float ang90[kJointNum]{};
        const int linear_joints[] = {2, 3, 4, 6, 7, 8, 10, 11, 12, 14, 15, 16, 18, 19};
        for (int idx : linear_joints) ang90[idx] = 90.f;
        float act90[kJointNum];
        CHECK(anglesDegToActuator(ang90, act90));
        // The 2026-11-16 CAD retains exact 90 degrees for the thumb but
        // specifies 1.57 rad (89.9543738 degrees) for the other fingers.
        // Golden values below are the calibrated curves at that CAD endpoint.
        constexpr float finger_flexion_max_deg = 89.95437383553924f;
        CHECK(std::fabs(act90[19] - 12.429686f) < 1e-4f);
        CHECK(std::fabs(act90[11] - act90[19]) < 1e-4f);
        CHECK(std::fabs(act90[3] - 12.437477f) < 1e-4f);
        CHECK(std::fabs(act90[18] - 16.928186f) < 1e-4f);
        float mapped_self[kSelfMotorNum]{};
        float mapped_mit[kMitMotorNum]{};
        CHECK(actuatorToHand(act90, mapped_self, mapped_mit));
        CHECK(std::fabs(mapped_self[16] - act90[JointThumbDip]) < 1e-4f);
        CHECK(std::fabs(mapped_self[17] - act90[JointThumbMcp]) < 1e-4f);
        CHECK(std::fabs(mapped_mit[0] - act90[JointThumbFlex]) < 1e-4f);
        CHECK(std::fabs(mapped_mit[1] - act90[JointThumbRoll]) < 1e-4f);
        CHECK(std::fabs(act90[18] - act90[6]) < 1e-4f);
        CHECK(std::fabs(act90[2] - 16.939022f) < 1e-4f);
        CHECK(std::fabs(act90[6] - 16.928186f) < 1e-4f);
        CHECK(std::fabs(act90[4] - 19.614365f) < 1e-4f);
        CHECK(act90[19] <= kDipPosMaxMm + 1e-4f);
        CHECK(act90[18] <= kPipPosMaxMm + 1e-4f);
        CHECK(act90[2] <= kPipPosMaxMm + 1e-4f);
        CHECK(act90[4] <= kMcpPosMaxMm + 1e-4f);
        float a45[kJointNum]{};
        a45[JointIndexMcp] = 45.f;
        a45[JointThumbMcp] = 45.f;
        a45[JointPinkyPip] = 45.f;
        a45[JointPinkyDip] = 45.f;
        float s45[kJointNum];
        CHECK(anglesDegToActuator(a45, s45));
        CHECK(std::fabs(s45[JointIndexMcp] - 10.152388f) < 2e-4f);
        CHECK(std::fabs(s45[JointThumbMcp] - 8.390725f) < 2e-4f);
        CHECK(std::fabs(s45[JointPinkyPip] - s45[JointThumbMcp]) < 1e-4f);
        CHECK(std::fabs(s45[JointPinkyDip] - 6.292104f) < 2e-4f);
        float stroke10[kJointNum]{};
        stroke10[JointIndexMcp] = 10.f;
        stroke10[JointThumbMcp] = 10.f;
        stroke10[JointPinkyPip] = 10.f;
        stroke10[JointPinkyDip] = 10.f;
        float deg10[kJointNum];
        CHECK(actuatorToAnglesDeg(stroke10, deg10));
        CHECK(std::fabs(deg10[JointIndexMcp] - 44.2473f) < 2e-3f);
        CHECK(std::fabs(deg10[JointThumbMcp] - 53.9099f) < 2e-3f);
        CHECK(std::fabs(deg10[JointPinkyPip] - deg10[JointThumbMcp]) < 1e-3f);
        CHECK(std::fabs(deg10[JointPinkyDip] - 73.5629f) < 2e-3f);
        ang90[2] = 120.f;
        float act_over[kJointNum];
        CHECK(anglesDegToActuator(ang90, act_over));
        CHECK(std::fabs(act_over[2] - 16.939022f) < 1e-4f);
        float thumb_over[kJointNum]{};
        thumb_over[JointThumbRoll] = 130.0f;
        CHECK(anglesDegToActuator(thumb_over, act_over));
        thumb_over[JointThumbRoll] = 130.01f;
        CHECK(!anglesDegToActuator(thumb_over, act_over));
        thumb_over[JointThumbRoll] = 0.f;
        thumb_over[JointThumbFlex] = 100.0f;
        CHECK(anglesDegToActuator(thumb_over, act_over));
        thumb_over[JointThumbFlex] = 100.01f;
        CHECK(!anglesDegToActuator(thumb_over, act_over));
        float ang_edge[kJointNum]{};
        for (int idx : linear_joints) ang_edge[idx] = 0.f;
        float act_zero[kJointNum];
        CHECK(anglesDegToActuator(ang_edge, act_zero));
        CHECK(act_zero[2] == 0.f);
        CHECK(act_zero[18] == 0.f);
        CHECK(act_zero[19] == 0.f);
        for (int idx : linear_joints) ang_edge[idx] = 0.005f;
        float act_min[kJointNum];
        CHECK(anglesDegToActuator(ang_edge, act_min));
        CHECK(act_min[2] > act_zero[2]);
        CHECK(act_min[19] > act_zero[19]);
        float back[kJointNum];
        CHECK(actuatorToAnglesDeg(act, back));
        CHECK(std::fabs(back[2] - 20.f) < 1e-3f);
        CHECK(std::fabs(back[18] - 20.f) < 1e-3f);
        CHECK(std::fabs(back[19] - 20.f) < 1e-3f);
        CHECK(std::fabs(back[5] - 20.f) < 1e-3f);
        float fb[kJointNum]{};
        float recovered[kJointNum];
        CHECK(actuatorToAnglesDeg(fb, recovered));
        CHECK(std::fabs(recovered[2]) < 1e-3f);
        CHECK(std::fabs(recovered[6]) < 1e-3f);
        CHECK(std::fabs(recovered[18]) < 1e-3f);
        CHECK(std::fabs(recovered[19]) < 1e-3f);
        fb[2] = kPipPosMaxMm;
        fb[6] = kPipPosMaxMm;
        fb[18] = kPipPosMaxMm;
        fb[19] = kDipPosMaxMm;
        CHECK(actuatorToAnglesDeg(fb, recovered));
        CHECK(std::fabs(recovered[2] - 90.f) < 1e-3f);
        CHECK(std::fabs(recovered[6] - finger_flexion_max_deg) < 1e-3f);
        CHECK(std::fabs(recovered[18] - finger_flexion_max_deg) < 1e-3f);
        CHECK(std::fabs(recovered[19] - finger_flexion_max_deg) < 1e-3f);
        const float kept = recovered[6];
        fb[6] = kPipPosMaxMm + 0.05f;
        CHECK(!actuatorToAnglesDeg(fb, recovered));
        CHECK(recovered[6] == kept);
        fb[6] = kPipPosMaxMm;
        fb[2] = -1e-5f;
        CHECK(actuatorToAnglesDeg(fb, recovered));
        fb[2] = -2e-4f;
        CHECK(!actuatorToAnglesDeg(fb, recovered));
        float cad_max[kJointNum]{};
        cad_max[0] = 130.f;
        cad_max[1] = 100.f;
        const int swing_joints[] = {5, 9, 13, 17};
        for (int index : swing_joints) cad_max[index] = 20.f;
        float cad_out[kJointNum];
        CHECK(anglesDegToActuator(cad_max, cad_out));
        CHECK(cad_out[0] == 130.f && cad_out[1] == 100.f);
        CHECK(actuatorToAnglesDeg(cad_out, recovered));
        CHECK(recovered[0] == 130.f && recovered[1] == 100.f);
        for (int index : swing_joints) CHECK(recovered[index] == 20.f);
        cad_max[0] = 130.01f;
        CHECK(!anglesDegToActuator(cad_max, cad_out));
        CHECK(cad_out[0] == 130.f);  // Failed conversion leaves output intact.
        cad_max[0] = 130.f;
        cad_max[1] = 100.01f;
        CHECK(!anglesDegToActuator(cad_max, cad_out));
        cad_max[1] = 100.f;
        for (int index : swing_joints) cad_max[index] = -20.f;
        CHECK(anglesDegToActuator(cad_max, cad_out));
        for (int index : swing_joints) CHECK(cad_out[index] == -20.f);
        cad_max[5] = -20.01f;
        CHECK(!anglesDegToActuator(cad_max, cad_out));
        ang[5] = 40.f;
        CHECK(!anglesDegToActuator(ang, act));
        ang[5] = 20.f;
        CHECK(hand.setJointAnglesDeg(ang));
        t = hand.targetSelf();
        CHECK(std::fabs(t[0] - 2.858646f) < 2e-4f);
        CHECK(std::fabs(t[1] - 3.694408f) < 2e-4f);
        CHECK(std::fabs(hand.targetMit()[1].pos_out_deg - 20.f) < 1e-3f);
        std::string err;
        CHECK(!hand.startStream(500, &err));
        CHECK(hand.lastErr() == Err::NotConnected);
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>();
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        std::string err;
        CHECK(!hand.handshake(80, &err));
        CHECK(hand.lastErr() == Err::FwTimeout);
        raw->push(make_host_info(1, 0, 1, 0, 0, 0));
        CHECK(hand.handshake(1000, &err));
        CHECK(fwCompatible(hand.firmware()));
        CHECK(hand.firmware().hand_side == HandSide::Unset);
        CHECK(hand.startStream(200, &err));
        CHECK(hand.streaming());
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        hand.stopStream();
        CHECK(!hand.streaming());
        hand.disconnect();
        CHECK(!hand.startStream(200, &err));
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>();
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        uint8_t info[kHostInfoPayloadLen] = {1, 0, 1, 0, 0, 0, 2, 0};
        raw->push(packAa55(kFunHostInfo, info, kHostInfoPayloadLen));
        std::string err;
        CHECK(hand.handshake(1000, &err));
        CHECK(hand.firmware().hand_side == HandSide::Left);
        HandSide side = HandSide::Unset;
        CHECK(!hand.queryHandSide(&side, 80, &err));
        CHECK(hand.lastErr() == Err::Timeout);
        const int tx_before = raw->txCount();
        std::thread reply([&] {
            for (int i = 0; i < 100; ++i) {
                if (raw->txCount() > tx_before) {
                    uint8_t rsp[2] = {0, 1};
                    raw->push(packAa55(kFunHandSide, rsp, 2));
                    return;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
        CHECK(hand.queryHandSide(&side, 1000, &err));
        reply.join();
        CHECK(side == HandSide::Right);
        CHECK(hand.firmware().hand_side == HandSide::Right);
        FrameView fv;
        const auto tx = raw->lastTx();
        CHECK(parseFrame(tx, &fv));
        CHECK(fv.fun == kFunHandSide);
        CHECK(fv.plen == 2 && fv.payload && fv.payload[0] == 0);
        hand.disconnect();
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>();
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        raw->push(make_host_info(2, 0, 1));
        std::string err;
        CHECK(!hand.handshake(1000, &err));
        CHECK(hand.lastErr() == Err::FwIncompatible);
        hand.disconnect();
    }
}

void test_reconnect_and_home_cycle() {
    A3HandApi hand;
    auto tr = std::make_unique<ReplayTransport>();
    auto *raw = tr.get();
    CHECK(hand.attach(std::move(tr)));
    raw->push(make_hand_telem(1u, 0, 1.25f));
    std::string err;
    CHECK(hand.waitOnline(1u, 1000, &err));
    CHECK(hand.rxMask() == 1u);
    hand.disconnect();
    CHECK(hand.rxMask() == 0u);
    CHECK(!hand.selfTelem()[0].online);

    auto tr2 = std::make_unique<ReplayTransport>();
    auto *raw2 = tr2.get();
    CHECK(hand.attach(std::move(tr2)));
    CHECK(hand.rxMask() == 0u);
    CHECK(!hand.waitOnline(1u, 40, &err));
    raw2->push(make_hand_telem(1u, 0, 1.25f));
    CHECK(hand.waitOnline(1u, 1000, &err));
    CHECK(hand.homeSlot(0, IqSeekCounts{80.f}, &err));
    CHECK(!hand.waitHomeDone(0, 60, &err));
    raw2->push(make_hand_telem(1u, 0, packed_home(1)));
    raw2->push(make_hand_telem(1u, 0, packed_home(2)));
    CHECK(hand.waitHomeDone(0, 1000, &err));
    hand.disconnect();
}

std::vector<uint8_t> make_touch_force(uint16_t a, uint16_t b) {
    std::vector<uint8_t> pl(6 + 12, 0);
    pl[2] = kTouchCmdForce;
    pl[3] = 1;
    pl[4] = 12;
    pl[10] = 1;
    pl[11] = 2;
    pl[12] = 1;
    pl[14] = static_cast<uint8_t>(a & 0xFF);
    pl[15] = static_cast<uint8_t>((a >> 8) & 0xFF);
    pl[16] = static_cast<uint8_t>(b & 0xFF);
    pl[17] = static_cast<uint8_t>((b >> 8) & 0xFF);
    return packAa55(kFunTouchData, pl);
}

bool wait_touch_val(A3HandApi &hand, float want) {
    for (int i = 0; i < 200; ++i) {
        auto slot = hand.touch()[0];
        if (!slot.parts[0].vals.empty() && slot.parts[0].vals[0] == want) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

void test_touch_zero() {
    A3HandApi idle;
    std::string err;
    CHECK(!idle.zeroTouch(&err, 0));
    CHECK(idle.touchZeroParts() == 0);
    idle.clearTouchZero();

    A3HandApi hand;
    auto tr = std::make_unique<ReplayTransport>();
    auto *raw = tr.get();
    CHECK(hand.attach(std::move(tr)));
    raw->push(make_touch_force(10, 20));
    CHECK(wait_touch_val(hand, 10.f));
    std::thread raise([&]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        raw->push(make_touch_force(30, 12));
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        raw->push(make_touch_force(18, 40));
    });
    CHECK(hand.zeroTouch(&err, 200));
    raise.join();
    CHECK(hand.touchZeroParts() == 1);
    raw->push(make_touch_force(30, 40));
    CHECK(wait_touch_val(hand, 0.f));
    raw->push(make_touch_force(35, 50));
    CHECK(wait_touch_val(hand, 5.f));
    auto slot = hand.touch()[0];
    CHECK(slot.parts[0].vals[1] == 10.f);
    CHECK(slot.parts[0].mean == 7.5f);
    hand.clearTouchZero();
    CHECK(hand.touchZeroParts() == 0);
    raw->push(make_touch_force(15, 10));
    CHECK(wait_touch_val(hand, 15.f));
    CHECK(hand.zeroTouch(&err, 0));
    hand.disconnect();
    CHECK(hand.touchZeroParts() == 0);
}

void test_touch_short_payload() {
    uint8_t data[16]{};
    data[4] = 10;
    data[5] = 10;
    data[8] = 1;
    data[9] = 0;
    TouchSlot slot;
    CHECK(parseTouchData(kTouchCmdForce, data, sizeof(data), &slot));
    CHECK(slot.parts[0].rows == 10 && slot.parts[0].cols == 10);
    CHECK(slot.parts[0].vals.size() == 100);
    CHECK(slot.parts[0].ok == 4);
    CHECK(slot.parts[0].vals[0] == 1.f);
    CHECK(std::isnan(slot.parts[0].vals[4]));
}

class FastHomeTransport : public ReplayTransport {
public:
    std::atomic<bool> entered{false}, ready{false};
    size_t recv(uint8_t *p, size_t n, int timeout) override {
        entered = true;
        while (!ready.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return ReplayTransport::recv(p, n, timeout);
    }
    bool send(const uint8_t *p, size_t n) override {
        bool ok = ReplayTransport::send(p, n);
        if (n > 5 && p[5] == kFunSelfHoming) {
            push(make_hand_telem(1u, 0, packed_home(1)));
            push(make_hand_telem(1u, 0, packed_home(2)));
            ready = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
        }
        return ok;
    }
};

void test_version_and_limit() {
    A3HandApi hand;
    auto tr = std::make_unique<ReplayTransport>();
    CHECK(hand.attach(std::move(tr)));
    std::string err;
    MotorVersion ver;
    CHECK(hand.queryMotorVersion(0, &ver, 500, &err));
    CHECK(ver.valid && !ver.rotary && ver.bus == 0 && ver.node == 1);
    CHECK(ver.version == 0x01020304u && ver.image == 0 && ver.bank == 0);
    CHECK(hand.queryMotorVersion(6, &ver, 500, &err));
    CHECK(ver.rotary && ver.node == 7 && ver.image == 1);
    CHECK(ver.version == 0x01020304u && ver.boot_version == 0x00010000u);
    CurrentLimit lim;
    CHECK(hand.readCurrentLimit(0, &lim, 500, &err));
    CHECK(lim.valid && lim.status == 0 && lim.op == kLimOpRead && lim.limit_a == 1.5f);
    CHECK(lim.power_off_c == 85.f && lim.recover_c == 70.f && lim.off_ms == 1000 && lim.recover_ms == 1000);
    CHECK(!hand.saveCurrentLimit(0, 0.f, 85.f, 70.f, 1, 1, &lim, 200, &err));
    CHECK(hand.saveCurrentLimit(0, 2.f, 90.f, 60.f, 10, 20, &lim, 500, &err));
    CHECK(lim.op == kLimOpSave && lim.status == 0 && lim.limit_a == 2.f);
    CHECK(lim.power_off_c == 90.f && lim.recover_c == 60.f && lim.off_ms == 10 && lim.recover_ms == 20);
    SoftPower power;
    CHECK(!hand.softPower(3, &power, 50, &err));
    CHECK(hand.softPower(kSoftPowerQuery, &power, 500, &err));
    CHECK(power.valid && power.status == 0 && power.state == 0);
    CHECK(hand.softPower(kSoftPowerOff, &power, 500, &err));
    CHECK(power.state == 1);
    CHECK(hand.softPower(kSoftPowerOn, &power, 500, &err));
    CHECK(power.state == 0);
    CHECK(hand.clearMitOvercurrent(0, &err));
    CHECK(hand.clearMitOvercurrent(kMitOcAll, &err));
    CHECK(!hand.clearMitOvercurrent(2, &err));
    TouchIqFeed feeds[kSelfMotorNum]{};
    feeds[4].touched = 1;
    feeds[4].iq_counts = -500;
    CHECK(!hand.setTouchIqFeed(nullptr, &err));
    feeds[0].touched = 2;
    CHECK(!hand.setTouchIqFeed(feeds, &err));
    feeds[0].touched = 0;
    CHECK(hand.setTouchIqFeed(feeds, &err));
    CHECK(!hand.queryMotorVersion(-1, &ver, 50, &err));
    hand.disconnect();
}

void test_fault_regressions() {
    auto valid = packSelfPwr(0, 1, kCmdDisable, kPwrDrvAll);
    std::vector<uint8_t> buf = {0xAA, 0x55, 12, 0, 0, 0, 0, 0};
    buf.insert(buf.end(), valid.begin(), valid.end());
    auto frames = popAa55Frames(buf);
    CHECK(frames.size() == 1 && frames[0] == valid);
    FrameView fv;
    valid[0] = 0;
    CHECK(!parseFrame(valid, &fv));
    CHECK(std::string(sdkVersion()) == "2.0.0");
    {
        A3HandApi hand;
        float pos[kSelfMotorNum]{}; pos[0] = 1.f;
        CHECK(hand.setPositions(pos));
        pos[1] = std::numeric_limits<float>::quiet_NaN();
        CHECK(!hand.setPositions(pos));
        CHECK(hand.lastErr() == Err::InvalidArg);
        CHECK(hand.targetSelf()[0] == 1.f && hand.targetSelf()[1] == 0.f);
        pos[1] = 1.f;
        CHECK(hand.setPositions(pos));
        CHECK(hand.lastErr() == Err::Ok);
        CHECK(hand.targetSelf()[0] == 1.f && hand.targetSelf()[1] == 1.f);
        CHECK(!hand.setMit(-1, 0, 0, 0));
        CHECK(!hand.setMit(0, 0, std::numeric_limits<float>::infinity(), 0));
        CHECK(!hand.setPosPid(0, -1, 0, 0));
        CHECK(!hand.homeSlot(0, IqSeekCounts{-1}));
        CHECK(!hand.sendTouch(0, 2, nullptr, 1));
        CHECK(!hand.sendTouch(0, 2, nullptr, 65532));
        CHECK(!hand.enableBusKind(-1, false, true));
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>(); auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        raw->push(make_hand_telem(1u, 0, packed_home(3)));
        CHECK(hand.waitOnline(1u, 1000));
        CHECK(hand.homeSlot(0, IqSeekCounts{80}));
        CHECK(!hand.waitHomeDone(0, 20));
        CHECK(hand.lastErr() == Err::Timeout);
        raw->push(make_hand_telem(1u, 0, packed_home(1)));
        raw->push(make_hand_telem(1u, 0, packed_home(2)));
        CHECK(hand.waitHomeDone(0, 1000));
        auto snap = hand.telemetrySnapshot();
        CHECK(snap.fresh && snap.seq == 7 && snap.rx_mask == 1u && snap.self[0].online);
        std::this_thread::sleep_for(std::chrono::milliseconds(kTelemetryStaleMs + 30));
        CHECK(!hand.telemetrySnapshot().fresh && hand.rxMask() == 0 && !hand.selfTelem()[0].online);
        CHECK(!hand.waitHomeDone(0, 0));
        raw->close();
        for (int i=0;i<1000 && hand.connected();++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        CHECK(!hand.selfTelem()[0].online);
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<FastHomeTransport>(); auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        for (int i=0;i<1000 && !raw->entered.load();++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        CHECK(raw->entered.load());
        CHECK(hand.homeSlot(0, IqSeekCounts{80}));
        CHECK(hand.waitHomeDone(0, 1000));
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>(); auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        hand.setTelemCallback([] { throw std::runtime_error("callback"); });
        raw->push(make_hand_telem(1u, 0, packed_home(2)));
        for (int i=0;i<1000 && hand.lastErr()!=Err::CallbackFailed;++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        CHECK(hand.lastErr() == Err::CallbackFailed && hand.connected());
        hand.setTelemCallback([&hand] { hand.disconnect(); });
        raw->push(make_hand_telem(1u, 0, packed_home(2)));
        for (int i=0;i<1000 && hand.lastErr()!=Err::InvalidArg;++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        CHECK(hand.lastErr() == Err::InvalidArg && hand.connected());
        hand.setTelemCallback({});
        std::atomic<bool> failed{false};
        auto cycle = [&] {
            for (int i=0;i<30;++i) { if (!hand.startStream(500)) failed=true; hand.stopStream(); }
        };
        std::thread a(cycle), b(cycle); a.join(); b.join();
        CHECK(!failed.load() && !hand.streaming());
        CHECK(hand.startStream(1));
        auto stopped = std::chrono::steady_clock::now();
        hand.stopStream();
        CHECK(std::chrono::steady_clock::now() - stopped < std::chrono::milliseconds(500));
        std::atomic<bool> waiting{false};
        bool wait_result = true;
        std::thread waiter([&] { waiting = true; wait_result = hand.waitOnline(2u, 5000); });
        while (!waiting.load()) std::this_thread::yield();
        stopped = std::chrono::steady_clock::now();
        CHECK(hand.estop());
        hand.disconnect();
        waiter.join();
        CHECK(!wait_result && std::chrono::steady_clock::now() - stopped < std::chrono::milliseconds(500));
    }
    {
        A3HandApi hand;
        auto replace = [&] {
            for (int i=0;i<20;++i) { hand.attach(std::make_unique<ReplayTransport>()); hand.disconnect(); }
        };
        std::thread a(replace), b(replace); a.join(); b.join();
        CHECK(!hand.connected());
        auto tr = std::make_unique<ReplayTransport>(); auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        hand.setDisconnectCallback([](Err, const std::string &) { throw std::runtime_error("disconnect callback"); });
        raw->close();
        for (int i=0;i<1000 && hand.lastErr()!=Err::CallbackFailed;++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        CHECK(hand.lastErr() == Err::CallbackFailed && !hand.connected());
    }
}

bool wait_home_state(A3HandApi &hand, HomingState want) {
    for (int i = 0; i < 1000; ++i) {
        auto s = hand.selfTelem()[0];
        if (s.online && homingState(s.homing_or_theta) == want) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
}

void test_home_and_stream_edges() {
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>();
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        raw->push(make_hand_telem(1u, 0, packed_home(1)));
        CHECK(wait_home_state(hand, HomingState::Seek));
        CHECK(hand.homeSlot(0, IqSeekCounts{80.f}));
        raw->push(make_hand_telem(1u, 0, packed_home(1)));
        raw->push(make_hand_telem(1u, 0, packed_home(2)));
        std::string err;
        CHECK(!hand.waitHomeDone(0, 80, &err));
        raw->push(make_hand_telem(1u, 0, packed_home(0)));
        raw->push(make_hand_telem(1u, 0, packed_home(1)));
        raw->push(make_hand_telem(1u, 0, packed_home(2)));
        CHECK(hand.waitHomeDone(0, 1000, &err));
        hand.disconnect();
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>();
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        raw->push(make_hand_telem(1u, 0, packed_home(2)));
        CHECK(wait_home_state(hand, HomingState::Done));
        CHECK(hand.homeSlot(0, IqSeekCounts{80.f}));
        CHECK(hand.homeResetSlot(0));
        std::string err;
        CHECK(!hand.waitHomeDone(0, 40, &err));
        raw->push(make_hand_telem(1u, 0, packed_home(2)));
        CHECK(!hand.waitHomeDone(0, 40, &err));
        raw->push(make_hand_telem(1u, 0, packed_home(0)));
        raw->push(make_hand_telem(1u, 0, packed_home(2)));
        CHECK(hand.waitHomeDone(0, 1000, &err));
        hand.disconnect();
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>();
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        raw->failSendNumber(2);
        std::string err;
        CHECK(!hand.homeBusKind(0, true, IqSeekCounts{80.f}, &err));
        CHECK(raw->txCount() == 3);
        auto tx = raw->lastTx();
        FrameView fv{};
        CHECK(parseFrame(tx, &fv) && fv.fun == kFunSelfHoming && fv.payload[2] == kCmdHomeReset);
        CHECK(fv.payload[0] == 0 && fv.payload[1] == 7);
        hand.disconnect();
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<ReplayTransport>();
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        std::atomic<bool> rejected{false};
        hand.setTelemCallback([&] {
            std::thread child([&] {
                hand.disconnect();
                rejected = hand.lastErr() == Err::InvalidArg;
            });
            child.join();
        });
        raw->push(make_hand_telem(1u, 0, packed_home(2)));
        for (int i = 0; i < 1000 && !rejected.load(); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        CHECK(rejected.load() && hand.connected());
        hand.setTelemCallback({});
        hand.disconnect();
    }
}

/** CAN3 #17 is commanded as USB node 2. The motor confirm may carry motor_id 5. */
void test_origin_can3_node() {
    class ReplyPhys : public ITransport {
    public:
        std::atomic<bool> live{false};
        std::mutex mu;
        std::vector<uint8_t> rx;
        bool open() override { live = true; return true; }
        void close() override { live = false; }
        bool send(const uint8_t *data, size_t n) override {
            if (!live.load() || !data || n < 8) return live.load();
            FrameView fv;
            std::vector<uint8_t> raw(data, data + n);
            if (!parseFrame(raw, &fv) || !fv.payload || fv.plen < 2) return live.load();
            const uint8_t node = (fv.payload[0] == 2 && fv.payload[1] == 2) ? 5 : fv.payload[1];
            std::vector<uint8_t> pl;
            if (fv.fun == kFunSelfPwr && fv.plen >= 4)
                pl = {fv.payload[0], node, fv.payload[2], fv.payload[3], 0x02};
            else if ((fv.fun == kFunSelfSleep || fv.fun == kFunSelfHoming) && fv.plen >= 3)
                pl = {fv.payload[0], node, fv.payload[2], 0x02};
            else if (fv.fun == kFunSelfOtThresh)
                pl = {fv.payload[0], node, 0x02};
            if (!pl.empty()) {
                const auto frame = packAa55(fv.fun, pl);
                std::lock_guard<std::mutex> lock(mu);
                rx.insert(rx.end(), frame.begin(), frame.end());
            }
            return live.load();
        }
        size_t recv(uint8_t *dst, size_t cap, int) override {
            std::lock_guard<std::mutex> lock(mu);
            const size_t n = rx.size() < cap ? rx.size() : cap;
            if (!n) return 0;
            std::memcpy(dst, rx.data(), n);
            rx.erase(rx.begin(), rx.begin() + static_cast<std::ptrdiff_t>(n));
            return n;
        }
        bool isOpen() const override { return live.load(); }
        std::string name() const override { return "phys-reply"; }
    };
    A3HandApi hand;
    CHECK(hand.attach(std::make_unique<ReplyPhys>()));
    std::string err;
    CHECK(hand.setOtThreshSlot(17, 85.f, 70.f, &err));
    CHECK(hand.enableSlot(17, true, kPwrDrvAll, &err));
    CHECK(hand.setCanSleepSlot(17, true, &err));
    CHECK(hand.setCanSleepSlot(0, false, &err));
    CHECK(!hand.enable(2, 5, true, kPwrDrvAll, &err));
    CHECK(hand.lastErr() == Err::InvalidArg);
    CHECK(!hand.setCanSleep(2, 5, true, &err));
    CHECK(hand.lastErr() == Err::InvalidArg);
    CHECK(hand.setOtThreshSlot(0, 85.f, 70.f, &err));
    hand.disconnect();
}

void test_hand_targets_atomic() {
    struct RecTransport : ITransport {
        mutable std::mutex mu;
        bool open_ = false;
        std::vector<std::vector<uint8_t>> frames;
        bool open() override {
            std::lock_guard<std::mutex> lock(mu);
            open_ = true;
            return true;
        }
        void close() override {
            std::lock_guard<std::mutex> lock(mu);
            open_ = false;
        }
        bool send(const uint8_t *p, size_t n) override {
            std::lock_guard<std::mutex> lock(mu);
            if (!open_) return false;
            if (p && n == kHandBatchWireLen) frames.emplace_back(p, p + n);
            return true;
        }
        size_t recv(uint8_t *, size_t, int) override { return 0; }
        bool isOpen() const override {
            std::lock_guard<std::mutex> lock(mu);
            return open_;
        }
        std::string name() const override { return "rec"; }
    };

    auto fill = [](float self[kSelfMotorNum], MitCmd mit[kMitMotorNum], float slot, float m0, float m1, float vel, float iq) {
        for (int i = 0; i < kSelfMotorNum; ++i) self[i] = slot;
        mit[0] = {m0, vel, iq};
        mit[1] = {m1, vel, iq};
    };
    auto same_group = [](const std::array<float, kSelfMotorNum> &self, const std::array<MitCmd, kMitMotorNum> &mit,
                         const float expect_self[kSelfMotorNum], const MitCmd expect_mit[kMitMotorNum]) {
        for (int i = 0; i < kSelfMotorNum; ++i)
            if (self[static_cast<size_t>(i)] != expect_self[i]) return false;
        for (int i = 0; i < kMitMotorNum; ++i) {
            const MitCmd &got = mit[static_cast<size_t>(i)];
            if (got.pos_out_deg != expect_mit[i].pos_out_deg || got.vel_out_rpm != expect_mit[i].vel_out_rpm ||
                got.iq_a != expect_mit[i].iq_a)
                return false;
        }
        return true;
    };

    A3HandApi hand;
    auto tr = std::make_unique<RecTransport>();
    auto *raw = tr.get();
    CHECK(hand.attach(std::move(tr)));

    float self_a[kSelfMotorNum];
    float self_b[kSelfMotorNum];
    MitCmd mit_a[kMitMotorNum];
    MitCmd mit_b[kMitMotorNum];
    fill(self_a, mit_a, 2.f, 10.f, 20.f, 1.f, 0.25f);
    fill(self_b, mit_b, 4.f, 30.f, 40.f, 2.f, 0.5f);
    CHECK(hand.setHandTargets(self_a, mit_a));
    CHECK(same_group(hand.targetSelf(), hand.targetMit(), self_a, mit_a));

    float bad_self[kSelfMotorNum];
    MitCmd bad_mit[kMitMotorNum];
    fill(bad_self, bad_mit, 6.f, 50.f, 60.f, 3.f, 0.75f);
    bad_self[3] = std::numeric_limits<float>::quiet_NaN();
    CHECK(!hand.setHandTargets(bad_self, mit_a));
    CHECK(hand.lastErr() == Err::InvalidArg);
    CHECK(same_group(hand.targetSelf(), hand.targetMit(), self_a, mit_a));
    bad_self[3] = 2.f;
    bad_mit[1].iq_a = std::numeric_limits<float>::infinity();
    CHECK(!hand.setHandTargets(bad_self, bad_mit));
    CHECK(same_group(hand.targetSelf(), hand.targetMit(), self_a, mit_a));

    float wide[kSelfMotorNum];
    MitCmd wide_mit[kMitMotorNum];
    fill(wide, wide_mit, 99.f, 200.f, -200.f, 0.f, 0.f);
    CHECK(hand.setHandTargets(wide, wide_mit));
    CHECK(hand.targetSelf()[0] == kDipPosMaxMm);
    CHECK(hand.targetSelf()[6] == kRotaryPosMaxDeg);
    CHECK(hand.targetMit()[0].pos_out_deg == kMitPosMaxDeg);
    CHECK(hand.targetMit()[1].pos_out_deg == kMitPosMinDeg);

    float ang[kJointNum]{};
    ang[0] = 10.f;
    ang[1] = 10.f;
    CHECK(hand.setJointAnglesDeg(ang));
    const auto kept_self = hand.targetSelf();
    const auto kept_mit = hand.targetMit();
    CHECK(kept_mit[0].vel_out_rpm == 0.f && kept_mit[0].iq_a == 0.f);
    CHECK(kept_mit[1].vel_out_rpm == 0.f && kept_mit[1].iq_a == 0.f);
    ang[5] = 40.f;
    CHECK(!hand.setJointAnglesDeg(ang));
    CHECK(same_group(hand.targetSelf(), hand.targetMit(), kept_self.data(), kept_mit.data()));

    CHECK(hand.setHandTargets(self_a, mit_a));
    std::string err;
    CHECK(hand.startStream(1000, &err));
    const auto t0 = std::chrono::steady_clock::now();
    int flip = 0;
    while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(120)) {
        if ((flip++ & 1) == 0) CHECK(hand.setHandTargets(self_a, mit_a));
        else CHECK(hand.setHandTargets(self_b, mit_b));
    }
    hand.stopStream();

    std::vector<std::vector<uint8_t>> frames;
    {
        std::lock_guard<std::mutex> lock(raw->mu);
        frames = raw->frames;
    }
    auto loadf = [](const uint8_t *p) {
        float v = 0.f;
        std::memcpy(&v, p, 4);
        return v;
    };
    int saw_a = 0;
    int saw_b = 0;
    int mixed = 0;
    for (const auto &frame : frames) {
        if (frame.size() != kHandBatchWireLen) {
            ++mixed;
            continue;
        }
        const uint8_t *payload = frame.data() + 7;
        const float slot0 = loadf(payload);
        const bool group_a = slot0 == 2.f;
        const bool group_b = slot0 == 4.f;
        if (!group_a && !group_b) {
            ++mixed;
            continue;
        }
        const float *expect_self = group_a ? self_a : self_b;
        const MitCmd *expect_mit = group_a ? mit_a : mit_b;
        bool ok = true;
        for (int i = 0; i < kSelfMotorNum; ++i) {
            if (loadf(payload + i * 4) != expect_self[i]) ok = false;
        }
        const uint8_t *mit = payload + kSelfMotorNum * 4;
        for (int i = 0; i < kMitMotorNum; ++i) {
            if (loadf(mit + i * 4) != mitOutToMotor(expect_mit[i].pos_out_deg)) ok = false;
            if (loadf(mit + (kMitMotorNum + i) * 4) != mitOutToMotor(expect_mit[i].vel_out_rpm)) ok = false;
            if (loadf(mit + (2 * kMitMotorNum + i) * 4) != expect_mit[i].iq_a) ok = false;
        }
        if (!ok) ++mixed;
        else if (group_a) ++saw_a;
        else ++saw_b;
    }
    CHECK(frames.size() > 10);
    CHECK(saw_a > 0);
    CHECK(saw_b > 0);
    CHECK(mixed == 0);
    hand.disconnect();
}

class GateTransport : public ITransport {
public:
    enum class Mode { Block, Partial };
    explicit GateTransport(Mode mode) : mode_(mode) {}
    std::atomic<bool> live{false};
    std::atomic<bool> cancel{false};
    std::atomic<int> sends{0};
    std::mutex rx_mu;
    std::mutex cv_mu;
    std::condition_variable cv;
    std::vector<uint8_t> rx;
    Mode mode_;

    bool open() override { live = true; return true; }
    void close() override {
        {
            std::lock_guard<std::mutex> lock(cv_mu);
            live = false;
            cancel = true;
        }
        cv.notify_all();
    }
    bool send(const uint8_t *p, size_t n) override { return sendFrame(p, n) == SendStatus::Ok; }
    SendStatus sendFrame(const uint8_t *, size_t) override {
        const int nsend = ++sends;
        if (mode_ == Mode::Partial) return nsend == 1 ? SendStatus::Failed : SendStatus::Ok;
        std::unique_lock<std::mutex> lock(cv_mu);
        cv.wait(lock, [&] { return cancel.load() || !live.load(); });
        return SendStatus::Unwritten;
    }
    void cancelIo() override {
        {
            std::lock_guard<std::mutex> lock(cv_mu);
            cancel = true;
        }
        cv.notify_all();
    }
    size_t recv(uint8_t *p, size_t n, int) override {
        std::lock_guard<std::mutex> lock(rx_mu);
        if (!live.load() || !p || n == 0 || rx.empty()) return 0;
        const size_t k = std::min(n, rx.size());
        std::memcpy(p, rx.data(), k);
        rx.erase(rx.begin(), rx.begin() + static_cast<std::ptrdiff_t>(k));
        return k;
    }
    bool isOpen() const override { return live.load(); }
    std::string name() const override { return "gate"; }
    void push(const std::vector<uint8_t> &frame) {
        std::lock_guard<std::mutex> lock(rx_mu);
        rx.insert(rx.end(), frame.begin(), frame.end());
    }
};

void test_stream_write_wait_lets_read_and_stop() {
    {
        A3HandApi hand;
        auto tr = std::make_unique<GateTransport>(GateTransport::Mode::Block);
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        CHECK(hand.startStream(200));
        raw->push(make_hand_telem(1u, 0, 0.f, 1.25f));
        const auto t0 = std::chrono::steady_clock::now();
        bool saw = false;
        while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(500)) {
            if (hand.rxOk() > 0) {
                saw = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        CHECK(saw);
        const auto stop_at = std::chrono::steady_clock::now();
        hand.stopStream();
        const auto stop_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - stop_at)
                                 .count();
        CHECK(stop_ms < 300);
        CHECK(!hand.streaming());
        CHECK(hand.connected());
        hand.disconnect();
    }
    {
        A3HandApi hand;
        auto tr = std::make_unique<GateTransport>(GateTransport::Mode::Partial);
        auto *raw = tr.get();
        CHECK(hand.attach(std::move(tr)));
        CHECK(hand.startStream(500));
        const auto t0 = std::chrono::steady_clock::now();
        while (hand.connected() && std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(500))
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        CHECK(!hand.connected());
        CHECK(raw->sends.load() == 1);
        hand.disconnect();
    }
}

#ifndef _WIN32
void test_linux_usb_write_does_not_block_read() {
    const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    CHECK(master >= 0);
    if (master < 0) return;
    if (::grantpt(master) != 0 || ::unlockpt(master) != 0) {
        CHECK(false);
        ::close(master);
        return;
    }
    char name[64]{};
    if (::ptsname_r(master, name, sizeof name) != 0) {
        CHECK(false);
        ::close(master);
        return;
    }
    UsbCdc cdc(name);
    if (!cdc.open()) {
        CHECK(false);
        ::close(master);
        return;
    }
    std::atomic<bool> done{false};
    std::atomic<int> st{-1};
    std::vector<uint8_t> bulk(4u << 20, 0x5a);
    std::thread writer([&] {
        st = static_cast<int>(cdc.sendFrame(bulk.data(), bulk.size()));
        done = true;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    CHECK(!done.load());
    const char ping[] = {'P', 'I', 'N', 'G'};
    CHECK(::write(master, ping, 4) == 4);
    uint8_t got[8]{};
    size_t n = 0;
    const auto read_at = std::chrono::steady_clock::now();
    while (n < 4 && std::chrono::steady_clock::now() - read_at < std::chrono::milliseconds(300))
        n += cdc.recv(got + n, sizeof got - n, 20);
    CHECK(n >= 4);
    CHECK(n < 4 || std::memcmp(got, ping, 4) == 0);
    const auto cancel_at = std::chrono::steady_clock::now();
    cdc.cancelIo();
    writer.join();
    const auto cancel_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                               std::chrono::steady_clock::now() - cancel_at)
                               .count();
    CHECK(cancel_ms < 400);
    CHECK(st.load() == static_cast<int>(SendStatus::Failed) || st.load() == static_cast<int>(SendStatus::Unwritten));

    const char mark[] = {'S', 'E', 'C', 'O', 'N', 'D', '!', '!'};
    std::atomic<int> st2{-1};
    std::thread writer2([&] {
        st2 = static_cast<int>(cdc.sendFrame(reinterpret_cast<const uint8_t *>(mark), sizeof mark));
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    cdc.cancelIo();
    writer2.join();
    CHECK(st2.load() == static_cast<int>(SendStatus::Unwritten));
    std::vector<uint8_t> dumped;
    uint8_t tmp[512];
    for (;;) {
        const ssize_t rd = ::read(master, tmp, sizeof tmp);
        if (rd <= 0) break;
        dumped.insert(dumped.end(), tmp, tmp + rd);
    }
    bool found = false;
    if (dumped.size() >= sizeof mark) {
        for (size_t i = 0; i + sizeof mark <= dumped.size(); ++i) {
            if (std::memcmp(dumped.data() + i, mark, sizeof mark) == 0) found = true;
        }
    }
    CHECK(!found);
    cdc.close();
    ::close(master);
}
#endif

} // namespace

int main() {
    test_protect();
    test_slots();
    test_homing();
    test_crc_and_pack();
    test_pop_and_parse();
    test_wait_estop();
    test_product_api();
    test_reconnect_and_home_cycle();
    test_touch_zero();
    test_touch_short_payload();
    test_version_and_limit();
    test_fault_regressions();
    test_home_and_stream_edges();
    test_origin_can3_node();
    test_hand_targets_atomic();
    test_stream_write_wait_lets_read_and_stop();
#ifndef _WIN32
    test_linux_usb_write_does_not_block_read();
#endif
    if (g_fails) {
        std::cerr << g_fails << " checks failed\n";
        return 1;
    }
    std::cout << "a3_test_protocol OK\n";
    return 0;
}
