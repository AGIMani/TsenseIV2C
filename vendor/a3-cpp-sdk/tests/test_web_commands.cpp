#define main bridge_main
#include "../examples/web_bridge.cpp"
#undef main
#include <chrono>
#include <cstring>
#include <memory>
#include <atomic>
#include <mutex>
#include <thread>
#include <vector>

class CaptureTransport : public ITransport {
public:
    std::atomic<bool> live{false};
    int sends = 0;
    std::mutex mu;
    std::vector<uint8_t> rx;
    std::vector<float> batch_pos0;
    struct TouchMark {
        uint8_t touched[18]{};
        int32_t iq[18]{};
    };
    std::vector<TouchMark> touch;
    bool open() override { live = true; return true; }
    void close() override { live = false; }
    bool send(const uint8_t *data, size_t n) override {
        ++sends;
        if (!live.load() || !data || n < 8) return live.load();
        std::vector<uint8_t> raw(data, data + n);
        FrameView fv;
        if (!parseFrame(raw, &fv) || !fv.payload) return live.load();
        if (fv.fun == kFunHandPosBatch && n >= 11) {
            float pos = 0.f;
            std::memcpy(&pos, data + 7, sizeof(pos));
            std::lock_guard<std::mutex> lock(mu);
            batch_pos0.push_back(pos);
        }
        if (fv.fun == kFunTouchIq && fv.plen >= 91) {
            TouchMark mark{};
            for (int i = 0; i < kSelfMotorNum; ++i) {
                mark.touched[i] = fv.payload[1 + i];
                std::memcpy(&mark.iq[i], fv.payload + 19 + i * 4, 4);
            }
            std::lock_guard<std::mutex> lock(mu);
            touch.push_back(mark);
        }
        std::vector<uint8_t> pl;
        if (fv.fun == kFunSelfPwr && fv.plen >= 4)
            pl = {fv.payload[0], fv.payload[1], fv.payload[2], fv.payload[3], 0x02};
        else if ((fv.fun == kFunSelfHoming || fv.fun == kFunSelfSleep) && fv.plen >= 3)
            pl = {fv.payload[0], fv.payload[1], fv.payload[2], 0x02};
        else if ((fv.fun == kFunSelfPosPid || fv.fun == kFunSelfCurPid || fv.fun == kFunSelfOtThresh) &&
                 fv.plen >= 2)
            pl = {fv.payload[0], fv.payload[1], 0x02};
        else if (fv.fun == kFunSelfVer && fv.plen == 4) {
            pl.assign(12, 0);
            pl[0] = fv.payload[0];
            pl[1] = fv.payload[1];
            pl[2] = 0x04;
            pl[3] = 0x03;
            pl[4] = 0x02;
            pl[5] = 0x01;
        } else if (fv.fun == kFunSelfLim && (fv.plen == 4 || fv.plen == 24)) {
            pl.assign(28, 0);
            pl[0] = fv.payload[0];
            pl[1] = fv.payload[1];
            pl[2] = fv.payload[2];
            pl[4] = 5;
            pl[5] = 1;
            pl[6] = 2;
            if (fv.plen == 24) std::memcpy(pl.data() + 8, fv.payload + 4, 20);
            else {
                const float amps = 1.5f;
                std::memcpy(pl.data() + 8, &amps, 4);
            }
        }
        if (fv.fun == kFunSoftPower && fv.plen == 1 && fv.payload[0] <= kSoftPowerOn) {
            pl = {0, static_cast<uint8_t>(fv.payload[0] == kSoftPowerOff ? 1 : 0)};
        }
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
    std::string name() const override { return "web-test"; }
};
int main() {
    int fails = 0;
    auto rejected = [&fails](const std::string &command) {
        if (handle_cmd(command).find("\"ok\":false") == std::string::npos) {
            std::cerr << "unexpected acceptance: " << command << "\n"; ++fails;
        }
    };
    rejected(R"({"type":"stream","on":1,"hz":500})");
    auto tr = std::make_unique<CaptureTransport>(); auto *raw = tr.get();
    g_hand.attach(std::move(tr));
    rejected(R"({"type":"pid_pos"})");
    rejected(R"({"type":"enable"})");
    rejected(R"({"type":"enable","slot":99,"scope":"bus","on":1,"drv":3})");
    rejected(R"({"type":"pid_pos","slot":0,"kp":NaN,"ki":0,"kd":0})");
    rejected(R"({"type":"pid_pos","slot":0,"kp":1e999,"ki":0,"kd":0})");
    rejected(R"({"type":"zero","type":"enable"})");
    rejected(R"({"type":"zero"} trailing)");
    rejected(R"({"type":"zero",})");
    rejected(R"({"type":"zero","unused":1})");
    rejected(R"({"type":"touch","src":0,"cmd":2,"data":[1,]})");
    rejected(R"({"type":"touch_iq"})");
    rejected(R"({"type":"touch_iq","on":1,"slot":6,"iq":0})");
    rejected(R"({"type":"touch_iq","on":1,"slot":0,"iq":1.5})");
    if (raw->sends != 0) ++fails;
    if (handle_cmd(R"({"type":"pid_pos","slot":0,"kp":1,"ki":0,"kd":0})").find("\"ok\":true") == std::string::npos || raw->sends != 1) ++fails;
    rejected(R"({"type":"ot_thresh","slot":0,"scope":"slot","power_off_c":70,"recover_c":85})");
    rejected(R"({"type":"ot_thresh","slot":0,"scope":"slot","power_off_c":160,"recover_c":70})");
    if (handle_cmd(R"({"type":"ot_thresh","slot":0,"scope":"slot","power_off_c":85,"recover_c":70})").find("\"ok\":true") == std::string::npos || raw->sends != 2) ++fails;
    if (handle_cmd(R"({"type":"can_sleep","slot":17,"scope":"slot","enter":1})").find("\"ok\":true") == std::string::npos || raw->sends != 3) ++fails;
    rejected(R"({"type":"open_spin","slot":0,"start":1,"freq_hz":5,"half_s":1})");
    rejected(R"({"type":"lim_save","slot":0,"limit_a":0,"power_off_c":85,"recover_c":70,"off_ms":1,"recover_ms":1})");
    rejected(R"({"type":"lim_save","slot":0,"limit_a":1,"power_off_c":70,"recover_c":85,"off_ms":1,"recover_ms":1})");
    rejected(R"({"type":"mit_oc","which":2})");
    const auto ver = handle_cmd(R"({"type":"motor_ver","slot":0})");
    if (ver.find("\"ok\":true") == std::string::npos || ver.find("1.2.3.4") == std::string::npos || raw->sends != 4) ++fails;
    const auto lim = handle_cmd(R"({"type":"lim_read","slot":0})");
    if (lim.find("\"ok\":true") == std::string::npos || lim.find("\"limit_a\":1.5") == std::string::npos || raw->sends != 5) ++fails;
    const auto saved = handle_cmd(R"({"type":"lim_save","slot":0,"limit_a":2,"power_off_c":90,"recover_c":60,"off_ms":10,"recover_ms":20})");
    if (saved.find("\"ok\":true") == std::string::npos || saved.find("\"off_ms\":10") == std::string::npos || raw->sends != 6) ++fails;
    if (handle_cmd(R"({"type":"mit_oc","which":255})").find("\"ok\":true") == std::string::npos || raw->sends != 7) ++fails;
    rejected(R"({"type":"soft_power"})");
    rejected(R"({"type":"soft_power","cmd":3})");
    const auto off = handle_cmd(R"({"type":"soft_power","cmd":1})");
    if (off.find("\"ok\":true") == std::string::npos || off.find("\"state\":1") == std::string::npos || raw->sends != 8) ++fails;
    rejected(R"({"type":"can_sleep","slot":99,"enter":1})");
    rejected(R"({"type":"stream","on":1,"hz":200,"wave":"nope"})");
    float cmd[kSelfMotorNum]{};
    cmd[0] = 8.f;
    if (!g_hand.setPositions(cmd)) ++fails;
    if (handle_cmd(R"({"type":"stream","on":1,"hz":200,"wave":"sine","period":0.5,"cyclic":0})").find("\"ok\":true") == std::string::npos) ++fails;
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    if (handle_cmd(R"({"type":"stream","on":0})").find("\"ok\":true") == std::string::npos) ++fails;
    {
        std::lock_guard<std::mutex> lock(raw->mu);
        if (raw->batch_pos0.size() < 8 || !(raw->batch_pos0.front() < 1.f &&
                                            raw->batch_pos0.back() > raw->batch_pos0.front() + 1.5f))
            ++fails;
        raw->batch_pos0.clear();
    }
    if (handle_cmd(R"({"type":"stream","on":1,"hz":200,"wave":"sine","period":0.5,"cyclic":0})").find("\"ok\":true") == std::string::npos) ++fails;
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    handle_cmd(R"({"type":"stream","on":0})");
    {
        std::lock_guard<std::mutex> lock(raw->mu);
        if (raw->batch_pos0.empty() || raw->batch_pos0.front() < 1.f) ++fails;
    }
    if (handle_cmd(R"({"type":"zero"})").find("\"ok\":true") == std::string::npos || g_sine.run.load()) ++fails;
    float peak[kSelfMotorNum]{};
    peak[0] = 12.f;
    if (!g_hand.setPositions(peak)) ++fails;
    if (handle_cmd(R"({"type":"touch_iq","on":1,"slot":0,"iq":-500})").find("\"ok\":true") == std::string::npos) ++fails;
    {
        std::lock_guard<std::mutex> lock(raw->mu);
        raw->touch.clear();
    }
    if (handle_cmd(R"({"type":"stream","on":1,"hz":500,"wave":"sine","period":0.2,"cyclic":1})").find("\"ok\":true") == std::string::npos) ++fails;
    bool saw_on = false;
    bool saw_off = false;
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(800) && !(saw_on && saw_off)) {
        {
            std::lock_guard<std::mutex> lock(raw->mu);
            bool on = false;
            for (const auto &mark : raw->touch) {
                if (!on) {
                    bool only = mark.touched[0] == 1 && mark.iq[0] == -500;
                    for (int i = 1; i < kSelfMotorNum; ++i) only = only && mark.touched[i] == 0;
                    if (only) on = true;
                } else {
                    bool clear = true;
                    for (int i = 0; i < kSelfMotorNum; ++i) clear = clear && mark.touched[i] == 0;
                    if (clear) {
                        saw_on = true;
                        saw_off = true;
                        break;
                    }
                }
            }
            if (on) saw_on = true;
        }
        if (!(saw_on && saw_off)) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (!saw_on || !saw_off) ++fails;
    if (handle_cmd(R"({"type":"stream","on":0})").find("\"ok\":true") == std::string::npos) ++fails;
    size_t before_off = 0;
    {
        std::lock_guard<std::mutex> lock(raw->mu);
        before_off = raw->touch.size();
    }
    if (handle_cmd(R"({"type":"touch_iq","on":0})").find("\"ok\":true") == std::string::npos) ++fails;
    {
        std::lock_guard<std::mutex> lock(raw->mu);
        if (raw->touch.size() != before_off + 1) ++fails;
        else {
            const auto &mark = raw->touch.back();
            for (int i = 0; i < kSelfMotorNum; ++i)
                if (mark.touched[i] != 0) ++fails;
        }
    }
    g_hand.disconnect();
    return fails ? 1 : 0;
}
