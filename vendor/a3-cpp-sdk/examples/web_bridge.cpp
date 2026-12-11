#include "a3/A3HandApi.h"
#include "a3/ITransport.h"
#include "a3/Protocol.h"
#include "a3/Tcp5001.h"
#include "a3/UsbCdc.h"
#include "CommandJson.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iostream>
#include <mutex>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <mmsystem.h>
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "winmm.lib")
#pragma comment(lib, "ws2_32.lib")
using socklen_t = int;
static void sock_close(SOCKET s) { closesocket(s); }
#else
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <signal.h>
#include <sys/socket.h>
#include <unistd.h>
using SOCKET = int;
constexpr int INVALID_SOCKET = -1;
static void sock_close(SOCKET s) { ::close(s); }
#endif

using namespace a3;

static A3HandApi g_hand;
static std::mutex g_log_mu;
static std::mutex g_command_mu;
static std::vector<std::string> g_logs;
static std::string g_webroot;
static int g_http_port = 8080;
static bool g_bind_lan = false;

struct SineSender {
    std::mutex mu;
    bool latched = false;
    bool cyclic = false;
    double t = 0;
    double period = 2;
    std::atomic<int> hz{500};
    float amp_self[kSelfMotorNum]{};
    float amp_mit[kMitMotorNum]{};
    float mit_vel[kMitMotorNum]{};
    float mit_iq[kMitMotorNum]{};
    std::atomic<bool> run{false};
    std::atomic<double> tx_hz{0};
    std::thread th;
    bool touch_iq = false;
    int touch_slot = 0;
    int32_t touch_iq_counts = 0;
    bool touch_have_prev = false;
    float touch_prev = 0.f;
    bool touch_on = false;
    bool touch_short_logged = false;
};

static SineSender g_sine;
static std::mutex g_touch_send_mu;

static void log_line(const std::string &s);
static void touch_iq_on_sample(const float self[kSelfMotorNum]);

static void sine_scale(double t, double period, bool cyclic, double *scale, double *t_out) {
    if (period < 0.05) period = 0.05;
    if (t < 0.0) t = 0.0;
    if (cyclic) {
        t = std::fmod(t, period);
        *scale = 0.5 * (1.0 - std::cos(2.0 * 3.14159265358979323846 * t / period));
        *t_out = t;
        return;
    }
    if (t >= period) {
        *scale = 1.0;
        *t_out = period;
        return;
    }
    *scale = 0.5 * (1.0 - std::cos(3.14159265358979323846 * t / period));
    *t_out = t;
}

struct WinTimerRes {
    WinTimerRes() {
#ifdef _WIN32
        timeBeginPeriod(1);
#endif
    }
    ~WinTimerRes() {
#ifdef _WIN32
        timeEndPeriod(1);
#endif
    }
};

static void sine_wait(std::chrono::steady_clock::time_point deadline) {
    using clock = std::chrono::steady_clock;
    while (g_sine.run.load()) {
        const auto remain = deadline - clock::now();
        if (remain <= clock::duration::zero()) return;
        if (remain > std::chrono::milliseconds(2))
            std::this_thread::sleep_for(remain - std::chrono::milliseconds(1));
        else
            std::this_thread::yield();
    }
}

static void sine_loop() {
    WinTimerRes timer;
    using clock = std::chrono::steady_clock;
    const double dt = 1.0 / g_sine.hz.load();
    auto next = clock::now();
    auto t0 = next;
    int count = 0;
    while (g_sine.run.load()) {
        sine_wait(next);
        if (!g_sine.run.load()) break;
        float self[kSelfMotorNum];
        float mpos[kMitMotorNum];
        float mvel[kMitMotorNum];
        float miq[kMitMotorNum];
        {
            std::lock_guard<std::mutex> lock(g_sine.mu);
            double scale = 0;
            double t_now = 0;
            sine_scale(g_sine.t, g_sine.period, g_sine.cyclic, &scale, &t_now);
            g_sine.t = t_now + dt;
            for (int i = 0; i < kSelfMotorNum; ++i)
                self[i] = static_cast<float>(g_sine.amp_self[i] * scale);
            for (int i = 0; i < kMitMotorNum; ++i) {
                mpos[i] = static_cast<float>(g_sine.amp_mit[i] * scale);
                mvel[i] = g_sine.mit_vel[i];
                miq[i] = g_sine.mit_iq[i];
            }
        }
        MitCmd mit[kMitMotorNum];
        for (int i = 0; i < kMitMotorNum; ++i) mit[i] = {mpos[i], mvel[i], miq[i]};
        std::string err;
        if (!g_hand.setHandTargets(self, mit) || !g_hand.sendOnce(&err)) {
            g_sine.run = false;
            log_line("正弦发送失败: " + (err.empty() ? g_hand.lastError() : err));
            break;
        }
        touch_iq_on_sample(self);
        ++count;
        const auto now = clock::now();
        const double elapsed = std::chrono::duration<double>(now - t0).count();
        if (elapsed >= 0.5) {
            g_sine.tx_hz = count / elapsed;
            count = 0;
            t0 = now;
        }
        next += std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(dt));
        if (clock::now() - next > std::chrono::duration<double>(dt * 2.0)) next = clock::now();
    }
    g_sine.tx_hz = 0;
}

static void sine_stop() {
    g_sine.run = false;
    if (g_sine.th.joinable()) g_sine.th.join();
}

static void sine_reset() {
    std::lock_guard<std::mutex> lock(g_sine.mu);
    g_sine.latched = false;
    g_sine.t = 0;
    std::fill(std::begin(g_sine.amp_self), std::end(g_sine.amp_self), 0.f);
    std::fill(std::begin(g_sine.amp_mit), std::end(g_sine.amp_mit), 0.f);
}

static bool sine_start(int hz, double period, bool cyclic, std::string *err) {
    if (!g_hand.connected()) {
        if (err) *err = "not connected";
        return false;
    }
    sine_stop();
    g_hand.stopStream();
    bool resume = false;
    bool cyclic_log = false;
    double t_log = 0;
    double period_log = 2;
    double scale_log = 0;
    {
        std::lock_guard<std::mutex> lock(g_sine.mu);
        const auto cur = g_hand.targetSelf();
        const auto tm = g_hand.targetMit();
        resume = g_sine.latched && g_sine.t > 0.0;
        if (!g_sine.latched) {
            if (period < 0.05) period = 0.05;
            g_sine.period = period;
            g_sine.cyclic = cyclic;
            g_sine.t = 0;
            for (int i = 0; i < kSelfMotorNum; ++i) g_sine.amp_self[i] = cur[static_cast<size_t>(i)];
            for (int i = 0; i < kMitMotorNum; ++i)
                g_sine.amp_mit[i] = tm[static_cast<size_t>(i)].pos_out_deg;
            g_sine.latched = true;
        }
        g_sine.touch_have_prev = false;
        g_sine.touch_short_logged = false;
        for (int i = 0; i < kMitMotorNum; ++i) {
            g_sine.mit_vel[i] = tm[static_cast<size_t>(i)].vel_out_rpm;
            g_sine.mit_iq[i] = tm[static_cast<size_t>(i)].iq_a;
        }
        double t_now = 0;
        sine_scale(g_sine.t, g_sine.period, g_sine.cyclic, &scale_log, &t_now);
        t_log = g_sine.t;
        period_log = g_sine.period;
        cyclic_log = g_sine.cyclic;
        g_sine.hz = hz;
    }
    g_sine.tx_hz = 0;
    g_sine.run = true;
    g_sine.th = std::thread(sine_loop);
    char buf[192];
    if (resume) {
        std::snprintf(buf, sizeof(buf),
                      "续发正弦 %s T=%.2fs 从 t=%.3fs（s=%.3f）%d Hz；转速/前馈保持框值",
                      cyclic_log ? "循环往复" : "单次", period_log, t_log, scale_log, hz);
    } else {
        std::snprintf(buf, sizeof(buf),
                      "开始正弦 %s T=%.2fs %d Hz；角度/行程 0→设定值，转速/前馈不走正弦",
                      cyclic_log ? "循环往复" : "单次", period_log, hz);
    }
    log_line(buf);
    return true;
}

static bool write_touch_iq(int slot, bool on, int32_t iq, std::string *err) {
    TouchIqFeed feeds[kSelfMotorNum]{};
    if (on) {
        if (slot < 0 || slot >= kSelfMotorNum) return false;
        feeds[slot].touched = 1;
        feeds[slot].iq_counts = iq;
    }
    return g_hand.setTouchIqFeed(feeds, err);
}

static void touch_iq_on_sample(const float self[kSelfMotorNum]) {
    std::lock_guard<std::mutex> send_lock(g_touch_send_mu);
    int slot = 0;
    int32_t iq = 0;
    float cur = 0.f;
    bool rising = false;
    bool falling = false;
    bool log_short = false;
    {
        std::lock_guard<std::mutex> lock(g_sine.mu);
        if (!g_sine.touch_iq || g_sine.touch_slot < 0 || g_sine.touch_slot >= kSelfMotorNum) return;
        slot = g_sine.touch_slot;
        iq = g_sine.touch_iq_counts;
        cur = self[slot];
        const float amp = g_sine.amp_self[slot];
        const float sign = amp >= 0.f ? 1.f : -1.f;
        if (!(std::fabs(amp) > 1.f)) {
            if (!g_sine.touch_short_logged) {
                g_sine.touch_short_logged = true;
                log_short = true;
            }
            g_sine.touch_prev = cur;
            g_sine.touch_have_prev = true;
        } else {
            g_sine.touch_short_logged = false;
            if (!g_sine.touch_have_prev) {
                g_sine.touch_prev = cur;
                g_sine.touch_have_prev = true;
            } else {
                const float thr = amp - sign * 1.f;
                const float side_prev = sign * (g_sine.touch_prev - thr);
                const float side_cur = sign * (cur - thr);
                if (side_prev < 0.f && side_cur >= 0.f && !g_sine.touch_on) rising = true;
                else if (side_prev > 0.f && side_cur <= 0.f && g_sine.touch_on) falling = true;
                else g_sine.touch_prev = cur;
            }
        }
    }
    if (log_short) log_line("触键前馈：该槽正弦幅度不超过 1 mm，不过线");
    if (!rising && !falling) return;
    std::string err;
    if (!write_touch_iq(slot, rising, iq, &err)) {
        log_line("0x212 发送失败: " + err);
        return;
    }
    {
        std::lock_guard<std::mutex> lock(g_sine.mu);
        if (g_sine.touch_iq && g_sine.touch_slot == slot) {
            g_sine.touch_prev = cur;
            g_sine.touch_on = rising;
        }
    }
    char buf[160];
    if (rising) {
        std::snprintf(buf, sizeof(buf), "0x212 触键 槽 #%02d IQ=%ld 位置 %.3f mm",
                      slot, static_cast<long>(iq), static_cast<double>(cur));
    } else {
        std::snprintf(buf, sizeof(buf), "0x212 撤销触键 槽 #%02d 位置 %.3f mm",
                      slot, static_cast<double>(cur));
    }
    log_line(buf);
}

static bool touch_iq_command(bool on, int slot, int32_t iq, std::string *err) {
    if (on && slotIsRotary(slot)) {
        if (err) *err = "旋转槽没有毫米行程";
        return false;
    }
    std::lock_guard<std::mutex> send_lock(g_touch_send_mu);
    if (!on) {
        bool was = false;
        {
            std::lock_guard<std::mutex> lock(g_sine.mu);
            was = g_sine.touch_iq || g_sine.touch_on;
        }
        if (was && g_hand.connected()) {
            if (!write_touch_iq(0, false, 0, err)) return false;
        }
        {
            std::lock_guard<std::mutex> lock(g_sine.mu);
            g_sine.touch_iq = false;
            g_sine.touch_on = false;
            g_sine.touch_have_prev = false;
            g_sine.touch_short_logged = false;
        }
        if (was) log_line("触键前馈已关闭，已撤销 0x212");
        return true;
    }
    bool clear_first = false;
    {
        std::lock_guard<std::mutex> lock(g_sine.mu);
        clear_first = g_sine.touch_on;
    }
    if (clear_first && g_hand.connected()) {
        if (!write_touch_iq(0, false, 0, err)) return false;
    }
    {
        std::lock_guard<std::mutex> lock(g_sine.mu);
        g_sine.touch_iq = true;
        g_sine.touch_slot = slot;
        g_sine.touch_iq_counts = iq;
        g_sine.touch_on = false;
        g_sine.touch_have_prev = false;
        g_sine.touch_short_logged = false;
    }
    char buf[160];
    std::snprintf(buf, sizeof(buf),
                  "触键前馈开启 槽 #%02d IQ=%ld；去程经过最大位置-1 mm 下发，回程经过该点撤销",
                  slot, static_cast<long>(iq));
    log_line(buf);
    return true;
}

static void log_line(const std::string &s) {
    std::lock_guard<std::mutex> lock(g_log_mu);
    g_logs.push_back(s);
    if (g_logs.size() > 200) g_logs.erase(g_logs.begin(), g_logs.begin() + 50);
    std::cout << s << std::endl;
}

static std::string json_escape(const std::string &s) {
    std::string o;
    o.reserve(s.size() + 8);
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') {
            o.push_back('\\');
            o.push_back(static_cast<char>(c));
        } else if (c == '\n')
            o += "\\n";
        else if (c == '\r')
            o += "\\r";
        else if (c < 0x20) {
            char b[8];
            std::snprintf(b, sizeof(b), "\\u%04x", c);
            o += b;
        } else
            o.push_back(static_cast<char>(c));
    }
    return o;
}

static std::string json_num(double v) {
    if (!std::isfinite(v)) return "null";
    char b[64];
    std::snprintf(b, sizeof(b), "%.6g", v);
    return b;
}

static std::string json_state() {
    const auto snapshot = g_hand.telemetrySnapshot();
    const auto &self = snapshot.self;
    const auto &prot = snapshot.protect;
    const auto &mit = snapshot.mit;
    const auto &board = snapshot.board;
    const auto &touch = snapshot.touch;
    auto tgt = g_hand.targetSelf();
    auto tmit = g_hand.targetMit();
    std::ostringstream os;
    const bool sine_on = g_sine.run.load();
    os << "{\"ok\":true,\"connected\":" << (g_hand.connected() ? "true" : "false")
       << ",\"link\":\"" << json_escape(g_hand.linkName()) << "\""
       << ",\"streaming\":" << ((g_hand.streaming() || sine_on) ? "true" : "false")
       << ",\"stream_hz\":" << (sine_on ? g_sine.hz.load() : g_hand.streamHz())
       << ",\"tx_hz\":" << json_num(sine_on ? g_sine.tx_hz.load() : g_hand.txHz())
       << ",\"rx_hz\":" << json_num(g_hand.rxHz())
       << ",\"rx_ok\":" << g_hand.rxOk()
       << ",\"seq\":" << snapshot.seq
       << ",\"tick_ms\":" << snapshot.tick_ms
       << ",\"fresh\":" << (snapshot.fresh ? "true" : "false")
       << ",\"age_ms\":" << snapshot.age_ms
       << ",\"touch_zero_parts\":" << g_hand.touchZeroParts();
    {
        std::lock_guard<std::mutex> lock(g_sine.mu);
        os << ",\"touch_iq\":" << (g_sine.touch_iq ? "true" : "false")
           << ",\"touch_iq_slot\":" << g_sine.touch_slot
           << ",\"touch_iq_active\":" << (g_sine.touch_on ? "true" : "false");
    }
    os << ",\"board\":{\"valid\":" << (board.valid ? "true" : "false")
       << ",\"ntc_c\":\"" << json_escape(decodeTempCenti(board.ntc_c_centi)) << "\""
       << ",\"ntc_b\":\"" << json_escape(decodeTempCenti(board.ntc_b_centi)) << "\""
       << ",\"vin24\":\"" << json_escape(decodeVinMv(board.vin24_mV)) << "\""
       << ",\"mcu\":\"" << json_escape(decodeTempCenti(board.mcu_centi)) << "\""
       << ",\"mit1\":\"" << json_escape(decodeTempCenti(board.mit1_centi)) << "\""
       << ",\"mit2\":\"" << json_escape(decodeTempCenti(board.mit2_centi)) << "\"}";
    os << ",\"self\":[";
    for (int i = 0; i < kSelfMotorNum; ++i) {
        if (i) os << ",";
        const auto &s = self[static_cast<size_t>(i)];
        const auto &p = prot[static_cast<size_t>(i)];
        os << "{\"slot\":" << i
           << ",\"bus\":\"" << slotBusName(i) << "\""
           << ",\"id\":" << slotLocalId(i)
           << ",\"kind\":\"" << (slotIsRotary(i) ? "旋转" : "直线") << "\""
           << ",\"unit\":\"" << slotUnit(i) << "\""
           << ",\"target\":" << json_num(tgt[static_cast<size_t>(i)])
           << ",\"pos\":" << json_num(s.pos_act)
           << ",\"pref\":" << json_num(s.pos_ref)
           << ",\"iq\":" << json_num(s.iq_meas)
           << ",\"iqref\":" << json_num(s.iq_ref)
           << ",\"grav\":\"" << json_escape(s.open_spin ? decodeHomingOrTheta(s.homing_or_theta) : decodeGravIq(s.grav_iq_mA)) << "\""
           << ",\"temp\":\"" << json_escape(s.open_spin ? "—" : decodeTempCenti(s.mcu_temp_centi)) << "\""
           << ",\"home\":\"" << json_escape(decodeHomingOrTheta(s.homing_or_theta)) << "\""
           << ",\"online\":" << (s.online ? "true" : "false")
           << ",\"prot\":\"" << json_escape(p.active ? fmtProtect(p.over_temp, p.over_current) : "—")
           << "\"}";
    }
    os << "],\"mit\":[";
    for (int i = 0; i < kMitMotorNum; ++i) {
        if (i) os << ",";
        const auto &m = mit[static_cast<size_t>(i)];
        os << "{\"idx\":" << i
           << ",\"target_pos\":" << json_num(tmit[static_cast<size_t>(i)].pos_out_deg)
           << ",\"target_vel\":" << json_num(tmit[static_cast<size_t>(i)].vel_out_rpm)
           << ",\"target_iq\":" << json_num(tmit[static_cast<size_t>(i)].iq_a)
           << ",\"pos\":" << json_num(m.pos_out_deg)
           << ",\"vel\":" << json_num(m.vel_out_rpm)
           << ",\"iq\":" << json_num(m.iq_a)
           << ",\"vbus\":" << json_num(m.vbus_v)
           << ",\"valid\":" << (m.valid ? "true" : "false")
           << ",\"online\":" << (m.online ? "true" : "false")
           << ",\"state\":\"" << json_escape(fmtMitState(m.state)) << "\""
           << ",\"calib\":\"" << json_escape(fmtMitCalib(m.calib)) << "\""
           << ",\"mode\":\"" << json_escape(fmtMitMode(m.mode)) << "\""
           << ",\"type\":\"" << json_escape(fmtMitType(m.mtype)) << "\""
           << ",\"faults\":\"" << json_escape(fmtMitFaults(m.fault)) << "\"}";
    }
    os << "],\"touch\":[";
    static const int kParts[6][3] = {{0, 1, 2}, {0, 1, 2}, {0, 1, 2}, {0, 1, 2}, {0, 1, 2}, {0, -1, -1}};
    static const char *kNames[] = {"小拇指 · CAN1", "无名指 · CAN1", "中指 · CAN2",
                                   "食指 · CAN2", "拇指 · CAN3", "手掌 · UART"};
    for (int src = 0; src < kTouchSlotNum; ++src) {
        if (src) os << ",";
        const auto &t = touch[static_cast<size_t>(src)];
        os << "{\"src\":" << src << ",\"name\":\"" << kNames[src] << "\""
           << ",\"online\":" << (t.online ? "true" : "false")
           << ",\"seq\":" << t.seq << ",\"cmd\":" << static_cast<int>(t.cmd)
           << ",\"mode\":" << static_cast<int>(t.mode)
           << ",\"ack\":\"" << json_escape(fmtTouchAck(t.ack)) << "\",\"parts\":[";
        bool first = true;
        for (int pi = 0; pi < 3; ++pi) {
            int idx = kParts[src][pi];
            if (idx < 0) continue;
            if (!first) os << ",";
            first = false;
            const auto &p = t.parts[static_cast<size_t>(idx)];
            os << "{\"idx\":" << idx << ",\"valid\":" << (p.valid ? "true" : "false")
               << ",\"rows\":" << p.rows << ",\"cols\":" << p.cols
               << ",\"ok\":" << p.ok << ",\"mean\":" << json_num(p.mean)
               << ",\"mx\":" << json_num(p.mx) << ",\"vals\":[";
            for (size_t vi = 0; vi < p.vals.size(); ++vi) {
                if (vi) os << ",";
                os << json_num(p.vals[vi]);
            }
            os << "]}";
        }
        os << "]}";
    }
    os << "],\"logs\":[";
    {
        std::lock_guard<std::mutex> lock(g_log_mu);
        size_t n = g_logs.size();
        size_t start = n > 40 ? n - 40 : 0;
        for (size_t i = start; i < n; ++i) {
            if (i > start) os << ",";
            os << "\"" << json_escape(g_logs[i]) << "\"";
        }
    }
    os << "]}";
    return os.str();
}

static std::string json_ports() {
    auto ports = listUsbPorts();
    std::ostringstream os;
    os << "{\"ok\":true,\"ports\":[";
    for (size_t i = 0; i < ports.size(); ++i) {
        if (i) os << ",";
        os << "{\"name\":\"" << json_escape(ports[i].name) << "\""
           << ",\"desc\":\"" << json_escape(ports[i].desc) << "\""
           << ",\"h7_cdc\":" << (ports[i].h7_cdc ? "true" : "false")
           << ",\"st_cdc\":" << (ports[i].h7_cdc ? "true" : "false") << "}";
    }
    os << "]}";
    return os.str();
}

static std::string json_eth_hosts(uint16_t port) {
    auto hosts = listEthHosts(port);
    log_line("ETH 扫描 :" + std::to_string(port) + " 找到 " + std::to_string(hosts.size()));
    std::ostringstream os;
    os << "{\"ok\":true,\"hosts\":[";
    for (size_t i = 0; i < hosts.size(); ++i) {
        if (i) os << ",";
        os << "\"" << json_escape(hosts[i]) << "\"";
    }
    os << "]}";
    return os.str();
}

static bool json_find_str(const std::string &j, const char *key, std::string *out) {
    CommandJson args; return CommandJson::parse(j, &args) && args.str(key, out);
}
static bool json_find_num(const std::string &j, const char *key, double *out) {
    CommandJson args; return CommandJson::parse(j, &args) && args.num(key, out);
}
static bool json_find_arr(const std::string &j, const char *key, std::vector<double> *out) {
    CommandJson args; return CommandJson::parse(j, &args) && args.arr(key, out);
}
static std::string json_ok(const std::string &msg = {}) {
    if (msg.empty()) return "{\"ok\":true}";
    return std::string("{\"ok\":true,\"msg\":\"") + json_escape(msg) + "\"}";
}

static std::string json_err(const std::string &e) {
    return std::string("{\"ok\":false,\"error\":\"") + json_escape(e) + "\"}";
}

static std::string handle_cmd(const std::string &body) {
    std::lock_guard<std::mutex> command(g_command_mu);
    CommandJson args;
    if (!CommandJson::parse(body, &args)) return json_err("invalid command JSON");
    std::string type;
    if (!json_find_str(body, "type", &type)) return json_err("缺少 type");
    const auto number = [&args](const char *key, double lo, double hi, bool integer = false, bool boolean = false) {
        auto v = args.get(key);
        if (!v || (v->kind != CommandJson::Value::Number && !(boolean && v->kind == CommandJson::Value::Boolean))) return false;
        return v->number >= lo && v->number <= hi && (!integer || std::floor(v->number) == v->number);
    };
    const auto text = [&args](const char *key) {
        auto v = args.get(key); return v && v->kind == CommandJson::Value::String && !v->text.empty();
    };
    const auto array = [&args](const char *key, size_t length, bool bytes = false) {
        auto v = args.get(key); if (!v || v->kind != CommandJson::Value::Array || v->array.size() != length) return false;
        for (double x : v->array)
            if (std::abs(x) > std::numeric_limits<float>::max() || (bytes && (x < 0 || x > 255 || std::floor(x) != x))) return false;
        return true;
    };
    std::string allowed = " type ";
    bool valid = true;
    if (type == "connect") {
        allowed += "link host port "; std::string link;
        valid = args.str("link", &link) && (link == "usb" || link == "eth");
        if (valid && link == "usb") valid = text("port") && !args.get("host");
        if (valid && link == "eth") valid = text("host") && (!args.get("port") || number("port", 1, 65535, true));
    } else if (type == "set_positions") {
        allowed += "self mit_pos mit_vel mit_iq "; valid = array("self", kSelfMotorNum);
        for (auto key : {"mit_pos", "mit_vel", "mit_iq"}) if (args.get(key)) valid = valid && array(key, kMitMotorNum);
        if (auto vel = args.get("mit_vel"))
            for (double value : vel->array) valid = valid && std::abs(value) <= std::numeric_limits<float>::max() / kMitGearRatio;
    } else if (type == "stream") {
        allowed += "on hz wave period cyclic "; valid = number("on", 0, 1, true, true);
        double on = 0; args.num("on", &on);
        valid = valid && ((!on && !args.get("hz")) || number("hz", 1, 1000, true));
        if (args.get("wave")) {
            std::string wave;
            valid = valid && args.str("wave", &wave) && (wave == "hold" || wave == "sine");
        }
        if (args.get("period")) valid = valid && number("period", std::numeric_limits<double>::min(), 3600);
        if (args.get("cyclic")) valid = valid && number("cyclic", 0, 1, true, true);
    } else if (type == "enable" || type == "home") {
        allowed += type == "enable" ? "slot scope on drv " : "slot scope iq_seek ";
        std::string scope; valid = number("slot", 0, kSelfMotorNum-1, true) && args.str("scope", &scope);
        valid = valid && (scope == "slot" || scope == "bus_lin" || scope == "bus_rot" ||
            (type == "enable" && (scope == "hand" || scope == "bus")));
        if (type == "enable") valid = valid && number("on", 0, 1, true, true) && number("drv", 1, 3, true);
        else valid = valid && number("iq_seek", std::numeric_limits<float>::min(), std::numeric_limits<float>::max());
    } else if (type == "pid_pos" || type == "pid_cur") {
        valid = number("slot", 0, kSelfMotorNum-1, true); allowed += "slot ";
        if (type == "pid_pos") {
            allowed += "kp ki kd ";
            for (auto key : {"kp", "ki", "kd"}) valid = valid && number(key, 0, std::numeric_limits<float>::max());
        } else {
            allowed += "id_kp id_ki id_kd iq_kp iq_ki iq_kd ";
            for (auto key : {"id_kp", "id_ki", "id_kd", "iq_kp", "iq_ki", "iq_kd"}) valid = valid && number(key, 0, std::numeric_limits<float>::max());
        }
    } else if (type == "motor_ver" || type == "lim_read") {
        allowed += "slot ";
        valid = number("slot", 0, kSelfMotorNum - 1, true);
    } else if (type == "lim_save") {
        allowed += "slot limit_a power_off_c recover_c off_ms recover_ms ";
        valid = number("slot", 0, kSelfMotorNum - 1, true) &&
            number("limit_a", std::numeric_limits<double>::min(), 6.0) &&
            number("power_off_c", -40, 150) && number("recover_c", -40, 150) &&
            number("off_ms", 0, 4294967295.0, true) &&
            number("recover_ms", 0, 4294967295.0, true);
        double off = 0, rec = 0, lim = 0;
        if (valid && args.num("power_off_c", &off) && args.num("recover_c", &rec) && args.num("limit_a", &lim)) {
            const float packed = static_cast<float>(lim);
            valid = rec >= -40.0 && rec < off && off <= 150.0 && packed > 0.f && packed <= kLimCurrentMaxA;
        }
    } else if (type == "touch_iq") {
        allowed += "on slot iq ";
        valid = number("on", 0, 1, true, true);
        double on_iq = 0;
        if (valid) args.num("on", &on_iq);
        if (valid && on_iq != 0.0) {
            valid = number("slot", 0, kSelfMotorNum - 1, true) &&
                    number("iq", -2147483648.0, 2147483647.0, true);
        } else if (valid) {
            if (args.get("slot")) valid = number("slot", 0, kSelfMotorNum - 1, true);
            if (args.get("iq")) valid = number("iq", -2147483648.0, 2147483647.0, true);
        }
    } else if (type == "mit_oc") {
        allowed += "which ";
        valid = number("which", 0, 1, true) || number("which", 255, 255, true);
    } else if (type == "soft_power") {
        allowed += "cmd ";
        valid = number("cmd", 0, 2, true);
    } else if (type == "can_sleep") {
        allowed += "slot scope enter ";
        std::string scope;
        valid = number("slot", 0, kSelfMotorNum - 1, true) && args.str("scope", &scope) &&
            (scope == "slot" || scope == "bus" || scope == "hand") &&
            number("enter", 0, 1, true, true);
    } else if (type == "ot_thresh") {
        allowed += "slot scope power_off_c recover_c ";
        std::string scope;
        valid = number("slot", 0, kSelfMotorNum - 1, true) && args.str("scope", &scope) &&
            (scope == "slot" || scope == "bus" || scope == "hand" ||
             scope == "bus_lin" || scope == "bus_rot") &&
            number("power_off_c", -40, 150) && number("recover_c", -40, 150);
        double off = 0, rec = 0;
        if (valid && args.num("power_off_c", &off) && args.num("recover_c", &rec))
            valid = rec >= -40.0 && rec < off && off <= 150.0;
    } else if (type == "touch_zero" || type == "touch_zero_clear") {
        valid = true;
    } else if (type == "touch") {
        allowed += "src cmd data "; auto data = args.get("data");
        valid = (number("src", 0, kTouchSlotNum-1, true) || number("src", 255, 255, true)) &&
            number("cmd", 0, 255, true) && data && data->kind == CommandJson::Value::Array &&
            data->array.size() <= 65531 && array("data", data->array.size(), true);
    } else if (type != "zero" && type != "send_once" && type != "disconnect") valid = false;
    for (const auto &field : args.fields)
        if (allowed.find(" " + field.first + " ") == std::string::npos) valid = false;
    if (!valid) return json_err("missing, unknown or invalid command argument");
    std::string err;
    if (type == "connect") {
        std::string link = "usb";
        json_find_str(body, "link", &link);
        if (link == "eth") {
            std::string host;
            if (!json_find_str(body, "host", &host) || host.empty()) return json_err("缺少 host");
            double port = 5001;
            json_find_num(body, "port", &port);
            if (!g_hand.connectEth(host, static_cast<uint16_t>(port), &err)) return json_err(err);
            log_line("已连接 ETH " + host + ":" + std::to_string(static_cast<int>(port)));
            return json_ok("已连接");
        }
        std::string port;
        if (!json_find_str(body, "port", &port)) return json_err("缺少 port");
        if (!g_hand.connectUsb(port, &err)) return json_err(err);
        log_line("已连接 USB " + port);
        return json_ok("已连接");
    }
    if (type == "disconnect") {
        touch_iq_command(false, 0, 0, &err);
        sine_stop();
        sine_reset();
        g_hand.disconnect();
        log_line("已断开");
        return json_ok();
    }
    if (type == "set_positions") {
        std::vector<double> self;
        json_find_arr(body, "self", &self);
        std::vector<double> mpos, mvel, miq;
        json_find_arr(body, "mit_pos", &mpos);
        json_find_arr(body, "mit_vel", &mvel);
        json_find_arr(body, "mit_iq", &miq);
        if (g_sine.run.load()) {
            std::lock_guard<std::mutex> lock(g_sine.mu);
            auto tm = g_hand.targetMit();
            for (int i = 0; i < kMitMotorNum; ++i) {
                if (static_cast<size_t>(i) < mvel.size())
                    g_sine.mit_vel[i] = static_cast<float>(mvel[static_cast<size_t>(i)]);
                else
                    g_sine.mit_vel[i] = tm[static_cast<size_t>(i)].vel_out_rpm;
                if (static_cast<size_t>(i) < miq.size())
                    g_sine.mit_iq[i] = static_cast<float>(miq[static_cast<size_t>(i)]);
                else
                    g_sine.mit_iq[i] = tm[static_cast<size_t>(i)].iq_a;
            }
            return json_ok();
        }
        float arr[kSelfMotorNum]{};
        auto cur = g_hand.targetSelf();
        for (int i = 0; i < kSelfMotorNum; ++i)
            arr[i] = (static_cast<size_t>(i) < self.size()) ? static_cast<float>(self[static_cast<size_t>(i)])
                                                            : cur[static_cast<size_t>(i)];
        auto tm = g_hand.targetMit();
        MitCmd cmds[kMitMotorNum];
        for (int i = 0; i < kMitMotorNum; ++i) {
            float p = (static_cast<size_t>(i) < mpos.size()) ? static_cast<float>(mpos[static_cast<size_t>(i)])
                                                             : tm[static_cast<size_t>(i)].pos_out_deg;
            float v = (static_cast<size_t>(i) < mvel.size()) ? static_cast<float>(mvel[static_cast<size_t>(i)])
                                                             : tm[static_cast<size_t>(i)].vel_out_rpm;
            float q = (static_cast<size_t>(i) < miq.size()) ? static_cast<float>(miq[static_cast<size_t>(i)])
                                                            : tm[static_cast<size_t>(i)].iq_a;
            cmds[i] = {p, v, q};
        }
        if (!g_hand.setHandTargets(arr, cmds)) return json_err(g_hand.lastError());
        return json_ok();
    }
    if (type == "send_once") {
        if (!g_hand.sendOnce(&err)) return json_err(err);
        return json_ok("已发一帧");
    }
    if (type == "stream") {
        double on = 0, hz = 500;
        json_find_num(body, "on", &on);
        json_find_num(body, "hz", &hz);
        if (on) {
            std::string wave = "hold";
            json_find_str(body, "wave", &wave);
            if (wave == "sine") {
                double period = 2, cyclic = 0;
                json_find_num(body, "period", &period);
                json_find_num(body, "cyclic", &cyclic);
                if (!sine_start(static_cast<int>(hz), period, cyclic != 0.0, &err)) return json_err(err);
            } else {
                sine_stop();
                if (!g_hand.startStream(static_cast<int>(hz), &err)) return json_err(err);
                log_line("开始连续发送（保持设定值）" + std::to_string(static_cast<int>(hz)) + " Hz");
            }
        } else {
            const bool was_sine = g_sine.run.load();
            double t_stop = 0;
            {
                std::lock_guard<std::mutex> lock(g_sine.mu);
                t_stop = g_sine.t;
            }
            sine_stop();
            g_hand.stopStream();
            if (was_sine) {
                char buf[96];
                std::snprintf(buf, sizeof(buf), "已停止（t=%.3fs），再点开始将从此位置续发", t_stop);
                log_line(buf);
            } else {
                log_line("已停止连续发送");
            }
        }
        return json_ok();
    }
    if (type == "zero") {
        sine_reset();
        float z[kSelfMotorNum]{};
        MitCmd mz[kMitMotorNum]{};
        g_hand.setHandTargets(z, mz);
        return json_ok("已置零");
    }
    if (type == "enable" || type == "home") {
        double slot = 0, on = 1, drv = 3, iq = 80;
        std::string scope = "slot";
        json_find_num(body, "slot", &slot);
        json_find_num(body, "on", &on);
        json_find_num(body, "drv", &drv);
        json_find_num(body, "iq_seek", &iq);
        json_find_str(body, "scope", &scope);
        uint8_t bus = 0, node = 0;
        if (!slotToBusNode(static_cast<int>(slot), &bus, &node)) return json_err("invalid slot");
        auto drv_u = static_cast<uint8_t>(drv);
        bool ok = true;
        if (type == "enable") {
            bool en = on != 0;
            if (scope == "hand") ok = g_hand.enable(kBusAll, kNodeAll, en, drv_u, &err);
            else if (scope == "bus") ok = g_hand.enable(bus, kNodeAll, en, drv_u, &err);
            else if (scope == "bus_lin") ok = g_hand.enableBusKind(bus, false, en, drv_u, &err);
            else if (scope == "bus_rot") ok = g_hand.enableBusKind(bus, true, en, drv_u, &err);
            else ok = g_hand.enableSlot(static_cast<int>(slot), en, drv_u, &err);
            if (ok) log_line(std::string(en ? "使能 " : "断电 ") + scope);
        } else {
            if (scope == "bus_lin") ok = g_hand.homeBusKind(bus, false, IqSeekCounts{static_cast<float>(iq)}, &err);
            else if (scope == "bus_rot") ok = g_hand.homeBusKind(bus, true, IqSeekCounts{static_cast<float>(iq)}, &err);
            else ok = g_hand.homeSlot(static_cast<int>(slot), IqSeekCounts{static_cast<float>(iq)}, &err);
            if (ok) log_line("回零 " + scope + " iq_seek=" + std::to_string(iq));
        }
        return ok ? json_ok() : json_err(err);
    }
    if (type == "pid_pos") {
        double slot = 0, kp = 0, ki = 0, kd = 0;
        json_find_num(body, "slot", &slot);
        json_find_num(body, "kp", &kp);
        json_find_num(body, "ki", &ki);
        json_find_num(body, "kd", &kd);
        if (!g_hand.setPosPid(static_cast<int>(slot), static_cast<float>(kp), static_cast<float>(ki),
                              static_cast<float>(kd), &err))
            return json_err(err);
        log_line("位置 PID 槽 " + std::to_string(static_cast<int>(slot)));
        return json_ok();
    }
    if (type == "pid_cur") {
        double slot = 0, a = 0, b = 0, c = 0, d = 0, e = 0, f = 0;
        json_find_num(body, "slot", &slot);
        json_find_num(body, "id_kp", &a);
        json_find_num(body, "id_ki", &b);
        json_find_num(body, "id_kd", &c);
        json_find_num(body, "iq_kp", &d);
        json_find_num(body, "iq_ki", &e);
        json_find_num(body, "iq_kd", &f);
        if (!g_hand.setCurPid(static_cast<int>(slot), static_cast<float>(a), static_cast<float>(b),
                              static_cast<float>(c), static_cast<float>(d), static_cast<float>(e),
                              static_cast<float>(f), &err))
            return json_err(err);
        log_line("电流 PID 槽 " + std::to_string(static_cast<int>(slot)));
        return json_ok();
    }
    if (type == "motor_ver") {
        double slot = 0;
        json_find_num(body, "slot", &slot);
        MotorVersion ver;
        if (!g_hand.queryMotorVersion(static_cast<int>(slot), &ver, 800, &err)) return json_err(err);
        const auto word = [](uint32_t v) {
            return std::to_string((v >> 24) & 0xFF) + "." + std::to_string((v >> 16) & 0xFF) + "." +
                   std::to_string((v >> 8) & 0xFF) + "." + std::to_string(v & 0xFF);
        };
        std::ostringstream os;
        os << "{\"ok\":true,\"rotary\":" << (ver.rotary ? "true" : "false")
           << ",\"image\":" << static_cast<int>(ver.image)
           << ",\"bank\":" << static_cast<int>(ver.bank)
           << ",\"version\":\"" << word(ver.version) << "\""
           << ",\"boot\":\"" << word(ver.boot_version) << "\"}";
        log_line(std::string(ver.rotary ? "旋转" : "直线") + "版本 " + word(ver.version));
        return os.str();
    }
    if (type == "lim_read" || type == "lim_save") {
        double slot = 0, limit_a = 0, off_c = 0, rec_c = 0, off_ms = 0, rec_ms = 0;
        json_find_num(body, "slot", &slot);
        CurrentLimit lim;
        bool ok = false;
        if (type == "lim_read") {
            ok = g_hand.readCurrentLimit(static_cast<int>(slot), &lim, 1500, &err);
        } else {
            json_find_num(body, "limit_a", &limit_a);
            json_find_num(body, "power_off_c", &off_c);
            json_find_num(body, "recover_c", &rec_c);
            json_find_num(body, "off_ms", &off_ms);
            json_find_num(body, "recover_ms", &rec_ms);
            ok = g_hand.saveCurrentLimit(static_cast<int>(slot), static_cast<float>(limit_a),
                                         static_cast<float>(off_c), static_cast<float>(rec_c),
                                         static_cast<uint32_t>(off_ms), static_cast<uint32_t>(rec_ms),
                                         &lim, 1500, &err);
        }
        if (!lim.valid) return json_err(err.empty() ? g_hand.lastError() : err);
        std::ostringstream os;
        os << "{\"ok\":" << (ok ? "true" : "false");
        if (!ok) os << ",\"error\":\"" << json_escape(err) << "\"";
        os << ",\"status\":" << static_cast<int>(lim.status)
           << ",\"source\":" << static_cast<int>(lim.source)
           << ",\"count\":" << static_cast<int>(lim.count)
           << ",\"fmt\":" << static_cast<int>(lim.version)
           << ",\"limit_a\":" << lim.limit_a
           << ",\"power_off_c\":" << lim.power_off_c
           << ",\"recover_c\":" << lim.recover_c
           << ",\"off_ms\":" << lim.off_ms
           << ",\"recover_ms\":" << lim.recover_ms << "}";
        log_line(ok ? (type == "lim_read" ? "已读取限流" : "已保存限流") : err);
        return os.str();
    }
    if (type == "touch_iq") {
        double on_iq = 0, slot = 0, iq = 0;
        json_find_num(body, "on", &on_iq);
        json_find_num(body, "slot", &slot);
        json_find_num(body, "iq", &iq);
        if (!touch_iq_command(on_iq != 0.0, static_cast<int>(slot), static_cast<int32_t>(iq), &err))
            return json_err(err);
        return json_ok();
    }
    if (type == "mit_oc") {
        double which = 0;
        json_find_num(body, "which", &which);
        if (!g_hand.clearMitOvercurrent(static_cast<uint8_t>(which), &err)) return json_err(err);
        log_line(which == 255 ? "清除两台 MIT 过流锁存" : "清除 MIT 过流锁存");
        return json_ok();
    }
    if (type == "soft_power") {
        double cmd = 0;
        json_find_num(body, "cmd", &cmd);
        if (cmd == kSoftPowerOff) {
            sine_stop();
            g_hand.stopStream();
        }
        SoftPower sp;
        const bool ok = g_hand.softPower(static_cast<uint8_t>(cmd), &sp, 800, &err);
        if (!sp.valid) return json_err(err.empty() ? g_hand.lastError() : err);
        const char *act = cmd == kSoftPowerOff ? "软关机" : cmd == kSoftPowerOn ? "恢复负载" : "查询软关机";
        if (ok) log_line(std::string(act) + (sp.state ? "，已关机" : "，负载开"));
        else log_line(err);
        std::ostringstream os;
        os << "{\"ok\":" << (ok ? "true" : "false");
        if (!ok) os << ",\"error\":\"" << json_escape(err) << "\"";
        os << ",\"status\":" << static_cast<int>(sp.status)
           << ",\"state\":" << static_cast<int>(sp.state) << "}";
        return os.str();
    }
    if (type == "can_sleep") {
        double slot = 0, enter = 1;
        std::string scope = "slot";
        json_find_num(body, "slot", &slot);
        json_find_num(body, "enter", &enter);
        json_find_str(body, "scope", &scope);
        uint8_t bus = 0, node = 0;
        if (!slotToBusNode(static_cast<int>(slot), &bus, &node)) return json_err("invalid slot");
        const bool asleep = enter != 0;
        bool ok = true;
        if (scope == "hand") ok = g_hand.setCanSleep(kBusAll, kNodeAll, asleep, &err);
        else if (scope == "bus") ok = g_hand.setCanSleep(bus, kNodeAll, asleep, &err);
        else ok = g_hand.setCanSleepSlot(static_cast<int>(slot), asleep, &err);
        if (ok) log_line(asleep ? "进入休眠 " + scope : "唤醒 " + scope);
        return ok ? json_ok() : json_err(err);
    }
    if (type == "ot_thresh") {
        double slot = 0, power_off = 85, recover = 70;
        std::string scope = "slot";
        json_find_num(body, "slot", &slot);
        json_find_num(body, "power_off_c", &power_off);
        json_find_num(body, "recover_c", &recover);
        json_find_str(body, "scope", &scope);
        uint8_t bus = 0, node = 0;
        if (!slotToBusNode(static_cast<int>(slot), &bus, &node)) return json_err("invalid slot");
        const float off = static_cast<float>(power_off);
        const float rec = static_cast<float>(recover);
        bool ok = true;
        if (scope == "hand") ok = g_hand.setOtThresh(kBusAll, kNodeAll, off, rec, &err);
        else if (scope == "bus") ok = g_hand.setOtThresh(bus, kNodeAll, off, rec, &err);
        else if (scope == "bus_lin" || scope == "bus_rot") {
            auto nodes = busKindNodes(static_cast<int>(bus), scope == "bus_rot");
            if (nodes.empty()) return json_err("该总线没有这类电机");
            for (uint8_t n : nodes) {
                if (!g_hand.setOtThresh(bus, n, off, rec, &err)) {
                    ok = false;
                    break;
                }
            }
        } else {
            ok = g_hand.setOtThreshSlot(static_cast<int>(slot), off, rec, &err);
        }
        if (ok) log_line("过热阈值 " + scope);
        return ok ? json_ok() : json_err(err);
    }
    if (type == "touch") {
        double src = 0, cmd = 2;
        json_find_num(body, "src", &src);
        json_find_num(body, "cmd", &cmd);
        std::vector<double> data;
        json_find_arr(body, "data", &data);
        std::vector<uint8_t> raw;
        for (double v : data) raw.push_back(static_cast<uint8_t>(static_cast<int>(v) & 0xFF));
        if (!g_hand.sendTouch(static_cast<uint8_t>(src), static_cast<uint8_t>(cmd),
                              raw.empty() ? nullptr : raw.data(), raw.size(), &err))
            return json_err(err);
        log_line("触觉 cmd=0x" + std::to_string(static_cast<int>(cmd)));
        return json_ok();
    }
    if (type == "touch_zero") {
        if (!g_hand.zeroTouch(&err)) return json_err(err);
        log_line("触觉清零：已保存 3 秒内最高值（" + std::to_string(g_hand.touchZeroParts()) + " 个部位）");
        return json_ok("已清零");
    }
    if (type == "touch_zero_clear") {
        g_hand.clearTouchZero();
        log_line("触觉清零：已取消基准");
        return json_ok("已取消清零");
    }
    return json_err("未知命令 " + type);
}

static std::string mime_of(const std::string &path) {
    if (path.size() >= 5 && path.substr(path.size() - 5) == ".html") return "text/html; charset=utf-8";
    if (path.size() >= 3 && path.substr(path.size() - 3) == ".js") return "application/javascript; charset=utf-8";
    if (path.size() >= 4 && path.substr(path.size() - 4) == ".css") return "text/css; charset=utf-8";
    if (path.size() >= 4 && path.substr(path.size() - 4) == ".svg") return "image/svg+xml";
    if (path.size() >= 4 && path.substr(path.size() - 4) == ".png") return "image/png";
    if (path.size() >= 4 && path.substr(path.size() - 4) == ".jpg") return "image/jpeg";
    if (path.size() >= 5 && path.substr(path.size() - 5) == ".jpeg") return "image/jpeg";
    if (path.size() >= 4 && path.substr(path.size() - 4) == ".ico") return "image/x-icon";
    return "application/octet-stream";
}

static bool read_file(const std::string &path, std::string *out) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    std::ostringstream ss;
    ss << in.rdbuf();
    *out = ss.str();
    return true;
}

static std::string exe_dir() {
#ifdef _WIN32
    char buf[MAX_PATH]{};
    GetModuleFileNameA(nullptr, buf, MAX_PATH);
    std::string p = buf;
    auto s = p.find_last_of("\\/");
    return s == std::string::npos ? "." : p.substr(0, s);
#else
    char buf[4096]{};
    ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) return ".";
    std::string p(buf, static_cast<size_t>(n));
    auto s = p.find_last_of('/');
    return s == std::string::npos ? "." : p.substr(0, s);
#endif
}

static std::string http_response(int code, const char *status, const std::string &ctype,
                                 const std::string &body) {
    std::ostringstream os;
    os << "HTTP/1.1 " << code << " " << status << "\r\n"
       << "Content-Type: " << ctype << "\r\n"
       << "Content-Length: " << body.size() << "\r\n"
       << "Cache-Control: no-store\r\n"
       << "Connection: close\r\n\r\n"
       << body;
    return os.str();
}

static void handle_client(SOCKET c) {
    std::string req;
    char buf[4096];
    while (req.find("\r\n\r\n") == std::string::npos) {
#ifdef _WIN32
        int n = recv(c, buf, sizeof(buf), 0);
#else
        ssize_t n = recv(c, buf, sizeof(buf), 0);
#endif
        if (n <= 0) {
            sock_close(c);
            return;
        }
        req.append(buf, static_cast<size_t>(n));
        if (req.size() > 2 * 1024 * 1024) {
            sock_close(c);
            return;
        }
    }
    auto hdr_end = req.find("\r\n\r\n");
    std::string headers = req.substr(0, hdr_end);
    std::string body = req.substr(hdr_end + 4);
    constexpr size_t kMaxHttpBody = 256 * 1024;
    size_t clen = 0;
    auto cl = headers.find("Content-Length:");
    if (cl == std::string::npos) cl = headers.find("content-length:");
    if (cl != std::string::npos) clen = static_cast<size_t>(std::strtoul(headers.c_str() + cl + 15, nullptr, 10));
    bool body_too_big = clen > kMaxHttpBody || body.size() > kMaxHttpBody;
    if (!body_too_big) {
        while (body.size() < clen) {
#ifdef _WIN32
            int n = recv(c, buf, sizeof(buf), 0);
#else
            ssize_t n = recv(c, buf, sizeof(buf), 0);
#endif
            if (n <= 0) break;
            body.append(buf, static_cast<size_t>(n));
            if (body.size() > kMaxHttpBody) {
                body_too_big = true;
                break;
            }
        }
    }
    std::istringstream hs(headers);
    std::string method, path, ver;
    hs >> method >> path >> ver;
    std::string query;
    auto q = path.find('?');
    if (q != std::string::npos) {
        query = path.substr(q + 1);
        path = path.substr(0, q);
    }
    std::string resp;
    if (body_too_big) {
        resp = http_response(413, "Payload Too Large", "text/plain", "too large");
    } else if (method == "OPTIONS") {
        resp = http_response(204, "No Content", "text/plain", "");
    } else if (method == "GET" && path == "/api/state") {
        resp = http_response(200, "OK", "application/json; charset=utf-8", json_state());
    } else if (method == "GET" && path == "/api/ports") {
        resp = http_response(200, "OK", "application/json; charset=utf-8", json_ports());
    } else if (method == "GET" && path == "/api/eth-hosts") {
        uint16_t port = 5001;
        auto p = query.find("port=");
        if (p != std::string::npos) {
            int v = std::atoi(query.c_str() + p + 5);
            if (v > 0 && v <= 65535) port = static_cast<uint16_t>(v);
        }
        try {
            resp = http_response(200, "OK", "application/json; charset=utf-8", json_eth_hosts(port));
        } catch (const std::exception &) {
            resp = http_response(500, "Error", "application/json; charset=utf-8",
                                 "{\"ok\":false,\"error\":\"eth scan failed\"}");
        }
    } else if (method == "POST" && path == "/api/cmd") {
        resp = http_response(200, "OK", "application/json; charset=utf-8", handle_cmd(body));
    } else if (method == "GET") {
        std::string rel = (path == "/" ? "/index.html" : path);
        if (rel.find("..") != std::string::npos) {
            resp = http_response(403, "Forbidden", "text/plain", "forbidden");
        } else {
            std::string file = g_webroot + rel;
#ifdef _WIN32
            std::replace(file.begin(), file.end(), '/', '\\');
#endif
            std::string content;
            if (read_file(file, &content))
                resp = http_response(200, "OK", mime_of(rel), content);
            else
                resp = http_response(404, "Not Found", "text/plain; charset=utf-8", "not found");
        }
    } else {
        resp = http_response(405, "Method Not Allowed", "text/plain", "no");
    }
    size_t off = 0;
    while (off < resp.size()) {
#ifdef _WIN32
        const int n = ::send(c, resp.data() + off, static_cast<int>(resp.size() - off), 0);
        if (n <= 0) break;
        off += static_cast<size_t>(n);
#else
        const ssize_t n = ::send(c, resp.data() + off, resp.size() - off, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (n == 0) break;
        off += static_cast<size_t>(n);
#endif
    }
    sock_close(c);
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if ((a == "--port" || a == "--http") && i + 1 < argc) g_http_port = std::atoi(argv[++i]);
        else if (a == "--webroot" && i + 1 < argc) g_webroot = argv[++i];
        else if (a == "--lan") g_bind_lan = true;
        else if (a == "-h" || a == "--help") {
            std::cout << "a3_web_bridge [--port 8080] [--webroot path] [--lan]\n"
                      << "  default bind 127.0.0.1 (no auth). --lan binds all interfaces.\n";
            return 0;
        }
    }
    if (g_webroot.empty()) {
        std::string dir = exe_dir();
        const char *cands[] = {"/webui/static", "/../webui/static", "/../../webui/static"};
        for (const char *c : cands) {
            std::string p = dir + c;
            std::ifstream t(p + "/index.html");
            if (t) {
                g_webroot = p;
                break;
            }
        }
        if (g_webroot.empty()) g_webroot = dir + "/webui/static";
    }
#ifndef _WIN32
    ::signal(SIGPIPE, SIG_IGN);
#endif
    if (!ensureWinsock()) {
        std::cerr << "WSAStartup 失败\n";
        return 1;
    }
    g_hand.setDisconnectCallback([](Err, const std::string &reason) { log_line("断开: " + reason); });
    SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == INVALID_SOCKET) {
        std::cerr << "socket 失败\n";
        return 1;
    }
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char *>(&one), sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(g_bind_lan ? INADDR_ANY : INADDR_LOOPBACK);
    addr.sin_port = htons(static_cast<uint16_t>(g_http_port));
    if (bind(s, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
        std::cerr << "bind :" << g_http_port << " 失败\n";
        return 1;
    }
    listen(s, 16);
    std::cout << "A3 HTML 上位机  http://127.0.0.1:" << g_http_port << "/\n";
    if (g_bind_lan)
        std::cout << "警告: --lan 监听所有网卡，无鉴权，可远程使能电机\n";
    std::cout << "静态目录  " << g_webroot << "\n";
    for (;;) {
        sockaddr_in cli{};
        socklen_t n = sizeof(cli);
        SOCKET c = accept(s, reinterpret_cast<sockaddr *>(&cli), &n);
        if (c == INVALID_SOCKET) continue;
        try {
            std::thread(handle_client, c).detach();
        } catch (...) {
            sock_close(c);
        }
    }
}
