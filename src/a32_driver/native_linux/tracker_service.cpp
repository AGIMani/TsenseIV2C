// Owns one hand connection. The Unix socketpairs are created by the track
// parent and inherited by this process only. Disconnecting the command socket
// revokes motion; no power-off frame is emitted by any shutdown path.
#include "a32_native.hpp"
#include "tracker_planner.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <utility>
#include <sys/socket.h>
#include <unistd.h>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using tracker::Pose;
constexpr auto period = 2ms;
constexpr int64_t maxAgeNs = 400000000;
constexpr size_t historySize = 800;

int64_t nowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
std::string jsonString(const std::string& value) {
    std::ostringstream out;
    out << '"';
    for (unsigned char ch : value) {
        if (ch=='"' || ch=='\\') out << '\\' << ch;
        else if (ch<32) out << "\\u00" << std::hex << std::setw(2) << std::setfill('0') << int(ch) << std::dec;
        else out << ch;
    }
    out << '"';
    return out.str();
}
template<class T> T read(std::istream& in) {
    T value{};
    if (!(in >> value)) throw std::runtime_error("missing or invalid request parameter");
    return value;
}
double finiteNumber(std::istream& in) {
    auto v=read<double>(in);
    if (!std::isfinite(v)) throw std::runtime_error("non-finite request parameter");
    return v;
}
bool flag(std::istream& in) {
    auto n=read<int>(in);
    if(n!=0 && n!=1) throw std::runtime_error("expected boolean flag");
    return n==1;
}
void end(std::istream& in) {
    if (in >> std::ws && in.peek()!=std::char_traits<char>::eof())
        throw std::runtime_error("unexpected trailing request parameters");
}
std::string readString(std::istream& in) {
    std::string result;
    if (!(in>>std::quoted(result)) || result.empty()) throw std::runtime_error("missing path/address");
    return result;
}
Pose readPose(std::istream& in) {
    Pose q;
    for (double& x : q) x=finiteNumber(in);
    return q;
}
std::optional<std::string> receive(int fd) {
    std::array<char,128*1024> buf;
    ssize_t size;
    do { size=::recv(fd,buf.data(),buf.size(),MSG_TRUNC); } while(size<0 && errno==EINTR);
    if (size<=0) return std::nullopt;
    if (size>static_cast<ssize_t>(buf.size())) return std::string("OVERSIZE");
    return std::string(buf.data(),static_cast<size_t>(size));
}
bool reply(int fd, const std::string& message) {
    ssize_t count;
    do { count=::send(fd,message.data(),message.size(),MSG_NOSIGNAL); } while(count<0 && errno==EINTR);
    return count==static_cast<ssize_t>(message.size());
}
template<class Array> void numbers(std::ostream& out,const Array& values) {
    out << '[';
    for (size_t i=0;i<values.size();++i) { if (i) out << ','; out<<values[i]; }
    out << ']';
}

struct Target {
    int64_t epoch{}, sequence{-1}, captured{}, parent{-1}, tick{};
    Pose q{};
    std::optional<Pose> gains;
    tracker::Motion start{};
    std::vector<tracker::Motion> path;
};

// Local socketpair only. Each row is 20 positions, velocities and accelerations
// in the configured joint order. No text rounding at the splice.
void readPath(std::istream& in,Target& t) {
    static_assert(sizeof(tracker::Motion)==60*sizeof(double));
    t.parent=read<int64_t>(in);
    t.tick=read<int64_t>(in);
    const int count=read<int>(in);
    if (t.tick<0 || count<1 || count>256 || in.get()!='\n')
        throw std::invalid_argument("invalid trajectory header");
    t.path.resize(count);
    if (!in.read(reinterpret_cast<char*>(&t.start),sizeof(t.start)) ||
        !in.read(reinterpret_cast<char*>(t.path.data()),count*sizeof(t.start)) ||
        in.peek()!=std::char_traits<char>::eof())
        throw std::invalid_argument("invalid trajectory payload");
    t.q=t.path.back().q;
}

struct Sample {
    int64_t tick{}, frame{-1}, sourceEpoch{}, sentUnixMs{};
    bool direct{};
    double dt{}, plannerDt{};
    std::optional<double> firstWriteAgeMs;
    Pose pose{}, raw{};
    std::array<float,18> self{};
    std::array<float,2> mit{};
    SendTiming timing{};
};
struct Status {
    bool armed{};
    int64_t epoch{}, accepted{-1};
    uint64_t below{},above{},intervals{};
    Pose target{};
    Sample last{};
    std::string error;
};
void timingJson(std::ostream& out,const SendTiming& t) {
    out<<",\"sequence\":"<<t.sequence<<",\"started_ns\":"<<t.startedNs
       <<",\"finished_ns\":"<<t.finishedNs<<",\"interval_ms\":"<<t.intervalMs
       <<",\"duration_ms\":"<<t.durationMs;
}
void writeAgeJson(std::ostream& out,const Sample& s) {
    out<<",\"target_first_write_age_ms\":";
    if (s.firstWriteAgeMs) out<<*s.firstWriteAgeMs;
    else out<<"null";
}
void sampleJson(std::ostream& out,const Sample& s) {
    out<<"{\"tick\":"<<s.tick<<",\"frame_id\":"<<s.frame<<",\"source_epoch\":"<<s.sourceEpoch<<",\"sent_at_unix_ms\":"<<s.sentUnixMs
       <<",\"direct\":"<<std::boolalpha<<s.direct<<",\"control_dt_s\":"<<s.dt
       <<",\"planner_dt_s\":";
    if(s.direct) out<<"null"; else out<<s.plannerDt;
    out<<",\"pose\":"; numbers(out,s.pose);
    out<<",\"raw\":"; numbers(out,s.raw);
    out<<",\"self\":"; numbers(out,s.self);
    out<<",\"mit_pos\":"; numbers(out,s.mit);
    timingJson(out,s.timing); writeAgeJson(out,s); out<<'}';
}

class Service {
    using Handle = std::unique_ptr<Context,decltype(&a32_destroy)>;
    Handle device{a32_create(),a32_destroy};
    std::unique_ptr<tracker::Planner> planner;
    std::mutex lifecycle, mailbox, snapshots;
    // lifecycle serializes the actual write with stop/arm, never with a reader.
    bool armed{}, direct{}, segmented{};
    std::atomic<bool> done{false};
    std::atomic<int64_t> epoch{0}, sourceStartNs{0}, heartbeat{0};
    std::atomic<uint64_t> rejected{0};
    Target latest;
    std::deque<Target> scheduled;
    // Frame numbers may restart after RESET_SOURCE. All scheduled paths and
    // their parent IDs are scoped to a single source epoch.
    int64_t revision{-1};
    std::optional<Pose> activeGains;
    int64_t activeFrame{-1}, activeSourceEpoch{};
    Status current, published;
    // The writer keeps the authoritative history. A paused UI reader may
    // delay observation, but never stalls the control clock or loses a write
    // unless the entire bounded history is overrun.
    std::array<Sample,historySize> writerHistory{}, history{};
    int commandFd,targetFd,observeFd;

    void check(int ok) {
        if (ok) return;
        char message[1024]{};
        a32_last_error(device.get(),message,sizeof(message));
        throw std::runtime_error(*message?message:"native hand operation failed");
    }
    void inspectSafety() {
        ControlState s{};
        check(a32_control_state(device.get(),&s));
        if (!s.connected) throw std::runtime_error("A3.2 connection lost");
        if (s.homingMask) throw std::runtime_error("A3.2 motor homing");
        if (s.mitFaultMask) throw std::runtime_error("A3.2 external MIT motor fault");
    }
    void publish(bool sample=false) {
        current.armed=armed;
        current.epoch=epoch.load();
        if (sample) writerHistory[static_cast<size_t>(current.last.tick)%historySize]=current.last;
        std::unique_lock<std::mutex> lock(snapshots,std::defer_lock);
        if (sample && armed) {
            if (!lock.try_lock()) return;
        } else {
            lock.lock();
        }
        const int64_t oldest=std::max(published.last.tick+1,
                                     current.last.tick-static_cast<int64_t>(historySize)+1);
        for (int64_t tick=oldest;tick<=current.last.tick;++tick) {
            const auto index=static_cast<size_t>(tick)%historySize;
            history[index]=writerHistory[index];
        }
        published=current;
    }
    void revoke(const std::string& why={}) {
        armed=false;
        scheduled.clear(); revision=-1;
        ++epoch;
        current.accepted=-1;
        activeFrame=-1;
        current.target=current.last.pose;
        current.error=why;
        check(a32_stop_sending(device.get()));
        publish();
    }
    Sample writePose(const Pose& q,const Pose& raw,int64_t frame) {
        Sample sample;
        sample.pose=q;
        sample.raw=raw;
        sample.frame=frame;
        // Enable seeds and pre-observation holds must match the actual start pose.
        planner->encode(q,sample.self,sample.mit,
                        frame>=0 && activeGains ? &*activeGains : nullptr);
        // Current A3.2 has two physical 50:1 MIT motors. The vendor ABI also
        // accepts output-axis degrees for 50:1, so both channels are identity.
        check(a32_send_targets(device.get(),sample.self.data(),sample.mit.data(),&sample.timing));
        sample.tick=current.last.tick+1;
        sample.sentUnixMs=std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        return sample;
    }
    // Called under lifecycle by both the writer and the forecast reader.
    // At high input rates more than one checked splice can fit in the short
    // lookahead. They must be visible to the next forecast before they run.
    void reservePath() {
        Target path;
        {
            std::unique_lock<std::mutex> reader(mailbox,std::try_to_lock);
            if (!reader.owns_lock() || latest.sequence<0) return;
            path=std::exchange(latest,Target{});
        }
        // A stationary hold can last indefinitely. Rebase its start to this
        // write so subsequent forecasts count from the real activation tick.
        if (path.tick<current.last.tick && !planner->remaining() && path.parent==revision)
            path.tick=current.last.tick;
        // Reservations are absolute ticks, never a FIFO of whole moves.
        // A fresher plan can supersede the suffix from its own splice onward.
        auto next=std::lower_bound(scheduled.begin(),scheduled.end(),path.tick,
            [](const Target& plan,int64_t tick){ return plan.tick<tick; });
        if (path.epoch!=epoch || path.path.empty() || path.sequence<=current.accepted ||
            path.tick<current.last.tick || path.tick>current.last.tick+512) {
            ++rejected;
            return;
        }
        // Check the parent before evicting any still-valid scheduled suffix.
        if (next==scheduled.begin()) {
            if (path.parent!=revision || !(path.start==planner->forecast(path.tick-current.last.tick))) {
                ++rejected;
                return;
            }
        } else {
            const auto& base=*std::prev(next);
            const auto index=std::min(static_cast<size_t>(path.tick-base.tick),base.path.size())-1;
            if (path.parent!=base.sequence || !(path.start==base.path[index])) {
                ++rejected;
                return;
            }
        }
        scheduled.erase(next,scheduled.end());
        scheduled.push_back(std::move(path));
    }
    Target nextTarget() {
        if (!segmented) {
            std::unique_lock<std::mutex> reader(mailbox,std::try_to_lock);
            if (reader.owns_lock() && latest.sequence>=0)
                return std::exchange(latest,Target{});
            return {};
        }
        reservePath();
        if (scheduled.empty() || scheduled.front().tick>current.last.tick) return {};
        Target due=std::move(scheduled.front());
        scheduled.pop_front();
        return due;
    }
    void controlLoop() {
        auto previous=Clock::now(),deadline=previous+period;
        while (!done.load()) {
            std::this_thread::sleep_until(deadline);
            const auto now=Clock::now();
            const auto dt=std::chrono::duration<double>(now-previous).count();
            previous=now;
            deadline+=period;
            if (deadline<=now) deadline=now+period;
            std::lock_guard<std::mutex> lock(lifecycle);
            if (!armed || done.load()) continue;
            try {
                inspectSafety();
                if (nowNs()-heartbeat.load()>2000000000)
                    throw std::runtime_error("web client heartbeat timed out");
                Target input=nextTarget();
                if (input.epoch==epoch && input.sequence>current.accepted) {
                    // A missed tick may only be used after reaching an exact
                    // stationary endpoint. Never install a late moving start.
                    const bool matching=segmented ?
                        (!input.path.empty() && input.parent==revision &&
                         (input.tick==current.last.tick || !planner->remaining()) &&
                         input.start==planner->forecast(0)) : input.path.empty();
                    if (matching && input.captured>=sourceStartNs.load() && nowNs()-input.captured<maxAgeNs) {
                        if (segmented) {
                            planner->splice(input.start,std::move(input.path));
                            revision=input.sequence;
                        } else planner->target(input.q);
                        activeGains=input.gains;
                        current.target=input.q;
                        current.accepted=activeFrame=input.sequence;
                        activeSourceEpoch=input.epoch;
                    } else {
                        // Descendants were checked against the discarded path.
                        scheduled.clear();
                        ++rejected;
                    }
                }
                // A stale input does not replace a previously approved target.
                if (direct && activeFrame<0) continue;
                auto q=planner->step(std::min(dt,.004),direct);
                auto sample=writePose(q,planner->raw_sample(),activeFrame);
                if (activeFrame>=0 &&
                    (current.last.frame!=activeFrame || current.last.sourceEpoch!=activeSourceEpoch)) {
                    // Receipt and native SendTiming use the same host monotonic
                    // clock; this is recorded exactly once per applied target.
                    sample.firstWriteAgeMs=static_cast<double>(sample.timing.finishedNs-input.captured)/1e6;
                }
                sample.sourceEpoch=activeSourceEpoch;
                sample.direct=direct; sample.dt=dt; sample.plannerDt=segmented ? .002 : std::min(dt,.004);
                planner->commit();
                if (sample.timing.intervalMs>=0) {
                    ++current.intervals;
                    current.below+=sample.timing.intervalMs<1.;
                    current.above+=sample.timing.intervalMs>4.;
                }
                current.last=sample;
                publish(true);
            } catch(const std::exception& e) { revoke(e.what()); }
        }
    }
    void inputs() {
        int64_t lastEpoch=-1,lastSequence=-1;
        while (auto packet=receive(targetFd)) {
            try {
                std::istringstream in(*packet);
                const auto op=read<std::string>(in);
                const auto generation=read<int64_t>(in);
                if (generation!=epoch) { ++rejected; continue; }
                if (op=="HEARTBEAT") { end(in); heartbeat=nowNs(); continue; }
                if (op!="TARGET" && op!="PATH") throw std::runtime_error("unknown target message");
                Target received;
                received.epoch=generation; received.sequence=read<int64_t>(in);
                received.captured=read<int64_t>(in);
                if (op=="PATH") {
                    readPath(in,received);
                } else {
                    received.q=readPose(in);
                    if (in >> std::ws && !in.eof()) {
                        received.gains=readPose(in);
                        for (double gain : *received.gains)
                            if (gain<0. || gain>2.) throw std::invalid_argument("invalid SDK slot gain");
                    }
                    end(in);
                }
                const auto now=nowNs();
                if (received.sequence<0 || received.captured<=0 || received.captured<sourceStartNs.load() ||
                    received.captured>now ||
                    now-received.captured>=maxAgeNs) { ++rejected; continue; }
                std::lock_guard<std::mutex> write(mailbox);
                if (generation!=epoch || (lastEpoch==generation && lastSequence>=received.sequence)) {
                    ++rejected; continue;
                }
                lastEpoch=generation; lastSequence=received.sequence;
                latest=std::move(received);
            } catch(const std::exception&) { ++rejected; }
        }
        // The producer's loss cannot leave the command owner transmitting.
        ::shutdown(commandFd,SHUT_RD);
    }
    void handleCommand(std::istream& in) {
        const auto op=read<std::string>(in);
        std::lock_guard<std::mutex> lock(lifecycle);
        if (op=="ESTOP") {
            // Retire in-flight solves and queued segments before the driver-off
            // broadcast. No writer or ARM can run between these operations.
            end(in); revoke();
            check(a32_disable_drivers(device.get()));
        } else if (op=="STOP" || op=="CLOSE" || op=="DISCONNECT") {
            end(in); revoke();
            if (op=="CLOSE") done=true;
            if (op=="DISCONNECT") check(a32_disconnect(device.get()));
        } else if (op=="SOFT_OFF" || op=="RESTORE_LOAD") {
            if (read<int64_t>(in)!=epoch) throw std::runtime_error("obsolete load request");
            end(in);
            if (armed) throw std::runtime_error("stop tracking before switching load");
            revoke();
            check(a32_soft_power(device.get(),op=="RESTORE_LOAD"));
        } else if (op=="RESET_SOURCE") {
            end(in);
            sourceStartNs=nowNs();
            ++epoch;
            current.accepted=-1; scheduled.clear(); revision=-1;
            // Source frame numbers restart at zero. The previously approved
            // motion, watchdog deadline and permission to transmit persist.
            publish();
        } else if (op=="USB" || op=="TCP") {
            auto path=readString(in);
            int port=op=="TCP"?read<int>(in):0;
            end(in); revoke();
            if (op=="USB") check(a32_connect_usb(device.get(),path.c_str()));
            else {
                if (port<1 || port>65535) throw std::runtime_error("invalid TCP port");
                check(a32_connect_eth(device.get(),path.c_str(),static_cast<unsigned short>(port)));
            }
        } else if (op=="CONFIG_JOINTS") {
            if (armed) throw std::runtime_error("stop before configuring planner");
            std::array<tracker::JointConfig,20> joints;
            for (auto& j : joints) {
                j.name=read<std::string>(in); j.lower=finiteNumber(in); j.upper=finiteNumber(in);
                j.direction=finiteNumber(in); j.offset=finiteNumber(in);
                j.motor_lower=finiteNumber(in); j.motor_upper=finiteNumber(in);
                j.slot=read<int>(in);
            }
            end(in);
            planner=std::make_unique<tracker::Planner>(joints);
        } else if (op=="ARM_IF") {
            if (read<int64_t>(in)!=epoch) throw std::runtime_error("obsolete arm generation");
            if (!planner || armed) throw std::runtime_error("invalid arm state");
            bool newDirect=flag(in), newSegmented=flag(in);
            if (newDirect && newSegmented) throw std::invalid_argument("invalid trajectory mode");
            Pose q=readPose(in); end(in);
            inspectSafety();
            planner->seed(q);
            planner->target(q);
            auto sample=writePose(q,q,-1);
            sample.direct=newDirect; segmented=newSegmented; sample.sourceEpoch=epoch.load()+1;
            current.last=sample;
            writerHistory[static_cast<size_t>(sample.tick)%historySize]=sample;
            try {
                check(a32_enable_all(device.get(),1));
            } catch(const std::exception& e) { revoke(e.what()); throw; }
            direct=newDirect;
            sourceStartNs=nowNs();
            ++epoch; activeFrame=-1; activeSourceEpoch=epoch; heartbeat=nowNs(); armed=true;
            current.error.clear(); current.target=q; current.accepted=-1;
            current.below=current.above=current.intervals=0;
            publish(true);
        } else if (op=="HOME" || op=="RESET" || op=="ENABLE_HOME") {
            if (read<int64_t>(in)!=epoch) throw std::runtime_error("obsolete homing generation");
            if (armed) throw std::runtime_error("stop control before homing");
            if (op=="ENABLE_HOME") { end(in); check(a32_enable_all(device.get(),1)); }
            else {
                auto slot=read<int>(in);
                if (op=="RESET") { end(in); check(a32_home_reset_slot(device.get(),slot)); }
                else {
                    const auto iq=finiteNumber(in); end(in);
                    if (iq<=0 || iq>1000) throw std::runtime_error("invalid homing current");
                    check(a32_home_slot(device.get(),slot,static_cast<float>(iq)));
                }
            }
        } else throw std::runtime_error("unknown tracker command: "+op);
    }
    std::string inspect(std::istream& in) {
        const auto op=read<std::string>(in);
        if (op=="STATE") {
            end(in);
            std::array<char,32768> buf{};
            int size=a32_state(device.get(),buf.data(),static_cast<int>(buf.size()));
            if (size<=0 || size>static_cast<int>(buf.size())) throw std::runtime_error("state snapshot failed");
            return std::string(buf.data(),static_cast<size_t>(size-1));
        }
        std::ostringstream out;
        out<<std::setprecision(17)<<std::boolalpha;
        if (op=="FORECAST") {
            const int lead=read<int>(in); end(in);
            if (lead<1 || lead>256) throw std::invalid_argument("invalid forecast horizon");
            tracker::Motion state;
            Pose goal;
            int64_t tick,finish,parent,stamp,generation;
            {
                // Copy only. JSON serialization and socket I/O stay off the writer lock.
                std::lock_guard<std::mutex> lock(lifecycle);
                if (!armed || !segmented) throw std::runtime_error("trajectory mode inactive");
                stamp=nowNs();
                generation=epoch;
                const auto desired=current.last.tick+lead;
                reservePath();
                auto next=std::lower_bound(scheduled.begin(),scheduled.end(),desired,
                    [](const Target& plan,int64_t t){ return plan.tick<t; });
                if (next!=scheduled.begin()) {
                    const auto& base=*std::prev(next);
                    parent=base.sequence;
                    finish=base.tick+static_cast<int64_t>(base.path.size());
                    tick=std::min(desired,finish);
                    state=base.path[tick-base.tick-1];
                    goal=base.q;
                } else {
                    parent=revision;
                    finish=current.last.tick+static_cast<int64_t>(planner->remaining());
                    tick=std::min(desired,finish);
                    state=planner->forecast(tick-current.last.tick);
                    goal=current.target;
                }
            }
            out<<"{\"epoch\":"<<generation<<",\"parent\":"<<parent<<",\"tick\":"<<tick
               <<",\"finish\":"<<finish<<",\"stamp\":"<<stamp<<",\"pose\":";
            numbers(out,state.q);
            out<<",\"velocity\":"; numbers(out,state.v);
            out<<",\"acceleration\":"; numbers(out,state.a);
            out<<",\"goal\":"; numbers(out,goal); out<<'}';
        } else if (op=="STATUS") {
            end(in);
            Status s;
            { std::lock_guard<std::mutex> lock(snapshots); s=published; }
            out<<"{\"armed\":"<<s.armed<<",\"epoch\":"<<s.epoch<<",\"tick\":"<<s.last.tick
               <<",\"frame_id\":"<<s.last.frame<<",\"applied_epoch\":"<<s.last.sourceEpoch<<",\"accepted_frame_id\":"<<s.accepted
               <<",\"rejected_targets\":"<<rejected.load()<<",\"pose\":"; numbers(out,s.last.pose);
            out<<",\"raw\":"; numbers(out,s.last.raw);
            out<<",\"target\":"; numbers(out,s.target);
            out<<",\"error\":"<<jsonString(s.error)
               <<",\"below_1ms\":"<<s.below<<",\"above_4ms\":"<<s.above<<",\"samples\":"<<s.intervals;
            timingJson(out,s.last.timing); writeAgeJson(out,s.last); out<<'}';
        } else if (op=="SAMPLES") {
            const int64_t after=read<int64_t>(in); end(in);
            if (after<0) throw std::runtime_error("after_tick must be nonnegative");
            std::array<Sample,32> rows;
            size_t count=0;
            int64_t dropped=0;
            {
                std::lock_guard<std::mutex> lock(snapshots);
                auto last=published.last.tick;
                auto oldest=std::max<int64_t>(1,last-static_cast<int64_t>(historySize)+1);
                if (after<last) {
                    auto next=std::max(oldest,after+1);
                    dropped=next-after-1;
                    while (next<=last && count<rows.size()) {
                        rows[count++]=history[static_cast<size_t>(next++)%historySize];
                    }
                }
            }
            out<<"{\"samples\":[";
            for (size_t i=0;i<count;++i) { if(i) out<<','; sampleJson(out,rows[i]); }
            out<<"],\"dropped\":"<<dropped<<'}';
        } else throw std::runtime_error("unknown observer request");
        return out.str();
    }
    void observe() {
        while (auto packet=receive(observeFd)) {
            std::string result;
            try {
                std::istringstream in(*packet); result=inspect(in);
            } catch(const std::exception& e) { result="{\"ok\":false,\"error\":"+jsonString(e.what())+"}"; }
            if (!reply(observeFd,result)) break;
        }
    }
public:
    Service(int cmd,int target,int observer):commandFd(cmd),targetFd(target),observeFd(observer) {
        if (!device) throw std::runtime_error("cannot allocate device handle");
        check(a32_set_motion_timeout(device.get(),4));
    }
    void run() {
        std::thread control(&Service::controlLoop,this),input(&Service::inputs,this),observer(&Service::observe,this);
        while (!done) {
            auto packet=receive(commandFd);
            if (!packet) break;
            std::string error;
            try { std::istringstream in(*packet); handleCommand(in); }
            catch(const std::exception& e) { error=e.what(); }
            std::ostringstream out;
            out<<"{\"ok\":"<<(error.empty()?"true":"false")<<",\"epoch\":"<<epoch.load()
               <<",\"error\":"<<jsonString(error)<<'}';
            if (!reply(commandFd,out.str())) break;
        }
        done=true;
        ::shutdown(targetFd,SHUT_RDWR);
        ::shutdown(observeFd,SHUT_RDWR);
        control.join(); input.join(); observer.join();
        std::lock_guard<std::mutex> lock(lifecycle);
        if (armed) revoke();
    }
};
} // namespace

int main(int argc,char** argv) {
    try {
        if (argc!=4) throw std::runtime_error("usage: a32_tracker <command-fd> <target-fd> <observe-fd>");
        Service service(std::stoi(argv[1]),std::stoi(argv[2]),std::stoi(argv[3]));
        service.run();
        return 0;
    } catch(const std::exception& e) { std::cerr<<"a32_tracker: "<<e.what()<<'\n'; return 1; }
}
