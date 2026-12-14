#include "solver.hpp"
#include <ruckig/ruckig.hpp>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <stdexcept>

namespace a32m {
namespace {
constexpr double velocity=20., acceleration=400., jerk=2400.;
// At rest a symmetric jerk-limited S curve switches from +J to -J
// after h seconds and reaches rest after 4h at distance 2 J h^3.
constexpr int horizon=16;
constexpr double h=horizon*period, restReach=2*jerk*h*h*h;
static_assert(jerk*h<acceleration && jerk*h*h<velocity);

bool expired(int64_t deadline) {
    using namespace std::chrono;
    return deadline>=0 && duration_cast<nanoseconds>(
        steady_clock::now().time_since_epoch()).count()>=deadline;
}

template<size_t N>
int calculate(ruckig::InputParameter<N>& input,ruckig::Trajectory<N>& trajectory) {
    input.max_velocity.fill(velocity);
    input.max_acceleration.fill(acceleration);
    input.max_jerk.fill(jerk);
    input.duration_discretization=ruckig::DurationDiscretization::Discrete;
    ruckig::Ruckig<N> otg(period);
    const auto status=otg.calculate(input,trajectory);
    if (status!=ruckig::Working && status!=ruckig::Finished) return 0;
    const auto ticks=std::lround(trajectory.get_duration()/period);
    return ticks>=1 && ticks<=256 ? static_cast<int>(ticks) : 0;
}

bool consistent(const Motion& prev,const Motion& next) {
    constexpr double dt=period;
    for (int j=0;j<axes;++j) {
        const double dv=next.v[j]-prev.v[j]-prev.a[j]*dt;
        const double dq=next.q[j]-prev.q[j]-prev.v[j]*dt-.5*prev.a[j]*dt*dt;
        if (!std::isfinite(next.q[j]) || !std::isfinite(next.v[j]) || !std::isfinite(next.a[j]) ||
            std::abs(next.v[j])>velocity+1e-8 || std::abs(next.a[j])>acceleration+1e-7 ||
            std::abs(next.a[j]-prev.a[j])>jerk*dt+1e-6 ||
            std::abs(dv)>jerk*dt*dt/2+1e-9 || std::abs(dq)>jerk*dt*dt*dt/6+1e-11) return false;
    }
    return true;
}
}

// A common clock from rest guarantees the same line as the swept proof.
Path fromRest(const Pose& start,const Pose& end) {
    double length=0;
    Pose delta;
    for (int j=0;j<axes;++j) {
        delta[j]=end[j]-start[j];
        length=std::max(length,std::abs(delta[j]));
    }
    if (length<=1e-10) return {Motion{end,{},{}}};
    ruckig::InputParameter<1> input;
    input.current_position[0]=0.;
    input.target_position[0]=length;
    ruckig::Trajectory<1> trajectory;
    const int count=calculate(input,trajectory);
    if (!count) throw std::runtime_error("Ruckig rest trajectory failed");
    Path path(count);
    for (int i=1;i<count;++i) {
        std::array<double,1> q{},v{},a{};
        trajectory.at_time(i*period,q,v,a);
        auto& out=path[i-1];
        for (int j=0;j<axes;++j) {
            out.q[j]=start[j]+delta[j]*(q[0]/length);
            out.v[j]=delta[j]*(v[0]/length);
            out.a[j]=delta[j]*(a[0]/length);
        }
    }
    path.back().q=end;
    return path;
}

namespace {
using Curve=ruckig::Trajectory<axes>;

// The continuation is self-contained. Without another verified splice the
// writer follows this tail to zero velocity and acceleration, then holds.
bool appendBrake(Path& path,const Pose& lo,const Pose& hi) {
    const Motion start=path.back();
    if (start.v==Pose{} && start.a==Pose{}) return true;
    // Ruckig velocity mode constrains acceleration and jerk. Also check the
    // velocity extremum between samples as the initial acceleration unwinds.
    for (int j=0;j<axes;++j) {
        const double peak=start.v[j]+start.a[j]*std::abs(start.a[j])/(2*jerk);
        if (std::abs(peak)>velocity+1e-8) return false;
    }
    ruckig::InputParameter<axes> input;
    input.current_position=start.q;
    input.current_velocity=start.v;
    input.current_acceleration=start.a;
    input.target_position=start.q;
    input.control_interface=ruckig::ControlInterface::Velocity;
    input.synchronization=ruckig::Synchronization::None;
    input.max_velocity.fill(velocity);
    input.max_acceleration.fill(acceleration);
    input.max_jerk.fill(jerk);
    Curve stop;
    ruckig::Ruckig<axes> otg(period);
    const auto status=otg.calculate(input,stop);
    if (status!=ruckig::Working && status!=ruckig::Finished) return false;
    const double duration=stop.get_duration();
    if (!std::isfinite(duration) || duration<=0 || duration>(256-path.size())*period) return false;
    std::array<ruckig::Bound,axes> bounds;
    stop.get_position_extrema(bounds);
    for (int j=0;j<axes;++j)
        if (bounds[j].min<lo[j]-1e-10 || bounds[j].max>hi[j]+1e-10) return false;
    const int count=static_cast<int>(std::ceil(duration/period));
    if (path.size()+count>256) return false;
    for (int i=1;i<=count;++i) {
        Motion state;
        stop.at_time(std::min(i*period,duration),state.q,state.v,state.a);
        if (i==count) { state.v={}; state.a={}; }
        path.push_back(state);
    }
    return true;
}
}

std::optional<Path> Solver::moving(const Motion& anchor,const Pose& goal,int64_t deadline) {
    ruckig::InputParameter<axes> input;
    input.current_position=anchor.q;
    input.current_velocity=anchor.v;
    input.current_acceleration=anchor.a;
    input.target_position=goal;
    Curve trajectory;
    const int count=calculate(input,trajectory);
    if (!count) return std::nullopt;
    std::array<ruckig::Bound,axes> extrema;
    trajectory.get_position_extrema(extrema);
    for (int j=0;j<axes;++j)
        if (extrema[j].min<lo[j]-1e-10 || extrema[j].max>hi[j]+1e-10) return std::nullopt;

    // Shorten the tracking prefix if its stopping path is unsafe. Never
    // publish even one sample until the entire stop is certified.
    for (int prefix=std::min(horizon,count);prefix>0;prefix/=2) {
        if (expired(deadline)) break;
        Path path(prefix);
        for (int i=1;i<=prefix;++i) {
            auto& out=path[i-1];
            if (i==count) out.q=goal;
            else trajectory.at_time(i*period,out.q,out.v,out.a);
        }
        bool valid=appendBrake(path,lo,hi);
        const Motion* prev=&anchor;
        for (const auto& state:path) {
            if (!valid || expired(deadline) || !consistent(*prev,state)) { valid=false; break; }
            for (int j=0;j<axes;++j)
                if (state.q[j]<lo[j] || state.q[j]>hi[j]) valid=false;
            if (!valid) break;
            const auto& bad=blockers(prev->q,state.q);
            if (!bad.empty()) {
                blocked.insert(bad.begin(),bad.end());
                valid=false;
                break;
            }
            prev=&state;
        }
        if (valid) {
            stats.prefix=prefix;
            stats.brake=static_cast<int>(path.size())-prefix;
            stats.truncated|=prefix<count;
            return path;
        }
        ++stats.retries;
    }
    return std::nullopt;
}

Path Solver::plan(const Motion& anchor,const Pose& stop,const Pose& target,
                  const Pose& lower,const Pose& upper,int64_t deadline) {
    // A missed reservation must not queue this obsolete target at the end.
    // Return a hold at the existing stop for diagnostics only.
    auto keep=[&](int reason) -> Path {
        stats.trajectory=reason;
        stats.prefix=stats.brake=0;
        const auto& distances=evaluate(stop).distances;
        stats.closest=static_cast<int>(std::min_element(distances.begin(),distances.end())-distances.begin());
        stats.final=distances[stats.closest];
        if (!(stats.final>=margin)) throw std::invalid_argument("unsafe reserved stop");
        if (reason==3 && !stats.checks) stats.raw=stats.final;
        return {};
    };
    const bool rest=deadline<0;
    if (rest && (anchor.q!=stop || anchor.v!=Pose{} || anchor.a!=Pose{}))
        throw std::invalid_argument("invalid stationary forecast");

    // Limit the collision sweep to a local joint-space waypoint.
    // Moving anchors need room for their existing momentum. Scale the delta
    // uniformly so this lookahead never changes relative finger directions.
    double length=0.,reach=restReach;
    Pose waypoint;
    for (int j=0;j<axes;++j) {
        if (lower[j]>upper[j] || stop[j]<lower[j] || stop[j]>upper[j])
            throw std::invalid_argument("invalid reserved stop limits");
        waypoint[j]=std::clamp(target[j],lower[j],upper[j]);
        length=std::max(length,std::abs(waypoint[j]-anchor.q[j]));
        reach=std::max(reach,restReach+4*h*std::abs(anchor.v[j])+8*h*h*std::abs(anchor.a[j]));
    }
    if (expired(deadline)) {
        reset();
        return keep(3);
    }
    if (length>reach) for (int j=0;j<axes;++j)
        waypoint[j]=anchor.q[j]+(waypoint[j]-anchor.q[j])*(reach/length);
    const auto goal=project(anchor.q,waypoint,lower,upper,rest);
    stats.truncated=length>reach;
    if (rest) {
        auto path=fromRest(anchor.q,goal);
        stats.prefix=std::min(horizon,static_cast<int>(path.size()));
        stats.brake=static_cast<int>(path.size())-stats.prefix;
        return path;
    }
    auto path=moving(anchor,goal,deadline);
    if (expired(deadline)) return keep(3);
    if (!path) return keep(2);
    stats.trajectory=1;
    const auto& final=evaluate(path->back().q).distances;
    stats.closest=static_cast<int>(std::min_element(final.begin(),final.end())-final.begin());
    stats.final=final[stats.closest];
    return std::move(*path);
}
} // namespace a32m
