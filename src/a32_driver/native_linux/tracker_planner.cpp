#include "tracker_planner.hpp"

#include "a3/Stroke.h"
#include <ruckig/ruckig.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>

namespace tracker {
namespace {
constexpr int fingers = 5;
constexpr int dofs = 4;
constexpr double limit_epsilon = 1e-7;
constexpr double max_velocity = 20., max_acceleration = 400., max_jerk = 2400.;
constexpr double rad_to_deg = 57.2957795130823208768;
constexpr const char* suffixes[] = {
    "thumb_rota_block_joint", "thumb_rotaback_joint2", "thumb_MCP_joint", "thumb_PIP_joint",
    "index_MCP_joint", "index_swing_joint", "index_PIP_joint", "index_DIP_joint",
    "mid_MCP_joint", "mid_swing_joint", "mid_PIP_joint", "mid_DIP_joint",
    "ring_MCP_joint", "ring_swing_joint", "ring_PIP_joint", "ring_DIP_joint",
    "pinky_MCP_joint", "pinky_swing_joint", "pinky_PIP_joint", "pinky_DIP_joint",
};

struct Finger {
    ruckig::Ruckig<dofs> solver{.002};
    ruckig::InputParameter<dofs> input;
    ruckig::OutputParameter<dofs> output;
    std::array<ruckig::Bound, dofs> extrema{};
    std::array<double, dofs> position{}, velocity{}, acceleration{};
    ruckig::InputParameter<dofs> previous;
    double previous_dt = -1.;

    Finger() {
        input.max_velocity.fill(max_velocity);
        input.max_acceleration.fill(max_acceleration);
        input.max_jerk.fill(max_jerk);
        input.synchronization = ruckig::Synchronization::Time;
    }
    void reset() {
        solver.reset();
        previous_dt = -1.;
    }
    void calculate(double dt) {
        input.duration_discretization = ruckig::DurationDiscretization::Continuous;
        if (dt == previous_dt && !(input != previous)) return;
        previous_dt = -1.;
        previous = input;
        solver.delta_time = dt;
        auto result = solver.update(input, output);
        if (result == ruckig::ErrorSynchronizationCalculation) {
            // Match the tracking backend's single discrete-duration retry.
            solver.reset();
            input.duration_discretization = ruckig::DurationDiscretization::Discrete;
            result = solver.update(input, output);
        }
        if (result != ruckig::Working && result != ruckig::Finished)
            throw std::runtime_error("A3.2 Ruckig failed: " + std::to_string(result));
        previous_dt = dt;
        output.trajectory.get_position_extrema(extrema);
        position = output.new_position;
        velocity = output.new_velocity;
        acceleration = output.new_acceleration;
        if (result == ruckig::Finished) {
            position = input.target_position;
            velocity.fill(0.);
            acceleration.fill(0.);
        }
    }
};

}  // namespace

struct Planner::Impl {
    std::array<JointConfig, 20> config;
    std::array<Finger, fingers> planners;
    Motion sent, candidate;
    std::vector<Motion> path;
    size_t cursor = 0;
    Pose requested{}, raw{};
    uint32_t joint_holds = 0, pending_joint_holds = 0;
    bool seeded = false, pending = false, pending_direct = false;
    double pending_dt = 0.;

    explicit Impl(const std::array<JointConfig, 20>& joints): config(joints) {
        const bool left = joints.front().name.rfind("left_hand_", 0) == 0;
        const std::string prefix = left ? "left_hand_" : "right_hand_";
        std::array<bool,20> mapped{};
        for (size_t j = 0; j < joints.size(); ++j) {
            const auto& c = joints[j];
            if (c.name != prefix + suffixes[j] || c.slot < 0 || c.slot >= 20 || mapped[c.slot] ||
                (c.direction != 1. && c.direction != -1.) || !std::isfinite(c.offset) ||
                !std::isfinite(c.upper) || !std::isfinite(c.lower) || c.lower >= c.upper ||
                !std::isfinite(c.motor_lower) || !std::isfinite(c.motor_upper) || c.motor_lower >= c.motor_upper)
                throw std::invalid_argument("invalid A3.2 joint configuration: " + c.name);
            mapped[c.slot] = true;
        }
    }
    void check(const Pose& q) const {
        for (int j = 0; j < 20; ++j)
            if (!std::isfinite(q[j]) || q[j] < config[j].lower - 1e-10 || q[j] > config[j].upper + 1e-10)
                throw std::invalid_argument("A3.2 joint outside limits: " + config[j].name);
    }
    void advance(double dt) {
        uint32_t reset_joints = 0;
        for (int attempt = 0; attempt < 27; ++attempt) {
            uint32_t violations = 0;
            for (int f = 0; f < fingers; ++f) {
                auto& group = planners[f];
                for (int k = 0; k < dofs; ++k) {
                    const int j = dofs*f + k;
                    const bool held = pending_joint_holds & (1U << j);
                    const bool reset = held || (reset_joints & (1U << j));
                    group.input.current_position[k] = sent.q[j];
                    group.input.current_velocity[k] = reset ? 0. : sent.v[j];
                    group.input.current_acceleration[k] = reset ? 0. : sent.a[j];
                    group.input.target_position[k] = held ? sent.q[j] : requested[j];
                }
                group.calculate(dt);
                for (int k = 0; k < dofs; ++k) {
                    const int j = dofs*f + k;
                    const auto& c = config[j];
                    const auto& ext = group.extrema[k];
                    const double q = group.position[k];
                    if (!std::isfinite(q) || !std::isfinite(ext.min) || !std::isfinite(ext.max) ||
                        !std::isfinite(group.velocity[k]) || !std::isfinite(group.acceleration[k]))
                        throw std::runtime_error("nonfinite A3.2 Ruckig output");
                    if (!attempt) raw[j] = q;
                    if (q < c.lower-limit_epsilon || q > c.upper+limit_epsilon ||
                        ext.min < c.lower-limit_epsilon || ext.max > c.upper+limit_epsilon)
                        violations |= 1U << j;
                    candidate.q[j] = std::clamp(q, c.lower, c.upper);
                    candidate.v[j] = group.velocity[k];
                    candidate.a[j] = group.acceleration[k];
                }
            }
            if (violations) {
                pending_joint_holds |= violations & reset_joints;
                reset_joints |= violations;
                continue;
            }
            for (int j = 0; j < 20; ++j)
                if (std::abs(candidate.q[j]-sent.q[j]) > max_velocity * dt + 2e-6)
                    throw std::runtime_error("A3.2 per-sample step exceeds velocity limit");
            return;
        }
        throw std::runtime_error("A3.2 trajectory recovery did not converge");
    }
};

Planner::Planner(const std::array<JointConfig,20>& config):
    p(std::make_unique<Impl>(config)) {}
Planner::~Planner() = default;

void Planner::seed(const Pose& q) {
    p->check(q);
    p->sent = Motion{q, {}, {}};
    p->path.clear();
    p->cursor = 0;
    p->requested = q;
    p->raw = q;
    p->joint_holds = 0;
    p->seeded = true;
    p->pending = false;
    for (auto& group : p->planners) group.reset();
}
size_t Planner::remaining() const { return p->path.size()-p->cursor; }

Motion Planner::forecast(size_t offset) const {
    if (!offset || !remaining()) return p->sent;
    return p->path.at(p->cursor + std::min(offset,remaining()) - 1);
}

void Planner::splice(const Motion& start, std::vector<Motion> path) {
    if (!p->seeded || p->pending || start!=p->sent)
        throw std::invalid_argument("A3.2 trajectory start mismatch");
    if (path.empty() || path.size()>256 ||
        path.back().v!=Pose{} || path.back().a!=Pose{})
        throw std::invalid_argument("invalid trajectory length or endpoint");
    // Check the kinematics of each 2 ms interval, including the splice.
    // Integrating the jerk bound gives bounds on the velocity and position
    // residuals relative to constant acceleration, even across phase changes.
    constexpr double dt=.002;
    Motion prev=start;
    for (const auto& next : path) {
        p->check(next.q);
        for (int j=0; j<20; ++j) {
            const double v=next.v[j], a=next.a[j];
            const double dv=v-prev.v[j]-prev.a[j]*dt;
            const double dq=next.q[j]-prev.q[j]-prev.v[j]*dt-.5*prev.a[j]*dt*dt;
            if (!std::isfinite(v) || !std::isfinite(a) ||
                std::abs(v)>max_velocity+1e-7 || std::abs(a)>max_acceleration+1e-6 ||
                std::abs(a-prev.a[j])>max_jerk*dt+1e-5 ||
                std::abs(dv)>.5*max_jerk*dt*dt+1e-8 ||
                std::abs(dq)>max_jerk*dt*dt*dt/6.+1e-10 ||
                std::abs(next.q[j]-prev.q[j])>max_velocity*dt+1e-8)
                throw std::invalid_argument("A3.2 trajectory exceeds motion limits");
        }
        prev=next;
    }
    p->path=std::move(path);
    p->cursor=0;
    p->requested=p->path.back().q;
}

void Planner::target(const Pose& q) {
    if (!p->path.empty()) throw std::logic_error("cannot mix trajectory modes");
    p->check(q);
    p->pending = false;
    p->joint_holds = 0;
    p->requested = q;
}
Pose Planner::step(double dt, bool direct) {
    if (p->pending && dt == p->pending_dt && direct == p->pending_direct)
        return p->candidate.q;
    p->pending = false;
    if (!p->seeded || !std::isfinite(dt) || dt <= 0.)
        throw std::invalid_argument("A3.2 invalid seed or sample period");
    p->pending_joint_holds = p->joint_holds;
    if (!p->path.empty()) {
        if (direct) throw std::logic_error("direct mode cannot run a trajectory");
        p->candidate = remaining() ? p->path[p->cursor] : p->sent;
        p->raw = p->candidate.q;
    } else if (direct) {
        p->candidate = Motion{p->requested, {}, {}};
        p->raw = p->requested;
    } else {
        p->advance(std::min(.004, dt));
    }
    p->pending_dt = dt;
    p->pending_direct = direct;
    p->pending = true;
    return p->candidate.q;
}
void Planner::commit() {
    if (!p->pending) throw std::logic_error("A3.2 commit without a candidate");
    p->sent = p->candidate;
    if (remaining()) ++p->cursor;
    p->joint_holds = p->pending_joint_holds;
    p->pending = false;
}
void Planner::encode(const Pose& q, std::array<float,18>& self, std::array<float,2>& mit,
                     const Pose* gains) const {
    p->check(q);
    std::array<float,20> angles{}, actuators{};
    for (int j = 0; j < 20; ++j) angles[j] = static_cast<float>(q[j]*rad_to_deg);
    if (!a3::anglesDegToActuator(angles.data(), actuators.data()))
        throw std::invalid_argument("A3.2 calibrated stroke conversion failed");
    for (int j = 0; j < 20; ++j) {
        const auto& c = p->config[j];
        const double value = c.offset + c.direction * actuators[j];
        if (!std::isfinite(value) || value < c.motor_lower-2e-6 || value > c.motor_upper+2e-6)
            throw std::invalid_argument("A3.2 actuator outside calibrated bounds: " + c.name);
        // Scale only the SDK slot in mm or degrees, never q or the Ruckig state.
        const double scaled = gains ? value * (*gains)[j] : value;
        const auto bounded = static_cast<float>(std::clamp(scaled, c.motor_lower, c.motor_upper));
        if (c.slot < 18) self[c.slot] = bounded;
        else mit[c.slot-18] = bounded;
    }
}
const Pose& Planner::raw_sample() const { return p->raw; }

}  // namespace tracker
