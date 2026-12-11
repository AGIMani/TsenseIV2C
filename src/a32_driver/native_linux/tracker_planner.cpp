#include "tracker_planner.hpp"
#include "tracker_planner_clearance.hpp"

#include "a3/Stroke.h"
#include <mujoco/mujoco.h>
#include <ruckig/ruckig.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace tracker {
namespace {
constexpr int fingers = 5;
constexpr int dofs = 4;
constexpr unsigned all_fingers = (1U << fingers) - 1;
constexpr double limit_epsilon = 1e-7;
constexpr double max_velocity = 20., max_acceleration = 400., max_jerk = 2400.;
constexpr double rad_to_deg = 57.2957795130823208768;
constexpr const char* finger_names[] = {"thumb", "index", "mid", "ring", "pinky"};
constexpr const char* suffixes[] = {
    "thumb_rota_block_joint", "thumb_rotaback_joint2", "thumb_MCP_joint", "thumb_PIP_joint",
    "index_MCP_joint", "index_swing_joint", "index_PIP_joint", "index_DIP_joint",
    "mid_MCP_joint", "mid_swing_joint", "mid_PIP_joint", "mid_DIP_joint",
    "ring_MCP_joint", "ring_swing_joint", "ring_PIP_joint", "ring_DIP_joint",
    "pinky_MCP_joint", "pinky_swing_joint", "pinky_PIP_joint", "pinky_DIP_joint",
};

struct Motion {
    Pose q{}, v{}, a{};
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

struct Holds {
    unsigned mask = 0;
    std::array<Pose, fingers> target{}, context{};
    void release(const Pose& requested, const Pose& sent) {
        for (int f = 0; f < fingers; ++f) {
            if (!(mask & (1U << f))) continue;
            for (int j = 0; j < 20; ++j) {
                bool moved = j / dofs == f ? std::abs(requested[j] - target[f][j]) > .005
                                           : std::abs(sent[j] - context[f][j]) > 1e-7;
                if (moved) {
                    mask &= ~(1U << f);
                    break;
                }
            }
        }
    }
};
}  // namespace

struct Planner::Impl {
    std::array<JointConfig, 20> config;
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
    std::array<int, 20> qadr{};
    std::vector<unsigned> geom_fingers;
    std::unique_ptr<Clearance> clearance;
    Pose last_sample{};
    unsigned last_blockers = 0;
    bool have_sample = false;
    std::array<Finger, fingers> planners;
    Motion sent, candidate;
    Pose requested{}, raw{};
    Holds holds, pending_holds;
    uint32_t joint_holds = 0, pending_joint_holds = 0;
    bool seeded = false, pending = false, pending_direct = false, pending_guard = false;
    double pending_dt = 0.;

    Impl(const std::array<JointConfig, 20>& joints, const std::string& mjcf): config(joints) {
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
        char error[1024]{};
        model.reset(mj_loadXML(mjcf.c_str(), nullptr, error, sizeof(error)));
        if (!model) throw std::runtime_error("A3.2 MJCF: " + std::string(error));
        if (model->nq != 20 || model->njnt != 20) throw std::invalid_argument("A3.2 MJCF joint count mismatch");
        for (int j = 0; j < 20; ++j) {
            const int id = mj_name2id(model.get(), mjOBJ_JOINT, joints[j].name.c_str());
            if (id < 0 || model->jnt_type[id] != mjJNT_HINGE) throw std::invalid_argument("A3.2 MJCF joint mismatch");
            qadr[j] = model->jnt_qposadr[id];
        }
        geom_fingers.resize(model->ngeom);
        for (int g = 0; g < model->ngeom; ++g) {
            const char* name = mj_id2name(model.get(), mjOBJ_GEOM, g);
            if (!name) continue;
            for (int f = 0; f < fingers; ++f)
                if (std::string(name).find(prefix + finger_names[f] + "_") != std::string::npos)
                    geom_fingers[g] |= 1U << f;
        }
        clearance = std::make_unique<Clearance>(*model);
        data.reset(mj_makeData(model.get()));
        if (!data) throw std::runtime_error("A3.2 collision data allocation failed");
    }
    void check(const Pose& q) const {
        for (int j = 0; j < 20; ++j)
            if (!std::isfinite(q[j]) || q[j] < config[j].lower - 1e-10 || q[j] > config[j].upper + 1e-10)
                throw std::invalid_argument("A3.2 joint outside limits: " + config[j].name);
    }
    unsigned contacts(const Pose& pose, bool seed = false) {
        if (!seed && have_sample && pose == last_sample) return last_blockers;
        for (int j = 0; j < 20; ++j) data->qpos[qadr[j]] = pose[j];
        mj_kinematics(model.get(), data.get());
        mj_collision(model.get(), data.get());
        unsigned found = 0;
        for (int i = 0; i < data->ncon; ++i) {
            const auto& c = data->contact[i];
            if (!std::isfinite(c.dist)) throw std::runtime_error("nonfinite A3.2 collision distance");
            if (seed || c.dist < -1e-12) {
                // Unknown (palm/palm) contacts conservatively hold the hand.
                unsigned affected = geom_fingers.at(c.geom[0]) | geom_fingers.at(c.geom[1]);
                found |= affected ? affected : all_fingers;
            }
        }
        found |= clearance->blockers(*model, *data, geom_fingers);
        last_sample = pose;
        last_blockers = found;
        have_sample = !seed || !found;
        return found;
    }
    unsigned path_contacts(const Pose& to) {
        double delta = 0.;
        for (int j = 0; j < 20; ++j) delta = std::max(delta, std::abs(to[j] - sent.q[j]));
        const int count = std::clamp(static_cast<int>(std::ceil(delta / .025)), 1, 128);
        for (int step = 1; step <= count; ++step) {
            Pose sample = to;
            if (step != count)
                for (int j = 0; j < 20; ++j)
                    sample[j] = sent.q[j] + (to[j] - sent.q[j]) * (double(step) / count);
            if (auto hit = contacts(sample)) return hit;
        }
        return 0;
    }

    unsigned choose_holds(unsigned hits, const Pose& pose) {
        auto available = hits & ~pending_holds.mask;
        if (!available) return all_fingers & ~pending_holds.mask;
        if (!(available & (available-1))) return available;
        std::array<std::pair<double,int>, fingers> ranked{};
        for (int f = 0; f < fingers; ++f) {
            double travel = 0.;
            for (int j = f*dofs; j < (f+1)*dofs; ++j) travel += std::pow(pose[j] - sent.q[j], 2);
            ranked[f] = {travel, f};
        }
        std::sort(ranked.begin(), ranked.end(), [](auto a, auto b) {
            if (a.first != b.first) return a.first < b.first;
            return std::string_view(finger_names[a.second]) < finger_names[b.second];
        });
        for (auto entry : ranked) {
            const int f = entry.second;
            if (!(available & (1U << f))) continue;
            Pose probe = pose;
            std::copy_n(sent.q.begin()+f*dofs, dofs, probe.begin()+f*dofs);
            if (!path_contacts(probe)) return 1U << f;
        }
        return available;
    }

    Pose advance(double dt, bool guard) {
        uint32_t reset_joints = 0;
        for (int attempt = 0; attempt < 27; ++attempt) {
            uint32_t violations = 0;
            for (int f = 0; f < fingers; ++f) {
                auto& group = planners[f];
                for (int k = 0; k < dofs; ++k) {
                    const int j = dofs*f + k;
                    const bool held = (pending_holds.mask & (1U << f)) || (pending_joint_holds & (1U << j));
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
            if (guard) {
                if (auto hit = path_contacts(candidate.q)) {
                    auto add = choose_holds(hit, candidate.q);
                    if (!add) throw std::runtime_error("cannot verify held A3.2 pose");
                    for (int f = 0; f < fingers; ++f) if (add & (1U << f)) {
                        pending_holds.target[f] = requested;
                        pending_holds.context[f] = sent.q;
                    }
                    pending_holds.mask |= add;
                    continue;
                }
            }
            for (int j = 0; j < 20; ++j)
                if (std::abs(candidate.q[j]-sent.q[j]) > max_velocity * dt + 2e-6)
                    throw std::runtime_error("A3.2 per-sample step exceeds velocity limit");
            return candidate.q;
        }
        throw std::runtime_error("A3.2 trajectory recovery did not converge");
    }
};

Planner::Planner(const std::array<JointConfig,20>& config, const std::string& mjcf):
    p(std::make_unique<Impl>(config, mjcf)) {}
Planner::~Planner() = default;

void Planner::seed(const Pose& q, bool guard) {
    p->check(q);
    if (guard && p->contacts(q, true)) throw std::invalid_argument("A3.2 seed pose violates collision clearance (0.5 mm)");
    p->sent = Motion{q, {}, {}};
    p->requested = q;
    p->raw = q;
    p->holds = {};
    p->joint_holds = 0;
    p->seeded = true;
    p->pending = false;
    for (auto& group : p->planners) group.reset();
}
void Planner::target(const Pose& q) {
    p->check(q);
    p->pending = false;
    p->holds.release(q, p->sent.q);
    p->joint_holds = 0;
    p->requested = q;
}
Pose Planner::step(double dt, bool direct, bool guard) {
    if (p->pending && dt == p->pending_dt && direct == p->pending_direct && guard == p->pending_guard)
        return p->candidate.q;
    p->pending = false;
    if (!p->seeded || !std::isfinite(dt) || dt <= 0.)
        throw std::invalid_argument("A3.2 invalid seed or sample period");
    p->pending_holds = p->holds;
    p->pending_joint_holds = p->joint_holds;
    if (direct) {
        if (guard) throw std::invalid_argument("A3.2 direct and guarded modes are exclusive");
        p->candidate = Motion{p->requested, {}, {}};
        p->raw = p->requested;
    } else {
        p->advance(std::min(.004, dt), guard);
    }
    p->pending_dt = dt;
    p->pending_direct = direct;
    p->pending_guard = guard;
    p->pending = true;
    return p->candidate.q;
}
void Planner::commit() {
    if (!p->pending) throw std::logic_error("A3.2 commit without a candidate");
    p->sent = p->candidate;
    p->holds = p->pending_holds;
    p->joint_holds = p->pending_joint_holds;
    p->pending = false;
}
void Planner::encode(const Pose& q, std::array<float,18>& self, std::array<float,2>& mit) const {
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
        const auto bounded = static_cast<float>(std::clamp(value, c.motor_lower, c.motor_upper));
        if (c.slot < 18) self[c.slot] = bounded;
        else mit[c.slot-18] = bounded;
    }
}
unsigned Planner::held_mask() const { return p->holds.mask; }
const Pose& Planner::raw_sample() const { return p->raw; }

}  // namespace tracker
