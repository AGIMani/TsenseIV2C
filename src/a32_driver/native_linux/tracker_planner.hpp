#pragma once

#include <array>
#include <memory>
#include <string>

namespace tracker {

using Pose = std::array<double, 20>;

// Ordered like a3::anglesDegToActuator. Slots 0..17 are self, 18..19 are MIT.
struct JointConfig {
    std::string name;
    double lower, upper, direction, offset, motor_lower, motor_upper;
    int slot;
};

class Planner {
public:
    Planner(const std::array<JointConfig, 20>& joints, const std::string& mjcf);
    ~Planner();
    void seed(const Pose& pose, bool guard);
    void target(const Pose& pose);
    Pose step(double dt, bool direct, bool guard);
    // Call only after the entire native SDK frame was successfully written.
    void commit();
    void encode(const Pose& pose, std::array<float, 18>& self, std::array<float, 2>& mit) const;
    unsigned held_mask() const;
    const Pose& raw_sample() const;

private:
    struct Impl;
    std::unique_ptr<Impl> p;
};

}  // namespace tracker
