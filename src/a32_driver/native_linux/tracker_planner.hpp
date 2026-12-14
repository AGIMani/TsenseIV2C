#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace tracker {

using Pose = std::array<double, 20>;

// Ordered like a3::anglesDegToActuator. Slots 0..17 are self, 18..19 are MIT.
struct Motion {
    Pose q{}, v{}, a{};
    bool operator==(const Motion& b) const { return q==b.q && v==b.v && a==b.a; }
};

struct JointConfig {
    std::string name;
    double lower, upper, direction, offset, motor_lower, motor_upper;
    int slot;
};

class Planner {
public:
    explicit Planner(const std::array<JointConfig, 20>& joints);
    ~Planner();
    void seed(const Pose& pose);
    void target(const Pose& pose);
    // Offset counts successful writes on the current checked trajectory.
    std::size_t remaining() const;
    Motion forecast(std::size_t offset) const;
    void splice(const Motion& start, std::vector<Motion> path);
    Pose step(double dt, bool direct);
    // Call only after the entire native SDK frame was successfully written.
    void commit();
    void encode(const Pose& pose, std::array<float, 18>& self, std::array<float, 2>& mit,
                const Pose* gains = nullptr) const;
    const Pose& raw_sample() const;

private:
    struct Impl;
    std::unique_ptr<Impl> p;
};

}  // namespace tracker
