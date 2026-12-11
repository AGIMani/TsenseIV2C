#pragma once

#include <mujoco/mujoco.h>
#include <array>
#include <utility>
#include <vector>

namespace tracker {

// Use Mink's eligible geom pairs and the same full-shape separation
// certificates as conservative_clearance in the target solver.
class Clearance {
public:
    explicit Clearance(const mjModel& model);
    unsigned blockers(const mjModel& model, mjData& data, const std::vector<unsigned>& finger_masks);
private:
    using Vec = std::array<double, 3>;
    struct Shape {
        bool bounded = false;
        double radius = 0.;
        Vec center{}, extent{}, world_center{}, world_extent{};
        std::vector<Vec> vertices, normals;
    };
    std::vector<Shape> shapes;
    std::vector<std::pair<int,int>> pairs;
    bool far(int a, int b, const mjData& data) const;
    double witness_gap(int a, int b, const mjData& data, const double fromto[6]) const;
    double support_gap(int a, int b, const mjData& data, const Vec& unit) const;
};

}  // namespace tracker
