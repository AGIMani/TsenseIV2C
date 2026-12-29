#pragma once

#include <mujoco/mujoco.h>
#include <array>
#include <utility>
#include <vector>

namespace a32m {

// A3.2 inter-finger clearance in metres (0.01 mm).
constexpr double margin = 1e-5;

// Use Mink's eligible geom pairs and the same full-shape separation
// certificates as conservative_clearance in the target solver.
class Clearance {
public:
    explicit Clearance(const mjModel& model);
    void update(const mjModel& model, const mjData& data);
    using Vec = std::array<double, 3>;
    struct Shape {
        bool bounded = false;
        double radius = 0.;
        Vec center{}, extent{}, world_center{}, world_extent{};
        std::vector<Vec> vertices, normals;
    };
    std::vector<Shape> shapes;
    std::vector<std::pair<int,int>> pairs;
    double lower(int a, int b, const mjData& data) const;
    double witness_gap(int pair, const mjData& data, const double fromto[6]);
private:
    std::vector<std::pair<int,Vec>> hints;
    double support_gap(int a, int b, const mjData& data, const Vec& unit) const;
};

}  // namespace a32m
