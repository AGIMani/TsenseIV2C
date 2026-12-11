#pragma once

#include <array>
#include "urdf.hpp"
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace tsensei {

using Points = Eigen::Matrix<double, 21, 3, Eigen::RowMajor>;
using Joints = Eigen::Matrix<double, 20, 1>;
using Jacobian = Eigen::Matrix<double, 63, 20, Eigen::RowMajor>;

struct SolverProfile {
    bool pinch_enabled;
    double pinch_full_ratio, pinch_index_full_ratio, pinch_start_ratio;
    double pinch_weight, pinch_index_weight;
    double lambda_smooth, lambda_reg;
    int init_max_iters, topo_max_iters;
};

// One calibrated A3.2 with ID hand. Joint indices follow URDF document order.
class Model {
public:
    Model(bool right, const char* urdf_path, const char* calibration_path);
    void bind_calibration(bool right, const char* calibration_path);

    // Base-link coordinates in metres. Row 3 * landmark + axis of the optional
    // Jacobian differentiates that coordinate with respect to the 20 joint angles.
    Points fk(const Joints& q, Jacobian* jacobian = nullptr) const;

    Points neutral() const;  // Scalar URDF FK used to initialize the reference solver.

    SolverProfile profile;
    std::array<std::string, 20> names;
    Joints lower, upper, initial;
    std::array<double, 21> weights;

private:
    struct Joint {
        int parent_link;
        int q_index;
        Eigen::Matrix<double, 4, 4, Eigen::RowMajor> origin;
        Eigen::Vector3d axis;
        Eigen::Matrix3d skew, skew_squared;
    };
    struct Landmark {
        int link;
        Eigen::Vector3d local;
    };
    // Link 0 is the base. Joint i connects its parent to link i + 1.
    std::array<Joint, edge_count> tree_;
    std::array<std::string, edge_count + 1> link_names_;
    std::array<Landmark, 21> landmarks_;
};

}  // namespace tsensei
