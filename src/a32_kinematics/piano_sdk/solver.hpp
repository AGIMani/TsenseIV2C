#pragma once
#include "model.hpp"
namespace tsensei {
class Solver {
public:
    explicit Solver(const Model& model);
    Joints solve(const Points& points);
    void reset();
private:
    const Model& model_;
    double width_;
    Eigen::Matrix3d neutral_frame_;
    bool has_previous_ = false;
    Joints previous_init_, previous_q_;
    Eigen::Matrix<double,21,21> previous_weights_;
};
}
