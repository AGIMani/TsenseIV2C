#pragma once

#include "model.hpp"

namespace tsensei::detail {

using WeightMatrix = Eigen::Matrix<double, 21, 21>;
using BoneTerms = Eigen::Matrix<double, 45, 1>;
using BoneJacobian = Eigen::Matrix<double, 45, 20, Eigen::RowMajor>;

Eigen::Matrix3d palm_frame(const Points& points);
BoneTerms bone_terms(const Points& points, const Jacobian* point_jacobian = nullptr,
                     BoneJacobian* jacobian = nullptr);
WeightMatrix interaction_weights(const Points& canonical_points, double robot_width,
                                 const WeightMatrix* previous);

}  // namespace tsensei::detail
