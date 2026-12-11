#include "model.hpp"
#include "calibration.hpp"
#include "reference_math.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tsensei {
namespace {

constexpr SolverProfile kProfile{true, 0.15, 0.15, 0.5, 65, 65, 0.1, 0.1, 2, 3};

using reference_math::matmul;
using Vector = Eigen::Vector3d;
using Matrix3 = reference_math::RowMatrix<3, 3>;
using Matrix4 = reference_math::RowMatrix<4, 4>;

// NumPy's float64 sin and cos are separate libm ufuncs. GCC may fuse adjacent
// calls into sincos(), whose results differ by one ULP for some arguments.
using TrigFunction = double (*)(double);
const volatile TrigFunction separate_sin = std::sin;
const volatile TrigFunction separate_cos = std::cos;

Eigen::Map<const Vector> vector3(const std::array<double, 3>& xyz) {
    return Eigen::Map<const Vector>(xyz.data());
}

}  // namespace

Model::Model(bool right, const char* urdf_path, const char* calibration_path) : profile(kProfile) {
    const auto joints = load_piano_urdf(urdf_path, right);
    link_names_[0] = "base_link";
    for (size_t i = 0; i < tree_.size(); ++i) {
        const auto& data = joints[i];
        auto& joint = tree_[i];
        joint.parent_link = data.parent;
        joint.q_index = data.q_index;
        joint.origin.setIdentity();
        const auto& rpy = data.rpy;
        // URDF extrinsic roll-pitch-yaw, applied in the parent link frame.
        const double cr = separate_cos(rpy[0]), sr = separate_sin(rpy[0]);
        const double cp = separate_cos(rpy[1]), sp = separate_sin(rpy[1]);
        const double cy = separate_cos(rpy[2]), sy = separate_sin(rpy[2]);
        Matrix3 rx, ry, rz;
        rx << 1, 0, 0, 0, cr, -sr, 0, sr, cr;
        ry << cp, 0, sp, 0, 1, 0, -sp, 0, cp;
        rz << cy, -sy, 0, sy, cy, 0, 0, 0, 1;
        joint.origin.topLeftCorner<3, 3>() = matmul(matmul(rz, ry), rx);
        joint.origin.topRightCorner<3, 1>() = vector3(data.xyz);
        link_names_[i + 1] = data.child_link;
        if (data.q_index < 0) {
            joint.axis.setZero();
            joint.skew.setZero();
            joint.skew_squared.setZero();
            continue;
        }
        joint.axis = vector3(data.axis).normalized();
        const auto& a = joint.axis;
        joint.skew << 0.0, -a.z(), a.y(), a.z(), 0.0, -a.x(), -a.y(), a.x(), 0.0;
        joint.skew_squared = joint.skew * joint.skew;
        names[data.q_index] = data.name;
        lower[data.q_index] = data.lower;
        upper[data.q_index] = data.upper;
        initial[data.q_index] = std::clamp(0.0, data.lower, data.upper);
    }
    bind_calibration(right, calibration_path);
}

void Model::bind_calibration(bool right, const char* calibration_path) {
    const auto markers = load_calibration(calibration_path, right);
    for (size_t i = 0; i < landmarks_.size(); ++i) {
        const auto& marker = markers[i];
        const auto found = std::find(link_names_.begin(), link_names_.end(), marker.link);
        if (found == link_names_.end())
            throw std::invalid_argument("calibration: unknown piano link " + marker.link);
        landmarks_[i] = {static_cast<int>(found - link_names_.begin()), marker.local};
        weights[i] = marker.weight;
    }
}

Points Model::fk(const Joints& q, Jacobian* jacobian) const {
    std::array<Matrix4, edge_count + 1> poses;
    std::array<Vector, 20> axes, origins;
    poses[0].setIdentity();
    for (size_t i = 0; i < tree_.size(); ++i) {
        const Joint& joint = tree_[i];
        const auto& parent = poses[joint.parent_link];
        if (joint.q_index < 0) {
            poses[i + 1] = matmul(parent, joint.origin);
            continue;
        }
        const double angle = q[joint.q_index];
        Matrix4 motion = Matrix4::Identity();
        motion.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() + separate_sin(angle) * joint.skew
                        + (1.0 - separate_cos(angle)) * joint.skew_squared;
        // Match the grouping of the reference analytical backend.
        poses[i + 1] = matmul(parent, matmul(joint.origin, motion));
        if (jacobian) {
            const Matrix4 zero = matmul(parent, joint.origin);
            axes[joint.q_index] = zero.topLeftCorner<3, 3>() * joint.axis;
            origins[joint.q_index] = zero.topRightCorner<3, 1>();
        }
    }
    Points points;
    if (jacobian) {
        jacobian->setZero();
    }
    for (int i = 0; i < points.rows(); ++i) {
        const auto& mark = landmarks_[i];
        const Matrix4& t = poses[mark.link];
        Vector p;
        for (int j = 0; j < 3; ++j) {
            p[j] = reference_math::einsum3(t(j, 0), t(j, 1), t(j, 2), mark.local) + t(j, 3);
        }
        points.row(i) = p.transpose();
        if (jacobian) {
            for (int link = mark.link; link != 0; link = tree_[link - 1].parent_link) {
                const int j = tree_[link - 1].q_index;
                if (j < 0) continue;
                jacobian->block<3, 1>(3 * i, j) = axes[j].cross(p - origins[j]);
            }
        }
    }
    return points;
}

Points Model::neutral() const {
    // All 20 customer joints initialize at zero. The scalar reference FK applies
    // an identity joint motion and multiplies the resulting homogeneous matrices.
    std::array<Matrix4, edge_count + 1> poses;
    poses[0].setIdentity();
    for (size_t i = 0; i < tree_.size(); ++i) {
        const Joint& joint = tree_[i];
        poses[i + 1] = matmul(poses[joint.parent_link], joint.origin);
    }
    Points points;
    for (int i = 0; i < points.rows(); ++i) {
        const Landmark& mark = landmarks_[i];
        const Matrix4& t = poses[mark.link];
        // The scalar URDF backend uses matvec on homogeneous coordinates.
        const Eigen::Vector4d local(mark.local.x(), mark.local.y(), mark.local.z(), 1.0);
        Eigen::Vector4d result;
        npref::gemv(false, 4, 4, t.data(), 4, local.data(), 1, result.data(), 1);
        points.row(i) = result.head<3>().transpose();
    }
    return points;
}

}  // namespace tsensei
