#include "tsensei_retarget.h"
#include "solver.hpp"
#include "numpy_math.hpp"
#include <cmath>
#include <cstdio>
#include <exception>
#include <memory>
#include <stdexcept>

using tsensei::Model;
using tsensei::Points;
using tsensei::Solver;

namespace {
struct Session {
    Model model;
    Solver solver;
    explicit Session(Model calibrated) : model(std::move(calibrated)), solver(model) {}
};

thread_local char error_message[512] = {};
int fail(int code, const char* message) noexcept {
    std::snprintf(error_message, sizeof(error_message), "%s", message);
    return code;
}

// MediaPipe's metric-world conversion uses an SVD of the centered wrist,
// index MCP and middle MCP, followed by the side-specific MANO rotation.
Points from_world(const Points& p, bool right) {
    namespace ref = tsensei::npref;
    using Vector = Eigen::Vector3d;
    using Matrix = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
    const auto norm = [](const Vector& v) { return std::sqrt(ref::dot(3, v.data(), v.data())); };
    for (int base = 1; base <= 17; base += 4) {
        for (int k = 0; k < 4; ++k) {
            const int a = k == 0 ? 0 : base + k - 1;
            if (norm(p.row(base + k) - p.row(a)) < 1.e-6)
                throw std::invalid_argument("collapsed landmark segment");
        }
    }
    const Vector across = p.row(5) - p.row(17);
    const Vector forward = p.row(9) - p.row(0);
    const double area_scale = norm(across) * norm(forward);
    if (area_scale < 1.e-10 || norm(across.cross(forward)) / area_scale < 0.05)
        throw std::invalid_argument("degenerate palm landmarks");

    const Points centered = p.rowwise() - p.row(0);
    Matrix triple;
    triple.row(0) = centered.row(0);
    triple.row(1) = centered.row(5);
    triple.row(2) = centered.row(9);
    const Vector x_vector = triple.row(0) - triple.row(2);
    for (int j = 0; j < 3; ++j) {
        const double mean = ((triple(0, j) + triple(1, j)) + triple(2, j)) / 3.0;
        triple.col(j).array() -= mean;
    }
    Vector normal;
    ref::wrist_svd_normal(triple.data(), normal.data());
    const Vector projection = x_vector.cwiseProduct(normal);
    Vector x = x_vector - ref::sum(projection.data(), 3) * normal;
    const double length = norm(x);
    if (!(length > 0.0) || !std::isfinite(length))
        throw std::invalid_argument("degenerate wrist frame");
    x /= length;
    Vector z = x.cross(normal);
    const Vector lateral = triple.row(1) - triple.row(2);
    const Vector chirality = z.cwiseProduct(lateral);
    if (ref::sum(chirality.data(), 3) < 0) {
        normal *= -1.0;
        z *= -1.0;
    }
    Matrix basis, mano;
    basis.col(0) = x;
    basis.col(1) = normal;
    basis.col(2) = z;
    mano << 0., 0., -1., right ? -1. : 1., 0., 0., 0., right ? 1. : -1., 0.;
    Points aligned, result;
    ref::gemm(false, false, 21, 3, 3, centered.data(), 3, basis.data(), 3, aligned.data(), 3);
    ref::gemm(false, false, 21, 3, 3, aligned.data(), 3, mano.data(), 3, result.data(), 3);
    return result;
}

} // namespace

struct tsr_handle {
    bool right;
    std::unique_ptr<Session> active;
};

int tsr_create_urdf(int side, const char* urdf, const char* path, tsr_handle** out) {
    error_message[0] = 0;
    if (!out) return fail(TSR_INVALID_ARGUMENT, "missing handle output");
    *out = nullptr;
    if (side != TSR_LEFT && side != TSR_RIGHT) return fail(TSR_INVALID_ARGUMENT, "invalid hand side");
    if (!path || !*path) return fail(TSR_INVALID_ARGUMENT, "missing calibration path");
    try {
        auto hand = std::make_unique<tsr_handle>();
        hand->right = side == TSR_RIGHT;
        hand->active = std::make_unique<Session>(Model(hand->right, urdf, path));
        *out = hand.release();
        return TSR_OK;
    } catch (const std::invalid_argument& ex) { return fail(TSR_CALIBRATION_ERROR, ex.what()); }
      catch (const std::exception& ex) { return fail(TSR_INTERNAL_ERROR, ex.what()); }
      catch (...) { return fail(TSR_INTERNAL_ERROR, "unexpected error"); }
}

int tsr_reload_calibration(tsr_handle* hand, const char* path) {
    error_message[0] = 0;
    if (!hand || !path || !*path) return fail(TSR_INVALID_ARGUMENT, "missing handle or calibration path");
    try {
        Model model = hand->active->model;
        model.bind_calibration(hand->right, path);
        auto fresh = std::make_unique<Session>(std::move(model));
        hand->active.swap(fresh);
        return TSR_OK;
    } catch (const std::invalid_argument& ex) { return fail(TSR_CALIBRATION_ERROR, ex.what()); }
      catch (const std::exception& ex) { return fail(TSR_INTERNAL_ERROR, ex.what()); }
      catch (...) { return fail(TSR_INTERNAL_ERROR, "unexpected error"); }
}

int tsr_set_pinch_enabled(tsr_handle* hand, int enabled) {
    error_message[0] = 0;
    if (!hand) return fail(TSR_INVALID_ARGUMENT, "missing solver handle");
    if (enabled != 0 && enabled != 1) return fail(TSR_INVALID_ARGUMENT, "pinch enabled must be 0 or 1");
    auto& session = *hand->active;
    if (session.model.profile.pinch_enabled != (enabled != 0)) {
        session.model.profile.pinch_enabled = enabled != 0;
        session.solver.reset();
    }
    return TSR_OK;
}

int tsr_reset(tsr_handle* hand) {
    error_message[0] = 0;
    if (!hand) return fail(TSR_INVALID_ARGUMENT, "missing solver handle");
    hand->active->solver.reset();
    return TSR_OK;
}

void tsr_destroy(tsr_handle* hand) { delete hand; }

int tsr_solve(tsr_handle* hand, int frame, const double* xyz, size_t xyz_count,
              double* angles, size_t angle_count) {
    error_message[0] = 0;
    if (!hand || !xyz || !angles) return fail(TSR_INVALID_ARGUMENT, "missing handle, points or output");
    if (xyz_count != TSR_XYZ_COUNT || angle_count < TSR_JOINT_COUNT)
        return fail(TSR_INVALID_ARGUMENT, "expected 63 input values and at least 20 output slots");
    if (frame != TSR_WRIST && frame != TSR_MEDIAPIPE_WORLD)
        return fail(TSR_INVALID_ARGUMENT, "unknown landmark frame");
    try {
        Points points = Eigen::Map<const Points>(xyz);
        if (!points.allFinite()) return fail(TSR_INVALID_ARGUMENT, "landmarks must be finite");
        if (frame == TSR_MEDIAPIPE_WORLD) points = from_world(points, hand->right);
        auto result = hand->active->solver.solve(points);
        Eigen::Map<tsensei::Joints> output(angles);
        output = result;
        return TSR_OK;
    } catch (const std::invalid_argument& ex) { return fail(TSR_INVALID_ARGUMENT, ex.what()); }
      catch (const std::runtime_error& ex) { return fail(TSR_SOLVE_FAILED, ex.what()); }
      catch (const std::exception& ex) { return fail(TSR_INTERNAL_ERROR, ex.what()); }
      catch (...) { return fail(TSR_INTERNAL_ERROR, "unexpected error"); }
}

const char* tsr_joint_name(const tsr_handle* hand, size_t index) {
    error_message[0] = 0;
    if (!hand || index >= TSR_JOINT_COUNT) {
        fail(TSR_INVALID_ARGUMENT, "invalid handle or joint index");
        return nullptr;
    }
    return hand->active->model.names[index].c_str();
}

const char* tsr_last_error(void) { return error_message; }
