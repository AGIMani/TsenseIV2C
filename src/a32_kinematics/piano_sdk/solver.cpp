#include "solver.hpp"
#include "solver_detail.hpp"
#include "numpy_math.hpp"

#include <api.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace tsensei {
namespace {

using detail::BoneJacobian;
using detail::BoneTerms;
using detail::WeightMatrix;
using RowWeights = Eigen::Matrix<double,21,21,Eigen::RowMajor>;
using AxisJacobian = Eigen::Matrix<double,21,20,Eigen::RowMajor>;
using TransposedPoints = Eigen::Matrix<double,3,21,Eigen::RowMajor>;
using DenseJacobian = Eigen::Matrix<double, Eigen::Dynamic, 20, Eigen::RowMajor>;

constexpr std::array<int, 5> tip_ids{4, 8, 12, 16, 20};
constexpr double tolerance = 1.e-5;

struct FrameTargets {
    BoneTerms bones;
    RowWeights weights;
    Eigen::Matrix<double, 21, 1> row_sums;
    Points source_laplacian;
    Points canonical;
    Eigen::Vector4d contact_gains;
    Eigen::Matrix<double, 5, 1> tip_gains;
};

Points centered(const Points& points) {
    return points.rowwise() - points.row(0);
}

double width_between_mcps(const Points& p) {
    const Eigen::Vector3d v = p.row(5) - p.row(17);
    return std::sqrt(npref::dot(3, v.data(), v.data()));
}

double row_squared_length(const Eigen::RowVector3d& row) {
    return (row.x()*row.x() + row.y()*row.y()) + row.z()*row.z();
}

Points canonical_points(const Points& p, const Eigen::Matrix3d& frame) {
    // The Python expression is (frame.T @ p.T).T; its 3 x 21 GEMM
    // has a different contraction layout from p @ frame.
    const Eigen::Matrix<double,3,3,Eigen::RowMajor> axes = frame;
    TransposedPoints transposed;
    npref::gemm(true,true,3,21,3,axes.data(),3,p.data(),3,transposed.data(),21);
    return transposed.transpose();
}

Points laplacian(const FrameTargets& target, const Points& p) {
    // The canonical points from NumPy are Fortran contiguous.
    const TransposedPoints transposed = p.transpose();
    Points neighbors;
    npref::gemm(false,true,21,3,21,target.weights.data(),21,
                transposed.data(),21,neighbors.data(),3);
    return target.row_sums.asDiagonal() * p - neighbors;
}

double objective_loss(const Eigen::VectorXd& r) {
    return 0.5 * npref::dot(r.size(), r.data(), r.data());
}

FrameTargets make_targets(const Model& model, const Points& raw, const Points& scaled,
                          double width, const WeightMatrix& weights, const Points& canonical,
                          double source_width) {
    FrameTargets target;
    target.bones = detail::bone_terms(scaled);
    target.canonical = canonical;
    target.weights = weights;
    for (int i = 0; i < 21; ++i)
        target.row_sums[i] = npref::sum(target.weights.data() + 21*i, 21);
    target.source_laplacian = laplacian(target, canonical);

    const auto& profile = model.profile;
    Eigen::Vector4d alpha;
    for (int i = 0; i < 4; ++i) {
        const double ratio = std::sqrt(row_squared_length(raw.row(4) - raw.row(tip_ids[i+1]))) / source_width;
        const double full = i == 0 ? profile.pinch_index_full_ratio : profile.pinch_full_ratio;
        const double weight = i == 0 ? profile.pinch_index_weight : profile.pinch_weight;
        const double u = std::clamp((profile.pinch_start_ratio - ratio) /
                                    (profile.pinch_start_ratio - full), 0., 1.);
        alpha[i] = profile.pinch_enabled && weight > 0. ? u * u * (3. - 2. * u) : 0.;
        target.contact_gains[i] = std::sqrt(weight * alpha[i]) / width;
    }
    for (int i = 0; i < 5; ++i) {
        const double release = i == 0 ? alpha.maxCoeff() : alpha[i-1];
        target.tip_gains[i] = std::sqrt(model.weights[tip_ids[i]] * (1. - release)) / width;
    }
    return target;
}

struct Objective {
    const Model& model;
    const FrameTargets& target;
    const Eigen::Matrix3d& neutral_frame;
    const double width;
    const Joints& prior;
    // In stage one, fit relative bone directions and the prior. Stage two
    // adds topology, absolute fingertips, independent contacts and the seed.
    const Joints* seed;

    Eigen::VectorXd evaluate(const Joints& q, DenseJacobian* dr = nullptr) const {
        Jacobian jp;
        const Points points = centered(model.fk(q, dr ? &jp : nullptr));
        if (dr) {
            const Eigen::Matrix<double, 3, 20> wrist_jac = jp.topRows<3>();
            for (int i = 0; i < 21; ++i) jp.middleRows<3>(3*i) -= wrist_jac;
        }
        const bool use_tips = (target.tip_gains.array() != 0.).any();
        const int rows = seed ? 21 + 45 + 40 + (use_tips ? 15 : 0) + 3 * (target.contact_gains.array() > 0.).count()
                              : 45 + 20;
        Eigen::VectorXd r(rows);
        if (dr) dr->resize(rows, 20);
        int row = 0;
        Points topo;
        Jacobian topo_jac;
        if (seed) {
            topo = canonical_points(points, neutral_frame);
            if (dr) {
                // Unoptimized einsum("ij,njk->nik") accumulates in source-axis order.
                for (int i = 0; i < 21; ++i) {
                    for (int a = 0; a < 3; ++a) {
                        topo_jac.row(3*i+a).setZero();
                        for (int w = 0; w < 3; ++w)
                            topo_jac.row(3*i+a) += neutral_frame(w,a) * jp.row(3*i+w);
                    }
                }
            }
            // The mesh loss is mean soft Euclidean length in units of palm
            // width. Its least-squares residual has a second square root.
            const Points delta = laplacian(target, topo) - target.source_laplacian;
            const double mesh_scale = std::sqrt(2. / 21.);
            const double mesh_weight = std::sqrt(12.);
            Jacobian lap_jac;
            if (dr) {
                for (int axis = 0; axis < 3; ++axis) {
                    AxisJacobian neighbors;
                    npref::gemm(false,false,21,20,21,target.weights.data(),21,
                                topo_jac.data()+20*axis,60,neighbors.data(),20);
                    for (int i = 0; i < 21; ++i)
                        lap_jac.row(3*i+axis) = target.row_sums[i] * topo_jac.row(3*i+axis)
                                               - neighbors.row(i);
                }
            }
            for (int i = 0; i < 21; ++i) {
                const double e = std::sqrt(row_squared_length(delta.row(i)) + 1.e-7*1.e-7);
                r[row] = mesh_weight * (mesh_scale * std::sqrt(e / width));
                if (dr) {
                    const double denom = 2. * npref::power15(e) * std::sqrt(width);
                    const Eigen::RowVector3d coeff = mesh_scale * delta.row(i) / denom;
                    if (denom <= 1.e-18) {
                        dr->row(row).setZero();
                    } else {
                        npref::gemv(true,3,20,lap_jac.data()+60*i,20,coeff.data(),1,
                                    dr->data()+row*20,1);
                        dr->row(row) *= mesh_weight;
                    }
                }
                ++row;
            }
        }

        BoneJacobian db;
        const BoneTerms bones = detail::bone_terms(points, dr ? &jp : nullptr, dr ? &db : nullptr);
        const double bone_scale = std::sqrt(seed ? 0.5 : 2.);
        r.segment<45>(row) = bone_scale * (bones - target.bones);
        if (dr) dr->middleRows<45>(row) = bone_scale * db;
        row += 45;

        auto add_prior = [&](const Joints& reference, double weight) {
            const double gain = std::sqrt(weight);
            r.segment<20>(row) = gain * (q - reference);
            if (dr) {
                dr->middleRows<20>(row).setZero();
                dr->middleRows<20>(row).diagonal().setConstant(gain);
            }
            row += 20;
        };
        if (seed) add_prior(*seed, 0.1);
        add_prior(prior, seed ? model.profile.lambda_reg : model.profile.lambda_smooth);
        if (seed) {
            for (int i = 0; use_tips && i < 5; ++i) {
                const int tip = tip_ids[i];
                const double gain = target.tip_gains[i];
                r.segment<3>(row) = gain * (topo.row(tip) - target.canonical.row(tip)).transpose();
                if (dr) dr->middleRows<3>(row) = gain * topo_jac.middleRows<3>(3*tip);
                row += 3;
            }
            for (int i = 0; i < 4; ++i) {
                const double gain = target.contact_gains[i];
                if (gain == 0.) continue;
                const int partner = tip_ids[i+1];
                r.segment<3>(row) = gain * (points.row(4) - points.row(partner)).transpose();
                if (dr) dr->middleRows<3>(row) = gain * (jp.middleRows<3>(12) - jp.middleRows<3>(3*partner));
                row += 3;
            }
        }
        return r;
    }

    double loss(const Joints& q) const { return objective_loss(evaluate(q)); }
};

Joints qp_step(const Eigen::VectorXd& residual, const DenseJacobian& jacobian,
               Joints lower, Joints upper) {
    Eigen::Matrix<double,20,20,Eigen::RowMajor> hessian;
    npref::syrk(true,20,jacobian.rows(),jacobian.data(),20,hessian.data(),20);
    hessian.diagonal().array() += 1.e-6;
    Joints gradient;
    npref::gemv(true,jacobian.rows(),20,jacobian.data(),20,residual.data(),1,gradient.data(),1);
    if (!hessian.allFinite() || !gradient.allFinite()) throw std::runtime_error("Non-finite QP");

    // Match daqp.solve(..., primal_start=zeros(20)) in DAQP 0.8.7, including
    // initialization of the active bounds and the primal iterate.
    std::array<int, 20> sense{};
    DAQPProblem qp{};
    qp.n = qp.m = qp.ms = 20;
    qp.H = hessian.data();
    qp.f = gradient.data();
    qp.sense = sense.data();
    qp.blower = lower.data();
    qp.bupper = upper.data();
    Joints start = Joints::Zero(), delta, dual;
    daqp_primal_init_active(&qp, start.data());
    DAQPWorkspace work{};
    DAQPSettings settings{};
    daqp_default_settings(&settings);
    work.settings = &settings;
    DAQPResult result{};
    result.x = delta.data();
    result.lam = dual.data();
    const int setup = setup_daqp_main(&qp, &work, &result.setup_time, 1);
    if (setup < 0) throw std::runtime_error("DAQP setup failed: " + std::to_string(setup));
    daqp_set_primal_start(&work, start.data());
    daqp_solve(&result, &work);
    work.settings = nullptr;
    free_daqp_workspace(&work);
    free_daqp_ldp(&work);
    if (result.exitflag != 1 || !delta.allFinite()) {
        throw std::runtime_error("DAQP solve failed: " + std::to_string(result.exitflag));
    }
    return delta;
}

Joints optimize(const Objective& objective, Joints q, int iterations, double step_limit) {
    const Model& model = objective.model;
    for (int k = 0; k < iterations; ++k) {
        DenseJacobian jacobian;
        const Eigen::VectorXd residual = objective.evaluate(q, &jacobian);
        const Joints delta = qp_step(residual, jacobian,
                                     (model.lower - q).cwiseMax(-step_limit),
                                     (model.upper - q).cwiseMin(step_limit));
        if (delta.lpNorm<Eigen::Infinity>() < tolerance) break;
        const double loss = objective_loss(residual);
        Joints next = q;
        for (double alpha : {1., 0.5, 0.25, 0.125, 0.0625}) {
            const Joints candidate = (q + alpha * delta).cwiseMax(model.lower).cwiseMin(model.upper);
            if (objective.loss(candidate) <= loss + 1.e-12) {
                next = candidate;
                break;
            }
        }
        const double distance = (next - q).lpNorm<Eigen::Infinity>();
        q = next;
        if (distance < tolerance) break;
    }
    return q;
}

}  // namespace

Solver::Solver(const Model& model) : model_(model) {
    const Points neutral = model.neutral();
    width_ = width_between_mcps(neutral);
    if (!neutral.allFinite() || !std::isfinite(width_) || width_ <= 1.e-9)
        throw std::invalid_argument("Invalid calibrated neutral palm width or landmark coordinates");
    neutral_frame_ = detail::palm_frame(centered(neutral));
}

void Solver::reset() { has_previous_ = false; }

Joints Solver::solve(const Points& points) {
    if (!points.allFinite()) throw std::invalid_argument("Landmarks must be finite");
    const double source_width = width_between_mcps(points);
    if (source_width <= 1.e-9 || !std::isfinite(source_width))
        throw std::invalid_argument("Invalid palm width (index MCP to little MCP)");
    const Points scaled = centered(points) / source_width * width_;
    const Points canonical = canonical_points(scaled, detail::palm_frame(scaled));
    if (!canonical.allFinite()) throw std::invalid_argument("Invalid metric coordinates");
    const WeightMatrix weights = detail::interaction_weights(canonical, width_,
                                        has_previous_ ? &previous_weights_ : nullptr);
    const FrameTargets target = make_targets(model_, points, scaled, width_, weights, canonical, source_width);
    const Joints& initial_prior = has_previous_ ? previous_init_ : model_.initial;
    const Objective init{model_, target, neutral_frame_, width_, initial_prior, nullptr};
    const Joints seed = optimize(init, initial_prior, model_.profile.init_max_iters, 0.35);
    const Joints& prior = has_previous_ ? previous_q_ : seed;
    const Objective topology{model_, target, neutral_frame_, width_, prior, &seed};
    const Joints& start = has_previous_ && topology.loss(prior) <= topology.loss(seed) ? prior : seed;
    const Joints q = optimize(topology, start, model_.profile.topo_max_iters, 0.15);

    // Commit all warm-start state only after both stages succeed.
    previous_q_ = q;
    previous_init_ = seed;
    previous_weights_ = weights;
    has_previous_ = true;
    return q;
}

}  // namespace tsensei
