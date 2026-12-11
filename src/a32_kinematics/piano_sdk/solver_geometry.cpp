#include "solver_detail.hpp"
#include "numpy_math.hpp"

#include <Eigen/Geometry>
#include <array>
#include <cmath>

namespace tsensei::detail {
namespace {

template<int Rows, int Cols> using RowsMatrix = Eigen::Matrix<double, Rows, Cols, Eigen::RowMajor>;
using Vec = Eigen::Vector3d;
using Rotation = RowsMatrix<3,3>;
using Derivative = RowsMatrix<3,20>;

double vector_length(const Vec& v) {
    return std::sqrt(npref::dot(3, v.data(), v.data()));
}

Vec normalized(const Vec& v) {
    const double length = vector_length(v);
    if (length < 1.e-9) return Vec::Zero();
    return v / length;
}

Derivative product(const Rotation& a, const Derivative& b) {
    Derivative out;
    npref::gemm(false,false,3,20,3,a.data(),3,b.data(),20,out.data(),20);
    return out;
}

Derivative normalize_derivative(const Vec& v, const Vec& unit, const Derivative& dv) {
    const double length = vector_length(v);
    if (length < 1.e-9) return Derivative::Zero();
    const Rotation projection = (Rotation::Identity() - unit * unit.transpose()) / length;
    return product(projection, dv);
}

Rotation skew(const Vec& v) {
    Rotation m;
    m << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.;
    return m;
}

Rotation make_frame(const Points& p, const Jacobian* jp, std::array<Derivative,3>* derivatives) {
    int front = 9;
    const Vec width = p.row(5) - p.row(17);
    Vec length = p.row(front) - p.row(0);
    const Vec across = normalized(width);
    Vec forward = normalized(length);
    Vec cross = across.cross(forward);
    Vec normal = normalized(cross);
    if (normal.isZero(0.)) {
        front = 12;
        length = p.row(front) - p.row(0);
        forward = normalized(length);
        cross = across.cross(forward);
        normal = normalized(cross);
    }
    if (normal.isZero(0.)) {
        if (derivatives) derivatives->fill(Derivative::Zero());
        return Rotation::Identity();
    }
    const Vec transverse = forward.cross(normal);
    Rotation frame;
    frame.col(0) = normalized(transverse);
    frame.col(1) = forward;
    frame.col(2) = normal;
    if (derivatives) {
        const Derivative da = normalize_derivative(width, across,
            jp->middleRows<3>(15) - jp->middleRows<3>(51));
        const Derivative df = normalize_derivative(length, forward,
            jp->middleRows<3>(3 * front) - jp->topRows<3>());
        const Derivative dn = normalize_derivative(cross, normal,
            product(skew(across), df) - product(skew(forward), da));
        (*derivatives)[0] = normalize_derivative(transverse, frame.col(0),
            product(skew(forward), dn) - product(skew(normal), df));
        (*derivatives)[1] = df;
        (*derivatives)[2] = dn;
    }
    return frame;
}

}  // namespace

Eigen::Matrix3d palm_frame(const Points& points) {
    return make_frame(points, nullptr, nullptr);
}

BoneTerms bone_terms(const Points& p, const Jacobian* jp, BoneJacobian* jacobian) {
    std::array<Derivative,3> frame_jac;
    const Rotation frame = make_frame(p, jp, jacobian ? &frame_jac : nullptr);
    RowsMatrix<20,3> units;
    RowsMatrix<400,3> unit_jac;
    for (int edge = 0; edge < 20; ++edge) {
        const int start = edge % 4 == 0 ? 0 : edge;
        const Vec raw = p.row(edge+1) - p.row(start);
        // NumPy norm(axis=1) reduces squared coordinates, unlike norm(v),
        // which calls BLAS dot for its one-dimensional input.
        const double length = std::sqrt((raw.x()*raw.x() + raw.y()*raw.y()) + raw.z()*raw.z());
        Vec unit = Vec::Zero();
        if (length >= 1.e-9) unit = raw / length;
        units.row(edge) = unit.transpose();
        if (jacobian) {
            if (length < 1.e-9) {
                unit_jac.middleRows<20>(20*edge).setZero();
                continue;
            }
            const Rotation projection = (Rotation::Identity() - unit * unit.transpose()) / length;
            const Derivative raw_jac = jp->middleRows<3>(3*(edge+1)) - jp->middleRows<3>(3*start);
            // The optimized "eij,ejq->eiq" contraction stores each derivative
            // as (joint, world-axis); the batch itself follows finger order.
            npref::gemm(true,true,20,3,3,raw_jac.data(),20,projection.data(),3,
                        unit_jac.data() + edge*60,3);
        }
    }

    RowsMatrix<20,3> directions;
    npref::gemm(false,false,20,3,3,units.data(),3,frame.data(),3,directions.data(),3);
    RowsMatrix<400,3> rotated_jac;
    RowsMatrix<60,20> frame_term;
    if (jacobian) {
        // d(unit @ frame) = d(unit) @ frame + unit @ d(frame). Preserve
        // NumPy's contraction layouts to retain its floating-point order.
        npref::gemm(false,false,400,3,3,unit_jac.data(),3,frame.data(),3,rotated_jac.data(),3);
        RowsMatrix<3,60> dframe;
        for (int w = 0; w < 3; ++w)
            for (int axis = 0; axis < 3; ++axis)
                dframe.row(w).segment<20>(20*axis) = frame_jac[axis].row(w);
        npref::gemm(true,true,60,20,3,dframe.data(),60,units.data(),3,frame_term.data(),20);
    }

    BoneTerms terms;
    for (int finger = 0; finger < 5; ++finger) {
        for (int bone = 0; bone < 3; ++bone) {
            const int row = 9*finger + 3*bone;
            const int a = 4*finger + bone, b = a+1;
            terms.segment<3>(row) = (directions.row(a) - directions.row(b)).transpose();
            if (jacobian) {
                for (int axis = 0; axis < 3; ++axis)
                    for (int q = 0; q < 20; ++q)
                        (*jacobian)(row+axis,q) =
                              (rotated_jac(20*a+q,axis) + frame_term(20*axis+q,a))
                            - (rotated_jac(20*b+q,axis) + frame_term(20*axis+q,b));
            }
        }
    }
    return terms;
}

}  // namespace tsensei::detail
