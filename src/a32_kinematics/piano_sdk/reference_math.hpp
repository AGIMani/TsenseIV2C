#pragma once

#include "numpy_math.hpp"
#include <Eigen/Core>

namespace tsensei::reference_math {

template<int Rows, int Cols>
using RowMatrix = Eigen::Matrix<double, Rows, Cols, Eigen::RowMajor>;

// Preserve the reference's row-major operands, dispatch and reduction order.
template<int Rows, int Inner, int Cols>
RowMatrix<Rows, Cols> matmul(const RowMatrix<Rows, Inner>& a, const RowMatrix<Inner, Cols>& b) {
    RowMatrix<Rows, Cols> out;
    npref::gemm(false, false, Rows, Cols, Inner, a.data(), Inner, b.data(), Cols, out.data(), Cols);
    return out;
}

// Backend for the sum-of-products inner loop of einsum('pij,pj->pi') with
// three contiguous coordinates. NumPy's two packed doubles have separate sums.
inline double einsum3(double x, double y, double z, const Eigen::Vector3d& v) {
    return (x * v.x() + z * v.z()) + y * v.y();
}

}  // namespace tsensei::reference_math
