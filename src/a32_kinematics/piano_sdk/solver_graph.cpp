#include "solver_detail.hpp"
#include "numpy_math.hpp"

extern "C" {
#include <libqhull_r/qhull_ra.h>
}
#include <array>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace tsensei::detail {
namespace {

using Adjacency = Eigen::Matrix<bool, 21, 21>;

Adjacency delaunay_edges(Points points) {
    // Match scipy.spatial.Delaunay(points, qhull_options="QJ"). Each lower
    // hull facet is one tetrahedron after Qhull's Delaunay lifting.
    qhT context;
    qhT* qh = &context;
    qh_zero(qh, stderr);
    char command[] = "qhull d QJ";
    const int code = qh_new_qhull(qh, 3, 21, points.data(), False, command, nullptr, stderr);
    Adjacency adjacent = Adjacency::Constant(false);
    bool valid = code == qh_ERRnone;
    if (valid) {
        facetT* facet;
        FORALLfacets {
            if (facet->upperdelaunay != qh->UPPERdelaunay) continue;
            std::array<int, 4> simplex;
            int count = 0;
            vertexT* vertex;
            vertexT** vertexp;
            FOREACHvertex_(facet->vertices) {
                const int id = qh_pointid(qh, vertex->point);
                if (id < 0 || id >= 21 || count >= 4) {
                    valid = false;
                    break;
                }
                simplex[count++] = id;
            }
            if (!valid || count != 4) {
                valid = false;
                break;
            }
            for (int a = 0; a < 4; ++a) {
                for (int b = a + 1; b < 4; ++b) {
                    adjacent(simplex[a], simplex[b]) = adjacent(simplex[b], simplex[a]) = true;
                }
            }
        }
    }
    qh_freeqhull(qh, !qh_ALL);
    int blocks, bytes;
    qh_memfreeshort(qh, &blocks, &bytes);
    if (!valid || !adjacent.any()) throw std::runtime_error("Delaunay triangulation failed");
    return adjacent;
}

}  // namespace

WeightMatrix interaction_weights(const Points& p, double width, const WeightMatrix* previous) {
    const Adjacency adjacent = delaunay_edges(p);
    WeightMatrix weights = WeightMatrix::Zero();
    for (int i = 0; i < 21; ++i) {
        std::array<double,21> raw{};
        int neighbors = 0;
        for (int j = 0; j < 21; ++j) {
            if (!adjacent(i, j)) continue;
            const double x = p(i,0) - p(j,0), y = p(i,1) - p(j,1), z = p(i,2) - p(j,2);
            const double d2 = (x*x + y*y) + z*z;
            const double value = npref::exp64(-30. * d2 / (width * width));
            raw[neighbors++] = value;
            weights(i,j) = value;
        }
        if (neighbors == 0) continue;
        const double sum = npref::sum(raw.data(), neighbors);
        for (int j = 0; j < 21; ++j)
            if (adjacent(i,j)) weights(i,j) = sum <= 1.e-12 ? 1. / neighbors : weights(i,j) / sum;
    }
    if (previous) weights = 0.5 * (*previous) + 0.5 * weights;
    weights = (weights.array() < 1.e-12).select(0., weights);
    for (int i = 0; i < 21; ++i) {
        std::array<double,21> row;
        for (int j = 0; j < 21; ++j) row[j] = weights(i,j);
        const double sum = npref::sum(row.data(), 21);
        if (sum > 1.e-12) weights.row(i) /= sum;
    }

    return weights;
}

}  // namespace tsensei::detail
