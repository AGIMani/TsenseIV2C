#include "geometry.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace a32m {
namespace {
using Vec = std::array<double,3>;
// Keep broad-phase refinement independent of the permitted clearance.
constexpr double refine_range = .0005, pad = 1e-6;
Vec subtract(const double* a, const double* b) { return {a[0]-b[0], a[1]-b[1], a[2]-b[2]}; }
double dot(const Vec& a, const Vec& b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
double length(const Vec& v) { return std::sqrt(dot(v,v)); }
bool normalize(Vec& v) {
    const auto n = length(v);
    if (!std::isfinite(n) || n < 1e-12) return false;
    for (auto& x : v) x /= n;
    return true;
}
Vec rotate(const double* rotation, const Vec& local) {
    Vec out;
    mju_mulMatVec3(out.data(), rotation, local.data());
    return out;
}
Vec local_axis(const double* rotation, const Vec& world) {
    Vec out;
    mju_mulMatTVec3(out.data(), rotation, world.data());
    return out;
}
double box_radius(const Vec& axis, const Vec& extent) {
    return std::abs(axis[0])*extent[0] + std::abs(axis[1])*extent[1] + std::abs(axis[2])*extent[2];
}
}  // namespace

Clearance::Clearance(const mjModel& model): shapes(model.ngeom) {
    for (int a = 0; a < model.ngeom; ++a) {
        auto& s = shapes[a];
        const auto kind = model.geom_type[a];
        const auto* size = model.geom_size + 3*a;
        if (kind == mjGEOM_MESH) {
            int mesh = model.geom_dataid[a], start = model.mesh_vertadr[mesh];
            if (model.mesh_vertnum[mesh] < 1) throw std::invalid_argument("empty A3.2 mesh");
            for (int i = 0; i < model.mesh_vertnum[mesh]; ++i) {
                const float* v = model.mesh_vert + 3*(start+i);
                Vec point{v[0],v[1],v[2]};
                const double r = length(point);
                if (!std::isfinite(r)) throw std::invalid_argument("invalid A3.2 mesh");
                s.vertices.push_back(point);
                s.radius = std::max(s.radius, r);
            }
            for (int k = 0; k < 3; ++k) {
                double lo = s.vertices.front()[k], hi = lo;
                for (const auto& p : s.vertices) { lo = std::min(lo,p[k]); hi = std::max(hi,p[k]); }
                s.center[k] = .5*(hi+lo); s.extent[k] = .5*(hi-lo);
            }
            for (int i = 0; i < model.mesh_facenum[mesh]; ++i) {
                const int* face = model.mesh_face + 3*(model.mesh_faceadr[mesh]+i);
                const auto& p = s.vertices.at(face[0]);
                Vec u = subtract(s.vertices.at(face[1]).data(),p.data());
                Vec v = subtract(s.vertices.at(face[2]).data(),p.data()), normal;
                mju_cross(normal.data(), u.data(), v.data());
                if (!normalize(normal)) continue;
                for (auto& x : normal) x = std::round(x * 1e12) / 1e12;
                s.normals.push_back(normal);
            }
            // Test extremal vertices first. Partial support intervals can
            // rule out an axis, but only the full vertex set proves a gap.
            size_t front=0;
            for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y) for (int z=-1;z<=1;++z) {
                if (front>=s.vertices.size() || (!x && !y && !z)) continue;
                Vec axis{double(x),double(y),double(z)};
                auto it=std::max_element(s.vertices.begin(),s.vertices.end(),
                    [&](const Vec& p,const Vec& q){ return dot(p,axis)<dot(q,axis); });
                if (it>=s.vertices.begin()+front) std::iter_swap(s.vertices.begin()+front++,it);
            }
            std::sort(s.normals.begin(), s.normals.end());
            s.normals.erase(std::unique(s.normals.begin(),s.normals.end()),s.normals.end());
        } else if (kind == mjGEOM_BOX) {
            s.extent = {size[0],size[1],size[2]}; s.radius = length(s.extent);
        } else if (kind == mjGEOM_CAPSULE) {
            s.extent = {size[0],size[0],size[0]+size[1]}; s.radius = s.extent[2];
        } else if (kind == mjGEOM_SPHERE) {
            s.extent.fill(size[0]); s.radius = size[0];
        } else continue;
        s.bounded = true;
        s.radius += pad;
        for (double& e : s.extent) e += pad;
    }

    for (int a = 0; a < model.ngeom; ++a) {
        const int weld_a = model.body_weldid[model.geom_bodyid[a]];
        for (int b = a+1; b < model.ngeom; ++b) {
            const int weld_b = model.body_weldid[model.geom_bodyid[b]];
            if (weld_a == weld_b || weld_a == model.body_weldid[model.body_parentid[weld_b]] ||
                weld_b == model.body_weldid[model.body_parentid[weld_a]]) continue;
            if ((model.geom_contype[a] & model.geom_conaffinity[b]) ||
                (model.geom_contype[b] & model.geom_conaffinity[a]))
                pairs.emplace_back(a,b);
        }
    }
    hints.resize(pairs.size(),{-1,{}});
}

double Clearance::lower(int a, int b, const mjData& data) const {
    const Shape& s = shapes[a];
    const Shape& t = shapes[b];
    if (!s.bounded || !t.bounded) throw std::runtime_error("unsupported collision geometry");
    Vec centers = subtract(data.geom_xpos + 3*a, data.geom_xpos + 3*b);
    double bound = length(centers) - (s.radius + t.radius);
    centers = subtract(s.world_center.data(),t.world_center.data());
    Vec gap;
    for (int k = 0; k < 3; ++k)
        gap[k] = std::max(0.,std::abs(centers[k])-s.world_extent[k]-t.world_extent[k]);
    if (const double box = length(gap); box > 0) bound = std::max(bound, box);
    if (bound >= refine_range) return bound;
    for (int owner : {a,b}) {
        const int other = owner == a ? b : a;
        const auto* r = data.geom_xmat + 9*owner;
        for (int k = 0; k < 3; ++k) {
            const Vec axis{r[k],r[3+k],r[6+k]};
            const auto projected = local_axis(data.geom_xmat + 9*other,axis);
            const double distance = std::abs(dot(centers,axis)) - shapes[owner].extent[k]
                                    - box_radius(projected,shapes[other].extent);
            bound = std::max(bound,distance);
        }
    }
    return bound;
}

double Clearance::support_gap(int a, int b, const mjData& data, const Vec& unit) const {
    auto projection = [&](int id) {
        const auto& shape = shapes[id];
        auto axis = local_axis(data.geom_xmat + 9*id,unit);
        if (shape.vertices.empty()) {
            double center = dot(shape.center,axis), radius = box_radius(axis,shape.extent);
            return std::pair{center-radius,center+radius};
        }
        double lo = std::numeric_limits<double>::infinity(), hi = -lo;
        for (const auto& p : shape.vertices) {
            double distance = dot(p,axis);
            lo = std::min(lo,distance); hi = std::max(hi,distance);
        }
        return std::pair{lo,hi};
    };
    const auto [la,ha] = projection(a);
    const auto [lb,hb] = projection(b);
    const auto delta = dot(subtract(data.geom_xpos + 3*b,data.geom_xpos + 3*a),unit);
    return std::max(delta+lb-ha,-delta+la-hb) - 2*pad;
}

double Clearance::witness_gap(int pair, const mjData& data, const double fromto[6]) {
    const auto [a,b]=pairs[pair];
    if (!shapes[a].bounded || !shapes[b].bounded) return 0.;
    Vec unit = subtract(fromto+3,fromto);
    if (!normalize(unit)) return 0.;
    const auto gap = support_gap(a,b,data,unit);
    if (gap > 0 || shapes[a].vertices.empty() || shapes[b].vertices.empty()) return std::max(0., gap);
    auto& hint=hints[pair];
    if (hint.first>=0) {
        auto axis=rotate(data.geom_xmat+9*hint.first,hint.second);
        if (normalize(axis)) {
            double d=support_gap(a,b,data,axis);
            if (d>margin+1e-12) return d;
        }
    }
    const auto delta=subtract(data.geom_xpos+3*b,data.geom_xpos+3*a);
    const auto& va=shapes[a].vertices;
    const auto& vb=shapes[b].vertices;
    double best = 0.;
    // Degenerate GJK: a separated pair of witnesses alone proves nothing.
    // Try complete-mesh support projections along the actual face axes.
    for (int owner : {a,b})
        for (const auto& normal : shapes[owner].normals) {
            auto axis = rotate(data.geom_xmat + 9*owner,normal);
            if (normalize(axis)) {
                const auto u=local_axis(data.geom_xmat+9*a,axis);
                const auto v=local_axis(data.geom_xmat+9*b,axis);
                const double offset=dot(delta,axis);
                double la=dot(va[0],u), ha=la, lb=dot(vb[0],v), hb=lb;
                for (size_t k=1;k<std::min({va.size(),vb.size(),size_t(24)});++k) {
                    const double x=dot(va[k],u), y=dot(vb[k],v);
                    la=std::min(la,x); ha=std::max(ha,x);
                    lb=std::min(lb,y); hb=std::max(hb,y);
                    if (offset+lb-ha<=best && -offset+la-hb<=best) break;
                }
                if (offset+lb-ha<=best && -offset+la-hb<=best) continue;
                const double separation=support_gap(a,b,data,axis);
                if (separation>best) { best=separation; hint={owner,normal}; }
            }
        }
    return best;
}

void Clearance::update(const mjModel& model, const mjData& data) {
    for (int g = 0; g < model.ngeom; ++g) {
        auto& s = shapes[g];
        if (!s.bounded) continue;
        const auto* rotation = data.geom_xmat + 9*g;
        s.world_center = rotate(rotation,s.center);
        for (int k = 0; k < 3; ++k) {
            s.world_center[k] += data.geom_xpos[3*g+k];
            s.world_extent[k] = box_radius({rotation[3*k],rotation[3*k+1],rotation[3*k+2]},s.extent);
        }
    }
}

}  // namespace a32m
