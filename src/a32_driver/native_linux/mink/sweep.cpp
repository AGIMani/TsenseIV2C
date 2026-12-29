#include "solver.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>

namespace a32m {
namespace {
mjModel* load(const char* xml) {
    char error[1024]{};
    auto* m=mj_loadXML(xml,nullptr,error,sizeof(error));
    if (!m) throw std::runtime_error(error);
    return m;
}
double distanceBound(const Pose& radius,const Pose& delta) {
    double sum=0;
    for (int j=0;j<axes;++j) sum+=radius[j]*std::abs(delta[j]);
    return sum;
}
}
Solver::Solver(const char* xml):
    model(load(xml),mj_deleteModel),data(mj_makeData(model.get()),mj_deleteData),
    geometry(*model),arms(model->ngeom),pad(std::max(2e-7,2*model->opt.ccd_tolerance)) {
    const auto& m=*model;
    if (!data || m.njnt!=axes || m.nq!=axes || m.nv!=axes || pairs().empty())
        throw std::invalid_argument("expected a 20-axis A3.2 collision model");
    for (int j=0;j<axes;++j)
        if (m.jnt_type[j]!=mjJNT_HINGE || m.jnt_qposadr[j]!=j || m.jnt_dofadr[j]!=j)
            throw std::invalid_argument("unsupported A3.2 joint layout");
    // The global arm lengths below bound every posture for centred, single
    // hinges: sum of rigid offsets to the geom plus its enclosing radius.
    fixedAxisSweep=std::string_view(m.names).rfind("A3.2_",0)==0;
    for (int i=0;i<3*m.njnt;++i) if (m.jnt_pos[i]!=0.) fixedAxisSweep=false;
    for (int i=0;i<m.nbody;++i)
        if (m.body_jntnum[i]>1 || m.body_mocapid[i]>=0) fixedAxisSweep=false;
    for (int i=0;i<m.ngeom;++i) {
        double radius=mju_norm3(m.geom_pos+3*i)+geometry.shapes[i].radius;
        for (int b=m.geom_bodyid[i];b;b=m.body_parentid[b]) {
            for (int k=0;k<m.body_jntnum[b];++k) {
                int j=m.body_jntadr[b]+k;
                arms[i][j]=radius+mju_norm3(m.jnt_pos+3*j);
            }
            radius+=mju_norm3(m.body_pos+3*b);
        }
    }
    // Only joints moving the two geoms relative to one another enter the QP.
    for (const auto& [a,b]:pairs()) {
        Pose radii{};
        Mask mask=0;
        for (int j=0;j<axes;++j) if ((arms[a][j]>0)!=(arms[b][j]>0)) {
            mask|=1u<<j;
            radii[j]=arms[a][j]+arms[b][j];
        }
        affected.push_back(mask);
        travel.push_back(radii);
    }
}

void Solver::reset() {
    samples.clear(); refined.clear(); paths.clear(); blocked.clear(); stats={};
}

void Solver::update(const Pose& q) {
    if (current && *current==q) return;
    std::copy(q.begin(),q.end(),data->qpos);
    mj_kinematics(model.get(),data.get());
    mj_comPos(model.get(),data.get());
    geometry.update(*model,*data);
    current=q;
}

double Solver::query(int i) {
    const auto [a,b]=pairs()[i];
    ++stats.queries;
    double points[6]{};
    const double d=mj_geomDistance(model.get(),data.get(),a,b,.05,points);
    if (!std::isfinite(d)) throw std::runtime_error("nonfinite MuJoCo clearance");
    if (d==0 || (d<0 && std::abs(mju_dist3(points,points+3)+d)>pad)) {
        const double gap=geometry.witness_gap(i,*data,points);
        if (gap>0) { ++stats.witnesses; return gap; }
    }
    return d;
}

Sample& Solver::evaluate(const Pose& q) {
    auto [it,inserted]=samples.try_emplace(q);
    Sample& s=it->second;
    if (!inserted) { ++stats.hits; return s; }
    update(q);
    s.lower.resize(pairs().size());
    s.distances.resize(pairs().size());
    s.queried.resize(pairs().size());
    for (size_t i=0;i<pairs().size();++i) {
        const auto [a,b]=pairs()[i];
        s.lower[i]=geometry.lower(a,b,*data);
        if (s.lower[i]>=margin) {
            s.distances[i]=std::min(.05,s.lower[i]);
            ++stats.skipped;
        } else {
            s.distances[i]=query(i);
            s.queried[i]=true;
        }
    }
    return s;
}

std::vector<double> Solver::distances(const Pose& q) {
    reset();
    return evaluate(q).distances;
}

Indices Solver::violations(const Pose& q) {
    const auto& d=evaluate(q).distances;
    Indices bad;
    for (size_t i=0;i<d.size();++i) if (d[i]<margin) bad.push_back(i);
    return bad;
}

void Solver::refine(const Pose& q,const Indices& indices) {
    Sample& s=evaluate(q);
    for (int i:indices) if (!s.queried[i]) {
        update(q);
        s.distances[i]=std::max(s.distances[i],query(i));
        s.queried[i]=true;
    }
}

std::vector<Pose> Solver::localRadii(const Pose& q,const Pose& delta) {
    update(q);
    auto local=arms;
    for (size_t i=0;i<arms.size();++i) {
        const double extra=distanceBound(arms[i],delta)+geometry.shapes[i].radius;
        for (int j=0;j<axes;++j) if (arms[i][j]>0) {
            double r[3],perp[3];
            mju_sub3(r,data->geom_xpos+3*i,data->xanchor+3*j);
            mju_cross(perp,r,data->xaxis+3*j);
            local[i][j]=std::min(arms[i][j],mju_norm3(perp)+extra);
        }
    }
    auto result=travel;
    for (size_t i=0;i<pairs().size();++i) {
        const auto [a,b]=pairs()[i];
        for (int j=0;j<axes;++j) if (affected[i]&(1u<<j))
            result[i][j]=local[a][j]+local[b][j];
    }
    return result;
}

bool Solver::separatedOnAxis(int index,const Pose& start,const Pose& end,const Pose& delta) {
    const auto [a,b]=pairs()[index];
    // On the joint chord, a point's second derivative is bounded by twice
    // the angular speed sum times the sum of speed * global lever arm.
    // Linear interpolation of each world projection then errs by <= A/8.
    double bound=pad+2e-6;
    for (int g:{a,b}) {
        if (geometry.shapes[g].vertices.empty()) return false;
        double rate=0.;
        for (int j=0;j<axes;++j) if (arms[g][j]>0.) rate+=std::abs(delta[j]);
        bound+=rate*distanceBound(arms[g],delta)/4.;
    }
    update(start);
    double points[6]{},axis[3];
    mj_geomDistance(model.get(),data.get(),a,b,.05,points);
    mju_sub3(axis,points+3,points);
    if (!(mju_normalize3(axis)>1e-12)) return false;
    // The witness is only a direction hint. Project all vertices onto the
    // same signed world axis at both ends; their order must not reverse.
    auto support=[&](int g,double sign) {
        double local[3];
        mju_mulMatTVec3(local,data->geom_xmat+9*g,axis);
        double peak=-std::numeric_limits<double>::infinity();
        for (const auto& v:geometry.shapes[g].vertices)
            peak=std::max(peak,sign*mju_dot3(v.data(),local));
        return sign*mju_dot3(data->geom_xpos+3*g,axis)+peak;
    };
    auto separated=[&]() { return -support(b,-1.)-support(a,1.)>bound; };
    if (!separated()) return false;
    update(end);
    return separated();
}

Indices Solver::sweep(const Pose& start,const Pose& end,int depth,const std::vector<Pose>* radii) {
    const auto& first=evaluate(start).distances;
    const auto& second=evaluate(end).distances;
    Pose delta;
    for (int j=0;j<axes;++j) delta[j]=end[j]-start[j];
    // The sum of endpoint clearances must cover all possible relative
    // displacement. Refine uncertain bounds before subdividing the chord.
    auto uncertain=[&](const std::vector<Pose>& radii) {
        Indices result;
        for (size_t i=0;i<radii.size();++i)
            if (first[i]+second[i]<=distanceBound(radii[i],delta)+pad) result.push_back(i);
        return result;
    };
    Indices bad=uncertain(radii ? *radii : travel);
    if (bad.empty()) return {};
    refine(start,bad); refine(end,bad);
    bad=uncertain(radii ? *radii : travel);
    if (bad.empty()) return {};
    std::vector<Pose> local;
    if (!radii) {
        local=localRadii(start,delta);
        radii=&local;
        bad=uncertain(local);
    }
    // Only pay for full mesh support in the sub-0.5 mm contact band.
    if (fixedAxisSweep)
        bad.erase(std::remove_if(bad.begin(),bad.end(),[&](int i) {
            return std::min(first[i],second[i])<5e-4 && separatedOnAxis(i,start,end,delta);
        }),bad.end());
    if (bad.empty() || depth>=10) return bad;
    Pose mid;
    for (int j=0;j<axes;++j) mid[j]=.5*(start[j]+end[j]);
    if (!refined.count(mid)) {
        if (stats.refinements>=128) { stats.exhausted=1; return bad; }
        refined.insert(mid); ++stats.refinements;
    }
    bad=violations(mid);
    if (bad.empty()) bad=sweep(start,mid,depth+1,radii);
    return bad.empty() ? sweep(mid,end,depth+1,radii) : bad;
}

Indices Solver::checkPath(const Pose& start,const Pose& end) {
    auto bad=violations(end);
    if (!bad.empty()) return bad;
    double length=0;
    for (int j=0;j<axes;++j) length=std::max(length,std::abs(end[j]-start[j]));
    const int n=std::max(1,static_cast<int>(std::ceil(length/.025)));
    std::vector<Pose> grid(n+1);
    grid.front()=start; grid.back()=end;
    for (int i=1;i<n;++i) {
        for (int j=0;j<axes;++j) grid[i][j]=start[j]+(end[j]-start[j])*(double(i)/n);
        bad=violations(grid[i]);
        if (!bad.empty()) return bad;
    }
    if (checkCurve && start==origin)
        for (const auto& state:fromRest(start,end)) {
            bad=violations(state.q);
            if (!bad.empty()) return bad;
        }
    for (int i=0;i<n;++i) {
        bad=sweep(grid[i],grid[i+1]);
        if (!bad.empty()) break;
    }
    return bad;
}

const Indices& Solver::blockers(const Pose& start,const Pose& end) {
    auto [it,inserted]=paths.try_emplace({start,end});
    if (inserted) { ++stats.checks; it->second=checkPath(start,end); }
    else ++stats.hits;
    return it->second;
}
} // namespace a32m
