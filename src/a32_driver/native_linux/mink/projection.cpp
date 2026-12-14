#include "solver.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <api.h>

namespace a32m {
Constraints Solver::constraints(const Pose& q) {
    const auto& bounds=evaluate(q).lower;
    update(q);
    Constraints result(pairs().size());
    for (size_t i=0;i<pairs().size();++i) {
        constexpr double horizon=.015;
        if (bounds[i]>horizon) continue;
        const auto [a,b]=pairs()[i];
        double points[6]{};
        const auto d=mj_geomDistance(model.get(),data.get(),a,b,horizon,points);
        if (!std::isfinite(d)) throw std::runtime_error("invalid contact distance");
        if (std::abs(d-horizon)<1e-12) continue;
        // Mink CollisionAvoidanceLimit with gain=dt=1 and zero relaxation.
        // Project the relative point Jacobian onto the contact normal.
        double normal[3],ja[3*axes],jb[3*axes];
        mju_sub3(normal,points+3,points); mju_normalize3(normal);
        mj_jac(model.get(),data.get(),ja,nullptr,points,model->geom_bodyid[a]);
        mj_jac(model.get(),data.get(),jb,nullptr,points+3,model->geom_bodyid[b]);
        auto& c=result[i];
        c.active=true;
        c.bound=std::max(0.,d-margin);
        for (int j=0;j<axes;++j) {
            for (int k=0;k<3;++k) c.row[j]+=normal[k]*(jb[k*axes+j]-ja[k*axes+j]);
            if (d>=0) c.row[j]=-c.row[j];
        }
    }
    return result;
}

std::optional<Pose> Solver::solve(const Pose& q,const Pose& target,Mask mask,const Constraints& rows) {
    Indices selected;
    for (int j=0;j<axes;++j) if (mask&(1u<<j)) selected.push_back(j);
    const int n=static_cast<int>(selected.size());
    if (!n) return std::nullopt;
    // DAQP puts simple bounds first, then one row per contact inequality.
    std::vector<double> H(n*n),linear(n),lower(n),upper(n),matrix;
    for (int k=0;k<n;++k) {
        const int j=selected[k];
        H[k*n+k]=1.;
        linear[k]=q[j]-target[j];
        lower[k]=std::max(lo[j]-q[j],-step);
        upper[k]=std::min(hi[j]-q[j],step);
    }
    for (const auto& c:rows) if (c.active) {
        for (int j:selected) matrix.push_back(c.row[j]);
        upper.push_back(c.bound);
        lower.push_back(-DAQP_INF);
    }
    const int m=static_cast<int>(upper.size());
    std::vector<int> sense(m);
    std::vector<double> x(n),lambda(m);
    DAQPProblem problem{};
    problem.n=n; problem.m=m; problem.ms=n;
    problem.H=H.data(); problem.f=linear.data(); problem.A=matrix.data();
    problem.bupper=upper.data(); problem.blower=lower.data(); problem.sense=sense.data();
    DAQPSettings settings{};
    daqp_default_settings(&settings);
    DAQPResult result{};
    result.x=x.data(); result.lam=lambda.data();
    daqp_quadprog(&result,&problem,&settings);
    if (result.exitflag<=0) return std::nullopt;
    Pose delta{};
    for (int k=0;k<n;++k) {
        if (!std::isfinite(x[k])) return std::nullopt;
        delta[selected[k]]=x[k];
    }
    return delta;
}

std::optional<Pose> Solver::contact(const Pose& q,const Pose& target,Mask mask) {
    const auto rows=constraints(q);
    auto delta=solve(q,target,mask,rows);
    // A tangent displacement can cut a curved shell. Re-linearize there
    // and restore the measured clearance deficit before path validation.
    for (int k=0;delta && k<3;++k) {
        Pose trial;
        for (int j=0;j<axes;++j) trial[j]=q[j]+(*delta)[j];
        const auto bad=violations(trial);
        if (bad.empty()) break;
        blocked.insert(bad.begin(),bad.end());
        const auto tangents=constraints(trial);
        const auto& d=evaluate(trial).distances;
        auto corrected=rows;
        for (int i:bad) if (tangents[i].active) {
            auto c=tangents[i];
            c.bound=d[i]-margin;
            for (int j=0;j<axes;++j) c.bound+=c.row[j]*(*delta)[j];
            c.bound-=pad;
            corrected.push_back(c);
        }
        if (corrected.size()==rows.size()) break;
        auto next=solve(q,target,mask,corrected);
        if (!next) break;
        delta=next;
    }
    return delta;
}

Pose Solver::advance(const Pose& q,const Pose& desired,bool backtrack,Mask& involved) {
    Pose candidate=desired;
    std::array<int,axes> reductions{};
    const int attempts=backtrack ? 9 : 1;
    for (int pass=0;pass<=attempts*axes;++pass) {
        const auto& first=blockers(q,candidate);
        const auto& bad=first.empty() ? blockers(origin,candidate) : first;
        if (bad.empty()) return candidate;
        blocked.insert(bad.begin(),bad.end());
        Mask mask=0;
        for (int i:bad) mask|=affected[i];
        involved|=mask;
        bool reduced=false;
        for (int j=0;j<axes;++j) {
            if (!(mask&(1u<<j)) || reductions[j]>=attempts || q[j]==desired[j]) continue;
            reduced=true;
            ++reductions[j];
            candidate[j]=reductions[j]==attempts ? q[j] :
                q[j]+std::ldexp(desired[j]-q[j],-reductions[j]);
        }
        if (!reduced) break;
    }
    return q;
}

Pose Solver::project(const Pose& start,const Pose& request,const Pose& lower,const Pose& upper,bool rest) {
    reset();
    lo=lower; hi=upper; origin=start; checkCurve=rest;
    Pose target;
    for (int j=0;j<axes;++j) {
        if (lo[j]>hi[j] || start[j]<lo[j] || start[j]>hi[j])
            throw std::invalid_argument("Mink start outside joint limits");
        target[j]=std::clamp(request[j],lo[j],hi[j]);
    }
    if (!violations(start).empty()) throw std::invalid_argument("已下发姿态不满足 Mink 最小间距");
    const auto& raw=evaluate(target).distances;
    stats.raw=*std::min_element(raw.begin(),raw.end());
    Pose q=target;
    if (!blockers(start,target).empty()) {
        stats.status=1;
        Mask mask=0;
        q=advance(start,target,false,mask);
        stats.iterations=1;
        if (mask) {
            const auto delta=contact(q,target,mask);
            if (!delta) stats.status=2;
            else {
                double norm=0;
                Pose desired;
                for (int j=0;j<axes;++j) {
                    norm=std::max(norm,std::abs((*delta)[j]));
                    desired[j]=std::clamp(q[j]+(*delta)[j],lo[j],hi[j]);
                }
                if (norm>=1e-5) {
                    auto before=mask;
                    auto next=advance(q,desired,true,mask);
                    if (next==q && mask==before) stats.status=3;
                    q=next;
                }
            }
        }
    }
    for (int j=0;j<axes;++j) stats.correction[j]=q[j]-target[j];
    const auto& final=evaluate(q).distances;
    stats.closest=static_cast<int>(std::min_element(final.begin(),final.end())-final.begin());
    stats.final=final[stats.closest];
    if (!(stats.final>=margin)) throw std::runtime_error("Mink output clearance validation failed");
    return q;
}
} // namespace a32m
