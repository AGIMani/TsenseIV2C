#include "solver.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

// Private in-process ABI for the isolated track solver. All arrays use MJCF
// joint order. No exception crosses the C boundary.
#define ENTRY extern "C" __attribute__((visibility("default")))
using namespace a32m;
namespace {
thread_local std::string message;
Pose readPose(const double* data) {
    Pose q;
    for (int j=0;j<axes;++j) {
        if (!std::isfinite(data[j])) throw std::invalid_argument("nonfinite A3.2 input");
        q[j]=data[j];
    }
    return q;
}
}
ENTRY double a32m_margin() { return margin; }
ENTRY const char* a32m_error() { return message.c_str(); }
ENTRY Solver* a32m_create(const char* file,int version) {
    try {
        if (version!=mj_version() || version!=mjVERSION_HEADER)
            throw std::runtime_error("A3.2 MuJoCo version mismatch: rebuild native tracker");
        return new Solver(file);
    } catch (const std::exception& e) { message=e.what(); return nullptr; }
}
ENTRY void a32m_destroy(Solver* s) { delete s; }
ENTRY int a32m_pairs(Solver* s,int* pairs) {
    if (pairs) for (const auto& [a,b]:s->pairs()) { *pairs++=a; *pairs++=b; }
    return static_cast<int>(s->pairs().size());
}
ENTRY int a32m_distances(Solver* s,const double* q,double* out) {
    try {
        auto distances=s->distances(readPose(q));
        std::copy(distances.begin(),distances.end(),out);
        return 0;
    } catch (const std::exception& e) { message=e.what(); return -1; }
}
ENTRY int a32m_run_horizon(Solver* s,const double* in,int mode,int64_t deadline,
                   double* out,Stats* stats,unsigned char* blocked) {
    try {
        const auto q=readPose(in), target=readPose(in+axes);
        const auto lo=readPose(in+2*axes), hi=readPose(in+3*axes);
        if (!mode) {
            auto pose=s->project(q,target,lo,hi,false);
            std::copy(pose.begin(),pose.end(),out);
        } else {
            Motion start{q,readPose(in+4*axes),readPose(in+5*axes)};
            auto stop=readPose(in+6*axes);
            auto path=s->plan(start,stop,target,lo,hi,deadline);
            if (s->stats.trajectory!=1) start=Motion{stop,{},{}};
            auto write=[&](const Motion& m) {
                for (auto p:{&m.q,&m.v,&m.a}) out=std::copy(p->begin(),p->end(),out);
            };
            write(start);
            for (const auto& state:path) write(state);
            s->stats.count=static_cast<int>(path.size());
        }
        *stats=s->stats;
        for (int index:s->blocked) blocked[index]=1;
        return 0;
    } catch (const std::exception& e) { message=e.what(); return -1; }
}
