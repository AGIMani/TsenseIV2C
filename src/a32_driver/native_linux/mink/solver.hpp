#pragma once
#include "geometry.hpp"
#include "../tracker_planner.hpp"
#include <map>
#include <set>
#include <memory>
#include <optional>
#include <cstdint>

namespace a32m {
using tracker::Pose;
using tracker::Motion;
using Indices = std::vector<int>;
using Path = std::vector<Motion>;
constexpr int axes = 20;
constexpr double step = .12, period = .002;
using Mask = uint32_t;
struct Stats {
    int iterations{}, status{}, queries{}, skipped{}, hits{}, witnesses{}, checks{}, refinements{};
    int exhausted{}, closest{}, trajectory{}, count{};
    double raw{}, final{};
    int prefix{}, brake{}, retries{}, truncated{};
    Pose correction{};
};
struct Sample {
    std::vector<double> lower, distances;
    std::vector<bool> queried;
};
struct Constraint {
    Pose row{};
    double bound{};
    bool active{};
};
using Constraints = std::vector<Constraint>;

// Each instance owns one kinematic workspace. It never opens a hardware channel.
class Solver {
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model;
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data;
    Clearance geometry;
    std::vector<Pose> arms, travel;
    std::vector<Mask> affected;
    std::map<Pose,Sample> samples;
    std::set<Pose> refined;
    std::map<std::pair<Pose,Pose>,Indices> paths;
    std::optional<Pose> current;
    Pose lo{}, hi{}, origin{};
    bool checkCurve{}, fixedAxisSweep{};
    double pad;
    void update(const Pose&);
    double query(int);
    Sample& evaluate(const Pose&);
    Indices violations(const Pose&);
    void refine(const Pose&,const Indices&);
    std::vector<Pose> localRadii(const Pose&,const Pose&);
    bool separatedOnAxis(int pair,const Pose& start,const Pose& end,const Pose& delta);
    Indices sweep(const Pose&,const Pose&,int depth=0,const std::vector<Pose>* radii=nullptr);
    Indices checkPath(const Pose&,const Pose&);
    const Indices& blockers(const Pose&,const Pose&);
    Constraints constraints(const Pose&);
    std::optional<Pose> solve(const Pose&, const Pose&, Mask, const Constraints&);
    std::optional<Pose> contact(const Pose&,const Pose&,Mask);
    Pose advance(const Pose&,const Pose&,bool,Mask&);
    std::optional<Path> moving(const Motion&,const Pose&,int64_t);
public:
    Stats stats{};
    std::set<int> blocked;
    explicit Solver(const char* xml);
    const auto& pairs() const { return geometry.pairs; }
    void reset();
    std::vector<double> distances(const Pose&);
    Pose project(const Pose&,const Pose&,const Pose&,const Pose&,bool);
    Path plan(const Motion&,const Pose&,const Pose&,const Pose&,const Pose&,int64_t);
};
Path fromRest(const Pose&,const Pose&);
} // namespace a32m
