#pragma once
#include <array>
#include <string>

namespace tsensei {
// The piano hand includes a fixed palm link alongside its 20 active joints.
constexpr size_t edge_count = 21;
struct JointData {
    int parent, q_index;
    std::string name, child_link;
    std::array<double, 3> xyz, rpy, axis;
    double lower, upper;
};
std::array<JointData, edge_count> load_piano_urdf(const char* path, bool right);
}
