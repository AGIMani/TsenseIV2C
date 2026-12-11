#pragma once
#include <array>
#include <string>
#include <Eigen/Core>

namespace tsensei {
struct Marker {
    std::string link;
    Eigen::Vector3d local;
    double weight;
};
std::array<Marker,21> load_calibration(const char* path, bool right);
}
