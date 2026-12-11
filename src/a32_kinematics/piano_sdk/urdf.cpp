#include "urdf.hpp"
#include <tinyxml2.h>
#include <cmath>
#include <locale>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace tsensei {
namespace {
using Element = tinyxml2::XMLElement;
std::string required(const Element* node, const char* key) {
    const char* value = node ? node->Attribute(key) : nullptr;
    if (!value || !*value) throw std::invalid_argument(std::string("URDF: missing ") + key);
    return value;
}

std::array<double, 3> vector3(const Element* node, const char* key, std::array<double, 3> fallback = {}) {
    if (!node || !node->Attribute(key)) return fallback;
    std::istringstream in(node->Attribute(key));
    in.imbue(std::locale::classic());
    std::array<double, 3> values;
    for (auto& value : values) {
        if (!(in >> value) || !std::isfinite(value)) throw std::invalid_argument("URDF: invalid vector");
    }
    if (!(in >> std::ws).eof()) throw std::invalid_argument("URDF: unexpected vector component");
    return values;
}

double limit(const Element* node, const char* key) {
    double value;
    if (!node || node->QueryDoubleAttribute(key, &value) != tinyxml2::XML_SUCCESS || !std::isfinite(value))
        throw std::invalid_argument("URDF: missing or invalid joint limit");
    return value;
}
}

std::array<JointData, edge_count> load_piano_urdf(const char* path, bool right) {
    tinyxml2::XMLDocument doc;
    if (!path || doc.LoadFile(path) != tinyxml2::XML_SUCCESS)
        throw std::invalid_argument("URDF: cannot read piano model");
    const auto* robot = doc.FirstChildElement("robot");
    if (required(robot, "name") != std::string("TsenseI_A3.2_withid_piano_") + (right ? "right" : "left"))
        throw std::invalid_argument("URDF: wrong piano model or hand side");

    std::set<std::string> links;
    for (auto* link = robot->FirstChildElement("link"); link; link = link->NextSiblingElement("link"))
        if (!links.insert(required(link, "name")).second) throw std::invalid_argument("URDF: duplicate link");

    std::map<std::string, std::vector<JointData>> children;
    std::set<std::string> joint_names, child_links;
    int active_count = 0;
    for (auto* joint = robot->FirstChildElement("joint"); joint; joint = joint->NextSiblingElement("joint")) {
        JointData data{};
        data.name = required(joint, "name");
        data.child_link = required(joint->FirstChildElement("child"), "link");
        auto parent = required(joint->FirstChildElement("parent"), "link");
        if (!joint_names.insert(data.name).second || !child_links.insert(data.child_link).second ||
            !links.count(parent) || !links.count(data.child_link) || data.child_link == "base_link")
            throw std::invalid_argument("URDF: invalid tree at " + data.name);
        auto kind = required(joint, "type");
        if ((kind != "revolute" && kind != "fixed") || joint->FirstChildElement("mimic"))
            throw std::invalid_argument("URDF: unsupported joint " + data.name);
        data.q_index = kind == "fixed" ? -1 : active_count++;
        auto origin = joint->FirstChildElement("origin");
        data.xyz = vector3(origin, "xyz");
        data.rpy = vector3(origin, "rpy");
        data.axis = vector3(joint->FirstChildElement("axis"), "xyz", {1,0,0});
        if (data.q_index >= 0) {
            auto bounds = joint->FirstChildElement("limit");
            data.lower = limit(bounds, "lower");
            data.upper = limit(bounds, "upper");
            if (!(data.lower <= 0 && data.upper >= 0) || std::hypot(data.axis[0],data.axis[1],data.axis[2]) == 0)
                throw std::invalid_argument("URDF: invalid zero pose or axis for " + data.name);
        }
        children[parent].push_back(std::move(data));
    }
    if (active_count != 20 || joint_names.size() != edge_count || links.size() != edge_count + 1)
        throw std::invalid_argument("URDF: expected 20 piano actuators and one fixed joint");

    std::array<JointData, edge_count> ordered;
    std::vector<std::string> queue{"base_link"};
    for (size_t i = 0; i < queue.size(); ++i) {
        for (auto& joint : children[queue[i]]) {
            joint.parent = static_cast<int>(i);
            ordered.at(queue.size()-1) = joint;
            queue.push_back(joint.child_link);
        }
    }
    if (queue.size() != links.size()) throw std::invalid_argument("URDF: disconnected tree");
    return ordered;
}
}
