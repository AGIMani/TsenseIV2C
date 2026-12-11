#include "calibration.hpp"
#include <yaml.h>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>

namespace tsensei {
namespace {

[[noreturn]] void invalid(const std::string& why) {
    throw std::invalid_argument("calibration: " + why);
}

struct Parser {
    yaml_parser_t value;
    Parser() { if (!yaml_parser_initialize(&value)) throw std::bad_alloc(); }
    ~Parser() { yaml_parser_delete(&value); }
};
struct Document {
    yaml_document_t value{};
    bool loaded = false;
    explicit Document(yaml_parser_t& parser) {
        if (!yaml_parser_load(&parser, &value))
            invalid("invalid YAML at line " + std::to_string(parser.problem_mark.line + 1));
        loaded = true;
    }
    ~Document() { if (loaded) yaml_document_delete(&value); }
    yaml_node_t* at(int index) { return yaml_document_get_node(&value, index); }

    std::string scalar(const yaml_node_t* n) {
        if (!n || n->type != YAML_SCALAR_NODE) invalid("expected a scalar value");
        return std::string(reinterpret_cast<char*>(n->data.scalar.value), n->data.scalar.length);
    }

    yaml_node_t* field(yaml_node_t* mapping, const char* key, bool required = true) {
        if (!mapping || mapping->type != YAML_MAPPING_NODE) invalid("expected a mapping");
        yaml_node_t* result = nullptr;
        for (auto p = mapping->data.mapping.pairs.start; p != mapping->data.mapping.pairs.top; ++p) {
            if (scalar(at(p->key)) != key) continue;
            if (result) invalid(std::string("duplicate field ") + key);
            result = at(p->value);
        }
        if (required && !result) invalid(std::string("missing field ") + key);
        return result;
    }
    double number(yaml_node_t* n) {
        auto s = scalar(n);
        double value = 0;
        auto parsed = std::from_chars(s.data(), s.data() + s.size(), value);
        if (parsed.ec != std::errc{} || parsed.ptr != s.data() + s.size() || !std::isfinite(value))
            invalid("expected a finite numeric value");
        return value;
    }
};

}  // namespace

std::array<Marker,21> load_calibration(const char* path, bool right) {
    if (!path || !*path) invalid("file path is empty");
    std::unique_ptr<std::FILE, decltype(&std::fclose)> file(std::fopen(path, "rb"), &std::fclose);
    if (!file) invalid(std::string("cannot open ") + path);
    Parser parser;
    yaml_parser_set_input_file(&parser.value, file.get());
    Document doc(parser.value);
    auto* root = yaml_document_get_root_node(&doc.value);
    if (doc.scalar(doc.field(root, "schema_version")) != "1" ||
        doc.scalar(doc.field(root, "source_skeleton")) != "mediapipe_hands_21" ||
        doc.scalar(doc.field(root, "unit")) != "meter")
        invalid("expected schema_version 1, mediapipe_hands_21, unit meter");
    if (doc.scalar(doc.field(root, "hand_side")) != (right ? "right" : "left"))
        invalid("hand_side does not match the solver side");
    if (doc.scalar(doc.field(root, "base_link")) != "base_link")
        invalid("expected piano base_link");
    auto* revision = doc.field(root, "model_id");
    if (doc.scalar(revision) != "TsenseI_A3.2_withid_piano")
        invalid("model_id does not match the piano URDF");
    auto* points = doc.field(root, "keypoints");
    if (points->type != YAML_SEQUENCE_NODE ||
        points->data.sequence.items.top - points->data.sequence.items.start != 21)
        invalid("expected 21 keypoints");

    std::array<Marker,21> markers;
    std::array<bool,21> seen{};
    for (auto item = points->data.sequence.items.start; item != points->data.sequence.items.top; ++item) {
        auto* kp = doc.at(*item);
        auto sid = doc.scalar(doc.field(kp, "id"));
        int id = -1;
        auto parsed = std::from_chars(sid.data(), sid.data() + sid.size(), id);
        if (parsed.ec != std::errc{} || parsed.ptr != sid.data() + sid.size() ||
            id < 0 || id >= 21 || seen[id]) invalid("expected unique keypoint ids 0..20");
        seen[id] = true;
        auto& marker = markers[id];
        marker.link = doc.scalar(doc.field(kp, "link"));
        auto* xyz = doc.field(kp, "local_xyz");
        if (xyz->type != YAML_SEQUENCE_NODE || xyz->data.sequence.items.top - xyz->data.sequence.items.start != 3)
            invalid("local_xyz must contain three coordinates in metres");
        for (int i = 0; i < 3; ++i) marker.local[i] = doc.number(doc.at(xyz->data.sequence.items.start[i]));
        auto* w = doc.field(kp, "weight", false);
        marker.weight = w ? doc.number(w) : 1.0;
        if (marker.weight < 0) invalid("negative keypoint weight");
    }
    Document tail(parser.value);
    if (yaml_document_get_root_node(&tail.value)) invalid("expected a single YAML document");
    return markers;
}
}  // namespace tsensei
