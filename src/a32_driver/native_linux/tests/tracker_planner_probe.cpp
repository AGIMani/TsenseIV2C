#include "tracker_planner.hpp"
#include <vector>
#include <utility>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
template <class T> void read(T& value) {
    if (!(std::cin >> value)) throw std::runtime_error("invalid parity fixture");
}
tracker::Pose pose() {
    tracker::Pose result;
    for (auto& value : result) read(value);
    return result;
}
}  // namespace

int main() {
    try {
        std::array<tracker::JointConfig,20> config{};
        for (auto& c : config) {
            read(c.name); read(c.lower); read(c.upper); read(c.direction);
            read(c.offset); read(c.motor_lower); read(c.motor_upper); read(c.slot);
        }
        tracker::Planner planner(config);
        std::cout << std::setprecision(17);
        std::string command;
        while (std::cin >> command) {
            if (command == "seed") {
                planner.seed(pose());
            } else if (command == "target") {
                planner.target(pose());
            } else if (command == "splice") {
                int count;
                read(count);
                if (count<1 || count>256) throw std::runtime_error("invalid trajectory length");
                tracker::Motion start{pose(),pose(),pose()};
                std::vector<tracker::Motion> path(count);
                for (auto& state : path) state={pose(),pose(),pose()};
                planner.splice(start,std::move(path));
            } else if (command == "sample") {
                double dt;
                read(dt);
                auto next = planner.step(dt, false);
                // A transport failure must never advance the committed pose:
                // generating the same tick twice before commit is idempotent.
                if (planner.step(dt, false) != next)
                    throw std::runtime_error("uncommitted step advanced the planner");
                planner.commit();
                for (size_t j = 0; j < next.size(); ++j)
                    std::cout << (j ? " " : "") << next[j];
                std::cout << '\n';
            } else if (command == "encode") {
                std::array<float,18> self;
                std::array<float,2> mit;
                planner.encode(pose(), self, mit);
                for (auto value : self) std::cout << value << ' ';
                for (auto value : mit) std::cout << value << ' ';
                std::cout << '\n';
            } else {
                throw std::runtime_error("unknown planner probe command");
            }
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
