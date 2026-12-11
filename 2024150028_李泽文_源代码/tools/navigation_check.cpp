#include "navigation.hpp"
#include <cmath>
#include <iostream>

int main() {
    using namespace campus;
    constexpr int count = int(landmarks.size());
    if (count != 62) {
        std::cerr << "Expected 62 audited landmarks, got " << count << '\n';
        return 1;
    }
    int checked = 0;
    for (int from = 0; from < count; ++from) {
        const auto origin = navigation::findRoute(from, from);
        if (!origin.found() || origin.points.size() != 1 || origin.length != 0.f) {
            std::cerr << "Invalid landmark approach: " << from << '\n';
            return 1;
        }
        for (int to = 0; to < count; ++to) {
            const auto path = navigation::findRoute(from, to);
            const auto destination = navigation::findRoute(to, to);
            if (!path.found() || !destination.found() ||
                !std::isfinite(path.length) || path.length < 0.f ||
                length(path.points.front() - origin.points.front()) > .001f ||
                length(path.points.back() - destination.points.front()) > .001f) {
                std::cerr << "Disconnected/invalid route: " << from << " -> " << to << '\n';
                return 1;
            }
            float measured = 0.f;
            for (std::size_t i = 0; i < path.points.size(); ++i) {
                const auto p = path.points[i];
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
                    std::cerr << "Non-finite route point\n";
                    return 1;
                }
                if (i) measured += length(p - path.points[i - 1]);
            }
            if (std::abs(measured - path.length) > .001f + path.length * .0001f) {
                std::cerr << "Invalid route length\n";
                return 1;
            }
            ++checked;
        }
    }
    if (navigation::findRoute(-1, 0).found() || navigation::findRoute(0, count).found()) {
        std::cerr << "Out-of-range landmark accepted\n";
        return 1;
    }
    std::cout << "62 landmarks connected; " << checked
              << " directed routes verified (including self routes).\n";
}
