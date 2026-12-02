#pragma once
/**
 * Obstacles on the ground for SITL (test/SITL only): boxes (a car, a crate, a
 * roof) and vertical cylinders (a tree trunk, a pole, a rock), placed with the
 * bridge's "obstacle" command. The multicopter physics lands ON them (touchdown
 * at the top of whatever is under its legs), so a landing that ignores them ends
 * up sitting on a car; scenarios check where it touched down.
 *
 * The vision safe-landing companion in ros2/autopilot_sim (safe_landing.py) keeps
 * the same list and ray-casts its simulated depth camera against it.
 */
#include <algorithm>
#include <cmath>
#include <vector>

namespace autopilot {
namespace sim {

struct Obstacle {
    enum class Kind { BOX, CYLINDER } kind{Kind::BOX};
    double n{0}, e{0};               // centre, m (NED from the simulated home)
    double half_n{0}, half_e{0};     // box half sizes
    double radius{0};                // cylinder radius
    double height{0};                // top above the ground, m
};

struct Terrain {
    std::vector<Obstacle> obstacles;

    /** Ground height at (n, e): the top of the tallest obstacle within `footprint` m of the point. */
    double height(double n, double e, double footprint = 0.0) const {
        double h = 0.0;
        for (const auto& o : obstacles) {
            double d;   // distance from the point to the obstacle's outline (0 inside)
            if (o.kind == Obstacle::Kind::BOX) {
                const double dn = std::max(0.0, std::fabs(n - o.n) - o.half_n);
                const double de = std::max(0.0, std::fabs(e - o.e) - o.half_e);
                d = std::hypot(dn, de);
            } else {
                d = std::max(0.0, std::hypot(n - o.n, e - o.e) - o.radius);
            }
            if (d <= footprint) h = std::max(h, o.height);
        }
        return h;
    }
    bool empty() const { return obstacles.empty(); }
};

} // namespace sim
} // namespace autopilot
