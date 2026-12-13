#include "maze_mapper/occupancy_mapper.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

namespace {
struct Segment { double x1, y1, x2, y2; };

bool ray_segment_hit(double ox, double oy, double dx, double dy, const Segment& s, double& t_out) {
    const double sx = s.x2 - s.x1, sy = s.y2 - s.y1;
    const double denom = dx * sy - dy * sx;
    if (std::fabs(denom) < 1e-9) return false;
    const double qx = s.x1 - ox, qy = s.y1 - oy;
    const double t = (qx * sy - qy * sx) / denom;
    const double u = (qx * dy - qy * dx) / denom;
    if (t > 0.0 && u >= 0.0 && u <= 1.0) {
        t_out = t;
        return true;
    }
    return false;
}
}  // namespace

int main() {
    using namespace maze_mapper;
    const std::vector<Segment> walls = {
        {-2.0, -2.0,  2.0, -2.0}, { 2.0, -2.0,  2.0,  2.0},
        { 2.0,  2.0, -2.0,  2.0}, {-2.0,  2.0, -2.0, -2.0},
        {-2.0,  0.0,  0.6,  0.0}, { 0.4, -2.0,  0.4,  1.0},
        {-0.8,  1.0,  1.2,  1.0},
    };

    const std::vector<Pose2D> path = {
        {-1.4, -1.4, 0.0}, {-0.5, -1.4, 0.0}, {-0.2, -0.7, 1.57},
        { 1.2, -1.2, 1.57}, { 1.2,  0.2, 1.57}, { 1.2,  1.5, 3.14},
        { 0.0,  1.5, 3.14}, {-1.3,  1.5, -1.57}, {-1.3,  0.6, 0.0},
    };

    OccupancyGridMapper mapper(100, 100, 0.05);
    const int n_rays = 180;
    const double max_range = 3.5;

    for (const auto& p : path) {
        std::vector<LaserRay> scan;
        scan.reserve(n_rays);
        for (int i = 0; i < n_rays; ++i) {
            const double rel_ang = -3.14159265 + (2.0 * 3.14159265 * i) / n_rays;
            const double ang = p.theta + rel_ang;
            const double dx = std::cos(ang), dy = std::sin(ang);
            double best_t = max_range;
            bool hit = false;
            for (const auto& w : walls) {
                double t = 0.0;
                if (ray_segment_hit(p.x, p.y, dx, dy, w, t) && t < best_t) {
                    best_t = t;
                    hit = true;
                }
            }
            scan.push_back({rel_ang, best_t, hit});
        }
        mapper.integrate_scan(p, scan);
    }

    std::cerr << "Occupied cells=" << mapper.occupied_cell_count()
              << ", Free cells=" << mapper.free_cell_count() << "\n";
    for (int y = 0; y < mapper.height(); ++y) {
        for (int x = 0; x < mapper.width(); ++x) {
            if (x > 0) std::cout << ",";
            std::cout << std::fixed << std::setprecision(3) << mapper.probability(x, y);
        }
        std::cout << "\n";
    }
    return 0;
}
