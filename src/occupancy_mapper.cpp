#include "maze_mapper/occupancy_mapper.hpp"

#include <algorithm>
#include <cmath>

namespace maze_mapper {

OccupancyGridMapper::OccupancyGridMapper(int width_cells, int height_cells, double resolution_m)
    : width_(width_cells),
      height_(height_cells),
      res_(resolution_m),
      log_odds_(static_cast<std::size_t>(width_cells * height_cells), 0.0) {}

std::pair<int, int> OccupancyGridMapper::world_to_grid(double wx, double wy) const {
    const int gx = (width_ / 2) + static_cast<int>(std::floor(wx / res_));
    const int gy = (height_ / 2) - static_cast<int>(std::floor(wy / res_));
    return {gx, gy};
}

bool OccupancyGridMapper::in_bounds(int gx, int gy) const {
    return gx >= 0 && gx < width_ && gy >= 0 && gy < height_;
}

void OccupancyGridMapper::update_cell(int gx, int gy, double delta) {
    if (!in_bounds(gx, gy)) return;
    double& v = log_odds_[static_cast<std::size_t>(gy * width_ + gx)];
    v = std::clamp(v + delta, l_min_, l_max_);
}

void OccupancyGridMapper::integrate_scan(const Pose2D& pose, const std::vector<LaserRay>& rays) {
    const auto [x0, y0] = world_to_grid(pose.x, pose.y);
    for (const auto& ray : rays) {
        if (!std::isfinite(ray.range_m) || ray.range_m <= 0.0) continue;
        const double ang = pose.theta + ray.angle_rad;
        const double ex = pose.x + ray.range_m * std::cos(ang);
        const double ey = pose.y + ray.range_m * std::sin(ang);
        const auto [x1, y1] = world_to_grid(ex, ey);

        // Bresenham line traversal for free-space carving
        int cx = x0, cy = y0;
        const int dx = std::abs(x1 - x0), sx = (x0 < x1) ? 1 : -1;
        const int dy = -std::abs(y1 - y0), sy = (y0 < y1) ? 1 : -1;
        int err = dx + dy;
        while (cx != x1 || cy != y1) {
            update_cell(cx, cy, l_free_);
            const int e2 = 2 * err;
            if (e2 >= dy) { err += dy; cx += sx; }
            if (e2 <= dx) { err += dx; cy += sy; }
        }
        if (ray.hit_obstacle) {
            update_cell(x1, y1, l_occ_);
        }
    }
}

double OccupancyGridMapper::probability(int gx, int gy) const {
    if (!in_bounds(gx, gy)) return 0.5;
    const double l = log_odds_[static_cast<std::size_t>(gy * width_ + gx)];
    return 1.0 - 1.0 / (1.0 + std::exp(l));
}

std::size_t OccupancyGridMapper::occupied_cell_count(double thresh) const {
    std::size_t cnt = 0;
    for (int y = 0; y < height_; ++y)
        for (int x = 0; x < width_; ++x)
            if (probability(x, y) >= thresh) ++cnt;
    return cnt;
}

std::size_t OccupancyGridMapper::free_cell_count(double thresh) const {
    std::size_t cnt = 0;
    for (int y = 0; y < height_; ++y)
        for (int x = 0; x < width_; ++x)
            if (probability(x, y) <= thresh) ++cnt;
    return cnt;
}

}  // namespace maze_mapper
