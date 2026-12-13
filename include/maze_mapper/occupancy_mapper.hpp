#ifndef MAZE_MAPPER_OCCUPANCY_MAPPER_HPP
#define MAZE_MAPPER_OCCUPANCY_MAPPER_HPP

#include <cstddef>
#include <utility>
#include <vector>

namespace maze_mapper {

struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

struct LaserRay {
    double angle_rad = 0.0;
    double range_m = 0.0;
    bool hit_obstacle = true;
};

class OccupancyGridMapper {
public:
    OccupancyGridMapper(int width_cells, int height_cells, double resolution_m = 0.05);

    std::pair<int, int> world_to_grid(double wx, double wy) const;
    bool in_bounds(int gx, int gy) const;
    void integrate_scan(const Pose2D& pose, const std::vector<LaserRay>& rays);

    double probability(int gx, int gy) const;
    int width() const { return width_; }
    int height() const { return height_; }
    double resolution() const { return res_; }

    std::size_t occupied_cell_count(double thresh = 0.65) const;
    std::size_t free_cell_count(double thresh = 0.35) const;

private:
    int width_;
    int height_;
    double res_;
    double l_occ_ = 0.85;
    double l_free_ = -0.40;
    double l_min_ = -4.0;
    double l_max_ = 4.0;
    std::vector<double> log_odds_;

    void update_cell(int gx, int gy, double delta);
};

}  // namespace maze_mapper

#endif  // MAZE_MAPPER_OCCUPANCY_MAPPER_HPP
