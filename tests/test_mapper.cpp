#include "maze_mapper/occupancy_mapper.hpp"

#include <cassert>
#include <iostream>

int main() {
    using namespace maze_mapper;
    OccupancyGridMapper mapper(100, 100, 0.05);

    std::vector<LaserRay> rays = {
        {0.0, 1.0, true},
        {1.5707963, 1.5, true},
    };
    for (int k = 0; k < 4; ++k) {
        mapper.integrate_scan(Pose2D{0.0, 0.0, 0.0}, rays);
    }

    const auto [ox, oy] = mapper.world_to_grid(1.0, 0.0);
    const auto [fx, fy] = mapper.world_to_grid(0.5, 0.0);
    assert(mapper.probability(ox, oy) > 0.85);
    assert(mapper.probability(fx, fy) < 0.25);
    assert(mapper.occupied_cell_count() >= 2);
    assert(mapper.free_cell_count() >= 20);
    std::cout << "[PASS] Log-odds occupancy mapper verified (occ_p="
              << mapper.probability(ox, oy) << ", free_p=" << mapper.probability(fx, fy) << ")\n";
    return 0;
}
