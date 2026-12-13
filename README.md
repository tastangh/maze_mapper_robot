# Maze Mapper Robot (C++17 Log-Odds Mapper + ROS)

![C++17](https://img.shields.io/badge/Language-C%2B%2B17%20(-Wall%20-Werror)-00599C)
![ROS](https://img.shields.io/badge/ROS-2D%20LiDAR%20Mapping-005A9C)
![CI](https://github.com/tastangh/maze_mapper_robot/actions/workflows/ci.yml/badge.svg)
![License](https://img.shields.io/badge/License-Unlicensed-lightgrey)

2D LiDAR maze occupancy-grid mapper for autonomous mobile robots. Isolates the pure C++17 log-odds occupancy grid engine (`include/maze_mapper/occupancy_mapper.hpp`, `src/occupancy_mapper.cpp`) — featuring Bresenham free-space ray carving, clamped log-odds Bayesian updates (`l_occ = +0.85`, `l_free = -0.40`), and `0.05 m/cell` coordinate projection — alongside the original ROS1 TurtleBot3 mapping and solver package preserved under `ros/solve_maze/`.

## Visual Proof

### C++17 Log-Odds Occupancy Grid Output (`100x100` Grid, `0.05 m/cell`, `9` Scan Poses)
![Log-Odds Maze Map](docs/assets/log-odds-maze-map.png)

### ROS1 Autonomous TurtleBot3 Mapped Maze Output
![RViz Mapped Maze](docs/assets/rviz-mapped-maze.png)

## System Architecture

```mermaid
flowchart LR
    A["Robot Pose (x, y, theta)<br/>+ 2D LaserScan Rays"] --> B["world_to_grid<br/>0.05 m/cell Projection"]
    B --> C["Bresenham Ray Traversal<br/>Free-Space Log-Odds Carving"]
    C --> D["Endpoint Update<br/>Clamped Log-Odds [-4.0, +4.0]"]
    D --> E["Occupancy Probability Grid<br/>Standalone CLI / ROS Node"]
```

## Repository Structure

```text
.
├── .github/workflows/ci.yml
├── docs/assets/
│   ├── log-odds-maze-map.png
│   └── rviz-mapped-maze.png
├── include/maze_mapper/
│   └── occupancy_mapper.hpp
├── ros/solve_maze/
│   ├── launch/solver_mapper.launch
│   ├── src/mapper.cpp
│   ├── src/solver.cpp
│   ├── CMakeLists.txt
│   └── package.xml
├── src/
│   ├── demo_main.cpp
│   └── occupancy_mapper.cpp
├── tests/
│   └── test_mapper.cpp
├── Makefile
└── README.md
```

## Quick Start

```bash
# Build standalone C++17 log-odds mapper and run unit tests
make all
make test

# Run 9-pose 180-ray synthetic maze mapping demo
./build/mapper_demo > /dev/null

# Clean build artifacts
make clean
```

## Verified Results & Benchmarks

- **Unit Test (`tests/test_mapper.cpp`):** After 4 repeated scans, obstacle hit cell converges to `P(occ) = 0.9677` and interior free-space cell converges to `P(occ) = 0.1680`.
- **9-Pose Maze Demo (`180` rays/scan, `0.05 m/cell`):** Reconstructs `489` occupied wall cells (`P >= 0.65`) and `5,631` free corridor cells (`P <= 0.35`).

## Limitations

- **Known Odometry Pose Assumption:** Occupancy mapping assumes accurate robot poses `(x, y, theta)`; scan-matching or loop-closure SLAM (e.g., GMapping/Cartographer) is required to correct wheel-odometry drift over long trajectories.

## License

No `LICENSE` file is currently present in this repository. All rights remain with the author unless an open-source license is added.
