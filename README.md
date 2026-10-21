# is_slam

Meta-package containing three SLAM utility packages for RoboCup Rescue compliance:

| Package | Description |
|:--------|:------------|
| **is_geotiff** | Saves occupancy grid maps, robot trajectory, and objects of interest to GeoTiff images |
| **is_map_tools** | Header-only library for OccupancyGridMap access (transforms, distance, frontiers) |
| **is_nav_msgs** | Custom ROS 2 messages (`ObjectsOfInterest`) and services (`GetDistanceToObstacle`, `GetSearchPosition`, etc.) |

## Building

```bash
colcon build --packages-select is_geotiff is_map_tools is_nav_msgs
```

## Usage in Rese.Q

- **Autonomy**: `autonomy_coordinator` uses `is_map_tools` for frontier detection and `is_nav_msgs` services
- **Mapping**: `geotiff_node` saves competition-compliant maps after exploration
- **Simulation**: Launched via `reseq_sim/launch/mk2.launch.py` with `autonomy:=true`

## Documentation

Refer to [[PKG] is_slam](https://docs.teamisaac.it/doc/pkg-is_slam-2kIUeE0Pg6) for detailed documentation.