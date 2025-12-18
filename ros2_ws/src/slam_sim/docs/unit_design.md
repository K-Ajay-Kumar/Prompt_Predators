# slam_sim Package Documentation

## Purpose
Simulates SLAM (Simultaneous Localization and Mapping) using depth-to-laserscan conversion and SLAM Toolbox for 2D mapping and localization.

## Inputs
- `/camera/depth/image_rect_raw` (sensor_msgs/Image): Depth image from sensor_sim
- `/scan` (sensor_msgs/LaserScan): Laser scan generated from depth image

## Outputs
- `/map` (nav_msgs/OccupancyGrid): 2D map
- `/slam_toolbox/pose` (geometry_msgs/Pose): Robot pose estimate

## Node Topics
- Subscribes: `/scan` (from depthimage_to_laserscan)
- Publishes: `/map`, `/slam_toolbox/pose`

## Parameters
- See `config/slam_params.yaml` and SLAM Toolbox documentation for tunable parameters

## Unit Design

```mermaid
flowchart TD
    A[Depth Image<br>/camera/depth/image_rect_raw] --> B[depthimage_to_laserscan]
    B --> C[SLAM Toolbox<br>sync_slam_toolbox_node]
    C --> D[Map<br>/map]
    C --> E[Pose<br>/slam_toolbox/pose]
```

- **depthimage_to_laserscan**: Converts depth image to 2D laser scan
- **SLAM Toolbox**: Consumes scan, builds map, estimates pose

## Data Flow
- Receives depth image
- Converts to scan, runs SLAM, publishes map and pose

---
See the overall docs for system integration and launch details.