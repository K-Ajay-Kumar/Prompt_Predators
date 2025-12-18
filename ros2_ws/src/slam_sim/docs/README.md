# SLAM Simulation with Depth Images

This project now supports 2D SLAM mapping using simulated depth images from `sensor_sim` and `depth_estimator`.

## New Components

- **depthimage_to_laserscan**: Converts depth images to 2D laser scans for SLAM.
- **slam_toolbox**: Performs 2D SLAM using the generated laser scans.

## Data Flow

- `sensor_sim` → `depth_estimator` → `depthimage_to_laserscan` → `slam_toolbox` → RViz

## Topics

- `/camera/depth/image_rect_raw` or `/perception/depth_refined`: Depth image
- `/scan`: 2D laser scan (for SLAM)
- `/map`: Occupancy grid map

## Notes

- The system works entirely with simulated data—no hardware required.
- See `docs/system_design.dot` for updated architecture.
