# SLAM Simulation Documentation

## Overview

This system simulates a full SLAM pipeline using only simulated RGB and depth images. It includes:

- sensor_sim: Simulated RGB and depth image publisher
- depth_estimator: Refines depth images
- depthimage_to_laserscan: Converts depth images to 2D laser scans
- slam_toolbox: 2D SLAM and mapping
- RViz: Visualization

## Data Flow

See `docs/system_design.dot` for a diagram.

## Launch Sequenceaunch the main bringup:

1. - `ros2 launch slam_system_bringup bringup.launch.py`
2. Launch depth-to-laserscan:
   - `ros2 launch slam_system_bringup depth_to_scan.launch.py`
3. Launch SLAM Toolbox:
   - `ros2 launch slam_system_bringup slam_toolbox_sim.launch.py`
4. Visualize in RViz:
   - `rviz2 -d rviz_image_all.rviz`

## Requirements

- ROS 2 Humble
- Packages: `depthimage_to_laserscan`, `slam_toolbox`

## Notes

- No hardware required. All data is simulated.
- The system is modular and can be extended for real sensors.
