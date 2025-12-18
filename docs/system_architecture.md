# System Architecture Documentation

## Overview
This project is a modular ROS2-based pipeline for simulated robot perception and navigation using YOLO object detection, depth estimation, and autonomous mobility control. The system is designed for traceability, extensibility, and real-time visualization.

## Node Graph & Data Flow
```
[sensor_sim] --(RGB, Depth)--> [depth_estimator] --(Refined Depth)--> [perception_stack] --(Obstacles, Viz)--> [vlm_obstacle_manager] --(Obstacle Info)--> [mobility_controller]
```

- **sensor_sim**: Publishes simulated camera data (RGB, depth, camera info)
- **depth_estimator**: Refines depth images
- **perception_stack**: Builds occupancy grid, extracts obstacles, creates visualization
- **vlm_obstacle_manager**: Runs YOLO, publishes detected obstacles (JSON)
- **mobility_controller**: Makes movement decisions based on obstacles

## Topics
- `/camera/color/image_raw`, `/camera/depth/image_rect_raw`, `/camera/color/camera_info`
- `/perception/depth_refined`, `/perception/obstacles`, `/perception/image_output`, `/perception/markers`, `/perception/occupancy_grid`
- `/vlm_obstacle_manager/ack`, `/vlm/image_output`, `/vlm/markers`, `/vlm/obstacles_json`
- `/cmd_vel`, `/mobility_controller/ack`

## Launch Structure
- All nodes are launched via a single launch file (e.g., `bringup_rviz.launch.py`)
- RViz is used for real-time visualization (2D/3D, point cloud, map, obstacles)

## Integration Points
- Each node publishes ACKs for traceability
- YOLO detection results are passed as JSON to the mobility controller
- All configuration is via YAML files in each package's config/

## Extensibility
- Add new perception or control nodes by subscribing/publishing to the appropriate topics
- Swap YOLO models or retrain for new object classes
- Adjust danger zone logic in mobility_controller for different robot behaviors

---
See each package's docs/ folder for detailed unit design and API.