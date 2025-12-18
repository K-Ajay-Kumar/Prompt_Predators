# ROS2 Perception & Mobility System

## Overview

This project simulates a full robot perception and navigation pipeline using ROS2, YOLO object detection, depth estimation, and autonomous mobility control. It is designed for traceability, modularity, and real-time visualization.

## How to Build & Run

1. **Install dependencies** (ROS2, Python packages, Ultralytics YOLO, OpenCV, etc.)
2. **Build the workspace:**
   ```
   cd ros2_ws
   colcon build --symlink-install
   source install/setup.bash
   ```
3. **Launch the system:**
   ```
   ros2 launch slam_system_bringup bringup_rviz.launch.py
   ```

   This launches all nodes and RViz for visualization.

## Inputs

- Video or image for simulation: set in `sensor_sim/config/sensor_params.yaml`
- All other parameters: see each package's `config/` folder

## Outputs

- Real-time RViz visualization (images, map, point cloud, obstacles)
- Per-frame detection JSONs in `outputs/json_frames/`
- Log files in `.ros/log/`

## Documentation

- **Overall system:** See `docs/system_architecture.md`
- **Per-package details:** See each package's `docs/unit_design.md`
  - `src/sensor_sim/docs/unit_design.md`
  - `src/depth_estimator/docs/unit_design.md`
  - `src/perception_stack/docs/unit_design.md`
  - `src/vlm_obstacle_manager/docs/unit_design.md`
  - `src/mobility_controller/docs/unit_design.md`

## Troubleshooting

- If you change code, always rebuild and source the workspace before relaunching.
- For package-specific issues, refer to the relevant docs in each package's `docs/` folder.

---

For further clarifications, see the documentation in the corresponding package or the overall system docs.
