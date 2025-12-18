# vlm_obstacle_manager Package Documentation

## Purpose
Runs YOLO-based object detection on incoming images, publishes detected obstacles, and provides obstacle information to the mobility controller for navigation decisions.

## Inputs
- `/camera/color/image_raw` (sensor_msgs/Image): RGB image from sensor_sim

## Outputs
- `/vlm_obstacle_manager/ack` (std_msgs/String, JSON): Detected obstacles per frame (type, x, y, confidence)
- `/vlm/image_output` (sensor_msgs/Image): Visualization image with detections
- `/vlm/markers` (visualization_msgs/MarkerArray): Visualization markers
- `/vlm/obstacles_json` (std_msgs/String): JSON summary of obstacles

## Node Topics
- Subscribes: `/camera/color/image_raw`
- Publishes: `/vlm_obstacle_manager/ack`, `/vlm/image_output`, `/vlm/markers`, `/vlm/obstacles_json`

## Parameters
- `vlm_enable`, `vlm_provider`, `vlm_model`, `yolo_conf_threshold`, `yolo_iou_threshold`, etc. (see config/vlm_params.yaml)

## Unit Design
- **Class:** `VLMObstacleNode`
  - **Methods:**
    - `__init__`: Loads YOLO, sets up publishers/subscribers, parameters
    - `_on_image`: Runs detection, publishes JSON ACK with obstacles
    - `_detect_full_frame`: Runs YOLO, parses results
    - `_resolve_class_names_from_model`: Handles class name mapping

## Data Flow
- Receives RGB image
- Runs YOLO detection
- Publishes detected obstacles (JSON) and visualization
- Mobility controller uses JSON ACK for navigation

---
See the overall docs for system integration and launch details.