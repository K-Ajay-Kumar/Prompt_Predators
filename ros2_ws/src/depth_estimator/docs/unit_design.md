# depth_estimator Package Documentation

## Purpose
Refines and processes depth images from the simulated camera, providing improved depth data for perception and navigation.

## Inputs
- `/camera/depth/image_rect_raw` (sensor_msgs/Image): Raw depth image from sensor_sim
- `/camera/color/image_raw` (sensor_msgs/Image): RGB image (for context or enhancement)
- `/camera/color/camera_info` (sensor_msgs/CameraInfo): Camera info

## Outputs
- `/perception/depth_refined` (sensor_msgs/Image): Refined depth image
- `/depth_estimator/ack` (std_msgs/String): Acknowledgement/status

## Node Topics
- Subscribes: `/camera/depth/image_rect_raw`, `/camera/color/image_raw`, `/camera/color/camera_info`
- Publishes: `/perception/depth_refined`, `/depth_estimator/ack`

## Parameters
- (See config/depth_params.yaml for tunable parameters)

## Unit Design
- **Class:** `DepthEstimatorNode`
  - **Methods:**
    - `__init__`: Sets up subscriptions, publishers, and parameters
    - `_on_depth_image`: Handles incoming depth images, refines them
    - `_on_color_image`, `_on_camera_info`: Store context
    - `_publish_ack`: Publishes status/acknowledgement

## Data Flow
- Receives depth (and optionally color) images
- Refines depth using filtering/processing
- Publishes improved depth and ACKs

---
See the overall docs for system integration and launch details.