# sensor_sim Package Documentation

## Purpose
Simulates a RealSense camera, publishing RGB and depth images (from video, static image, or procedural generation) and camera info for downstream processing in the pipeline.

## Inputs
- `video_path` (parameter): Path to a video file for RGB frames (optional)
- `image_path` (parameter): Path to a static image for RGB (optional)
- Procedurally generated images if neither is set

## Outputs
- `/camera/color/image_raw` (sensor_msgs/Image): RGB image
- `/camera/depth/image_rect_raw` (sensor_msgs/Image): Depth image
- `/camera/color/camera_info` (sensor_msgs/CameraInfo): Camera calibration info

## Node Topics
- Publishes: `/camera/color/image_raw`, `/camera/depth/image_rect_raw`, `/camera/color/camera_info`
- Subscribes: `/depth_estimator/ack` (for acknowledgements)

## Parameters
- `width`, `height`, `fps`, `max_depth_mm`, `scene_seed`, `video_path`, `image_path`

## Unit Design
- **Class:** `RealSenseSimNode`
  - **Methods:**
    - `__init__`: Loads parameters, sets up publishers/subscribers, initializes video/image/procedural mode
    - `_on_timer`: Publishes images at set FPS
    - `_synthesize_depth_from_rgb`, `_generate_color_image`, `_generate_depth_image`: Image generation helpers
    - `_on_ack`: Receives and logs acknowledgements

## Data Flow
- Loads video/image or generates images
- Publishes RGB, depth, and camera info at specified FPS
- Receives ACKs for traceability

---
See the overall docs for system integration and launch details.