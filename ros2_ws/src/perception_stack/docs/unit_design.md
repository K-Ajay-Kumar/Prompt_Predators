# perception_stack Package Documentation

## Purpose
Processes refined depth images to build occupancy grids, extract obstacles, and generate visualization data for navigation and monitoring.

## Inputs
- `/perception/depth_refined` (sensor_msgs/Image): Refined depth image from depth_estimator

## Outputs
- `/perception/image_output` (sensor_msgs/Image): Visualization image
- `/perception/obstacles` (geometry_msgs/PoseArray): Obstacle positions
- `/perception/occupancy_grid` (nav_msgs/OccupancyGrid): Occupancy grid
- `/perception/markers` (visualization_msgs/MarkerArray): Visualization markers
- `/perception/ack` (std_msgs/String): Acknowledgement/status

## Node Topics
- Subscribes: `/perception/depth_refined`
- Publishes: `/perception/image_output`, `/perception/obstacles`, `/perception/occupancy_grid`, `/perception/markers`, `/perception/ack`

## Parameters
- (See config/perception_params.yaml for tunable parameters)

## Unit Design
- **Class:** `PerceptionNode`
  - **Methods:**
    - `__init__`: Sets up subscriptions, publishers, and parameters
    - `_on_depth_image`: Processes depth to extract obstacles and occupancy grid
    - `_publish_ack`: Publishes status/acknowledgement

## Data Flow
- Receives refined depth
- Builds occupancy grid, extracts obstacles, creates visualization
- Publishes results and ACKs

---
See the overall docs for system integration and launch details.