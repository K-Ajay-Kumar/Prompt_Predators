# mobility_controller Package Documentation

## Purpose
Receives obstacle information from vlm_obstacle_manager and makes movement decisions (stop, turn, move forward) to mimic humanoid robot navigation.

## Inputs
- `/vlm_obstacle_manager/ack` (std_msgs/String, JSON): Detected obstacles per frame
- `/cmd_vel` (geometry_msgs/Twist): Commanded velocities (for logging/ack)

## Outputs
- `/cmd_vel` (geometry_msgs/Twist): Movement commands (forward, turn)
- `/mobility_controller/ack` (std_msgs/String): Acknowledgements and status

## Node Topics
- Subscribes: `/vlm_obstacle_manager/ack`, `/cmd_vel`
- Publishes: `/cmd_vel`, `/mobility_controller/ack`

## Parameters
- None (logic is hardcoded for now)

## Unit Design
- **Class:** `MobilityControllerNode`
  - **Methods:**
    - `__init__`: Sets up subscriptions and publishers
    - `_on_ack`: Parses obstacle info, decides movement, publishes commands and logs
    - `_on_cmd`: Logs and acknowledges received commands

## Data Flow
- Receives obstacle info (JSON)
- If obstacle in center, stops/turns; else moves forward
- Publishes movement command and logs status

---
See the overall docs for system integration and launch details.