# Overall System Flowchart

```mermaid
flowchart TD
    A[sensor_sim] -->|RGB,Depth| B[depth_estimator]
    B -->|RefinedDepth| C[perception_stack]
    C -->|Obstacles| D[vlm_obstacle_manager]
    C -->|Viz| D
    D -->|ObstacleACK| E[mobility_controller]
    E -->|cmd_vel| F[RobotSim]
    D -->|VizImg| G[RViz]
    D -->|Markers| G
    C -->|OccupancyGrid| G
    B -->|ACK| A
    C -->|ACK| B
    D -->|ACK| C
    E -->|ACK| D
```

- All nodes publish/subscribe as shown
- RViz visualizes images, map, point cloud, and markers

---
See `system_architecture.md` for details.