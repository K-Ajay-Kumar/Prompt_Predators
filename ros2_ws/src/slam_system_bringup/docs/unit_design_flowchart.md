```mermaid
flowchart TD
    A[Start bringup.launch.py] --> B[Launch sensor_sim]
    B --> C[Launch depth_estimator]
    C --> D[Launch perception_stack]
    D --> E[Launch slam_sim]
    E --> F[Launch vlm_obstacle_manager]
    F --> G[Launch mobility_controller]
    G --> H[Optionally launch RViz]
```

- All nodes are launched with parameters from their respective config files.
- RViz can be started automatically or manually for visualization.
