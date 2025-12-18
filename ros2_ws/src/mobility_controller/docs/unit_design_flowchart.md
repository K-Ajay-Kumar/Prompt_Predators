# mobility_controller Unit Design Flowchart

```mermaid
flowchart TD
    A[Receive Obstacle JSON ACK] --> B{Obstacle in Center?}
    B -- Yes --> C[Stop/Turn, Publish cmd_vel]
    B -- No --> D[Move Forward, Publish cmd_vel]
    C & D --> E[Publish ACK]
    E --> F[Wait for next ACK]
    F --> A
```

- Subscribes: `/vlm_obstacle_manager/ack`, `/cmd_vel`
- Publishes: `/cmd_vel`, `/mobility_controller/ack`

---
See `unit_design.md` for details.