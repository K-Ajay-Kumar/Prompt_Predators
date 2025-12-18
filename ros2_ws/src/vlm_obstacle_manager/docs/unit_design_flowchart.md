# vlm_obstacle_manager Unit Design Flowchart

```mermaid
flowchart TD
    A[Receive RGB Image] --> B[Run YOLO Detection]
    B --> C[Parse Detections]
    C --> D[Publish JSON ACK]
    C --> E[Publish Visualization Image]
    C --> F[Publish Markers]
    D --> G[Wait for next image]
    E --> G
    F --> G
    G --> A
```

- Subscribes: `/camera/color/image_raw`
- Publishes: `/vlm_obstacle_manager/ack`, `/vlm/image_output`, `/vlm/markers`, `/vlm/obstacles_json`

---
See `unit_design.md` for details.