# perception_stack Unit Design Flowchart

```mermaid
flowchart TD
    A[Receive Refined Depth] --> B[Build Occupancy Grid]
    B --> C[Extract Obstacles]
    C --> D[Create Visualization]
    D --> E[Publish Results]
    E --> F[Publish ACK]
    F --> A
```

- Subscribes: `/perception/depth_refined`
- Publishes: `/perception/image_output`, `/perception/obstacles`, `/perception/occupancy_grid`, `/perception/markers`, `/perception/ack`

---
See `unit_design.md` for details.