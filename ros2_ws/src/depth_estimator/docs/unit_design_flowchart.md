# depth_estimator Unit Design Flowchart

```mermaid
flowchart TD
    A[Receive Depth Image] --> B[Refine Depth]
    B --> C[Publish Refined Depth]
    C --> D[Publish ACK]
    D --> E[Wait for next image]
    E --> A
```

- Subscribes: `/camera/depth/image_rect_raw`, `/camera/color/image_raw`, `/camera/color/camera_info`
- Publishes: `/perception/depth_refined`, `/depth_estimator/ack`

---
See `unit_design.md` for details.