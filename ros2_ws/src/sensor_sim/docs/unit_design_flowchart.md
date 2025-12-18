# sensor_sim Unit Design Flowchart

```mermaid
flowchart TD
    A[Start] --> B{video_path or image_path set?}
    B -- Yes: video --> C[Read frame from video]
    B -- Yes: image --> D[Read static image]
    B -- No --> E[Generate procedural image]
    C & D & E --> F[Generate depth image]
    F --> G[Publish RGB, Depth, CameraInfo]
    G --> H[Wait for next timer tick]
    H --> B
```

- Publishes: `/camera/color/image_raw`, `/camera/depth/image_rect_raw`, `/camera/color/camera_info`
- Subscribes: `/depth_estimator/ack`

---
See `unit_design.md` for details.