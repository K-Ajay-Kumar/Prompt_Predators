#!/usr/bin/env python3
# Modified vlm_obstacle_node.py — YOLO-run integration + robust class name handling.
# Based on original vlm_obstacle_node.py and yolo_run_per_frame_json.py improvements.
# References: original node and working yolo_run code. :contentReference[oaicite:2]{index=2} :contentReference[oaicite:3]{index=3}

import json
import math
import os
import time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Twist
from std_msgs.msg import String
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray
import cv2

# YOLO availability
YOLO_AVAILABLE = False
try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except Exception:
    YOLO_AVAILABLE = False

FALLBACK_CATEGORIES = ['box', 'chair', 'cone', 'barrel', 'crate']


def _to_cpu_numpy(tensor):
    try:
        return tensor.cpu().numpy()
    except Exception:
        return np.array(tensor)


class VLMObstacleNode(Node):
    def __init__(self):
        super().__init__('vlm_obstacle_node')
        self.image_pub = self.create_publisher(Image, '/vlm/image_output', 10)
        self.get_logger().info('[vlm_obstacle_manager] Initializing VLMObstacleNode...')
        # Parameters
        default_enable = os.getenv('VLM_ENABLE', 'true').lower() in ['1', 'true', 'yes']
        default_provider = os.getenv('VLM_PROVIDER', 'yolo')
        default_model = os.getenv('VLM_MODEL', 'yolo11n.pt')
        self.declare_parameter('vlm_enable', default_enable)
        self.declare_parameter('vlm_provider', default_provider)
        self.declare_parameter('vlm_model', default_model)
        self.declare_parameter('max_crops_per_frame', 8)
        self.declare_parameter('crop_size_px', 96)
        self.declare_parameter('classification_interval_ms', 1000)
        self.declare_parameter('verbose', False)
        self.declare_parameter('strict_mode', False)
        self.declare_parameter('classification_strategy', 'per_crop')
        self.declare_parameter('yolo_conf_threshold', 0.25)
        self.declare_parameter('yolo_iou_threshold', 0.45)
        self.declare_parameter('yolo_use_raw_labels', True)
        self.declare_parameter('yolo_upscale_factor', 2)
        self.declare_parameter('yolo_use_clahe', True)
        self.declare_parameter('yolo_match_radius_px', 40)

        self.vlm_enable = bool(self.get_parameter('vlm_enable').value)
        self.vlm_provider = str(self.get_parameter('vlm_provider').value)
        self.vlm_model = str(self.get_parameter('vlm_model').value)
        self.max_crops = int(self.get_parameter('max_crops_per_frame').value)
        self.crop_size = int(self.get_parameter('crop_size_px').value)
        self.interval_ms = int(self.get_parameter('classification_interval_ms').value)
        self.verbose = bool(self.get_parameter('verbose').value)
        self.strict_mode = bool(self.get_parameter('strict_mode').value)
        self.classification_strategy = str(self.get_parameter('classification_strategy').value)
        self.yolo_conf = float(self.get_parameter('yolo_conf_threshold').value)
        self.yolo_iou = float(self.get_parameter('yolo_iou_threshold').value)
        self.yolo_use_raw = bool(self.get_parameter('yolo_use_raw_labels').value)
        self.yolo_upscale = int(self.get_parameter('yolo_upscale_factor').value)
        self.yolo_use_clahe = bool(self.get_parameter('yolo_use_clahe').value)
        self.yolo_match_radius = int(self.get_parameter('yolo_match_radius_px').value)

        if self.vlm_provider not in ['yolo']:
            self.get_logger().warn(f'[vlm_obstacle_manager] Unknown provider {self.vlm_provider}; using stub.')
            self.vlm_provider = 'yolo'
        if self.vlm_enable and self.vlm_provider == 'yolo' and not YOLO_AVAILABLE:
            self.get_logger().warn('[vlm_obstacle_manager] ultralytics package not available; install (pip install ultralytics). Using stub fallback.')

        # Initialize YOLO model if requested
        self.yolo_model = None
        self.class_names = None
        if self.vlm_enable and self.vlm_provider == 'yolo' and YOLO_AVAILABLE:
            try:
                ymodel = self.vlm_model if self.vlm_model else 'yolo11n'
                self.yolo_model = YOLO(ymodel)
                # attempt to resolve class names
                self.class_names = self._resolve_class_names_from_model(self.yolo_model)
                names_count = len(self.class_names) if self.class_names is not None else 'n/a'
                self.get_logger().info(f"[vlm_obstacle_manager] Loaded YOLO model: {ymodel} (names={names_count})")
            except Exception as e:
                self.get_logger().warn(f'[vlm_obstacle_manager] Failed to load YOLO model: {e}')
                self.yolo_model = None

        self.last_image = None
        self.last_classification_time = 0.0
        self.declare_parameter('debug_periodic_detection', True)
        self.declare_parameter('debug_period_s', 1.0)
        self.debug_periodic = bool(self.get_parameter('debug_periodic_detection').value)
        self.debug_period = float(self.get_parameter('debug_period_s').value)
        self._debug_timer = None
        if self.debug_periodic:
            self._debug_timer = self.create_timer(self.debug_period, self._on_debug_timer)

        self.get_logger().info('[vlm_obstacle_manager] Subscriptions and publishers initialized.')

        # Subscriptions / publications
        self.image_sub = self.create_subscription(Image, '/camera/color/image_raw', self._on_image, 10)
        self.obstacles_sub = self.create_subscription(PoseArray, '/perception/obstacles', self._on_obstacles, 10)
        self.report_pub = self.create_publisher(String, '/vlm/obstacles_json', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.vlm_markers_pub = self.create_publisher(MarkerArray, '/vlm/markers', 10)
        self.ack_pub = self.create_publisher(String, '/vlm_obstacle_manager/ack', 10)
        self.ack_sub = self.create_subscription(String, '/mobility_controller/ack', self._on_ack, 10)

        self.goal_x = 5.0
        self.goal_y = 0.0
        self.get_logger().info('VLMObstacleNode initialized (provider=%s, enabled=%s)' % (self.vlm_provider, self.vlm_enable))
        if self.verbose:
            self.get_logger().info(
                'Params: enable=%s provider=%s model=%s max_crops=%d crop_size=%d interval_ms=%d' % (
                    self.vlm_enable, self.vlm_provider, self.vlm_model, self.max_crops, self.crop_size, self.interval_ms
                )
            )

    def _resolve_class_names_from_model(self, model):
        if model is None:
            return None
        names = None
        if hasattr(model, "names") and model.names is not None:
            names = model.names
        else:
            try:
                names = model.model.names
            except Exception:
                names = None
        if names is None:
            return None
        # convert dict -> list if needed
        if isinstance(names, dict):
            max_id = max(int(k) for k in names.keys())
            cls_list = [None] * (max_id + 1)
            for k, v in names.items():
                cls_list[int(k)] = v
            return cls_list
        return list(names)

    def _on_image(self, msg: Image):
        # convert incoming ROS Image (assumed bgr8) into numpy
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
            self.last_image = arr
            self.get_logger().info('[vlm_obstacle_manager] Image processing: pass')
            if self.verbose:
                self.get_logger().info(f"[vlm_obstacle_manager] Image received: {msg.width}x{msg.height} encoding=bgr8")
            # After receiving image, immediately run detection and publish JSON ACK
            dets = self._detect_full_frame()
            obstacles = []
            for d in dets:
                obstacles.append({
                    'type': d.get('type', 'unknown'),
                    'x': float(d.get('cx', 0.0)),
                    'y': float(d.get('cy', 0.0)),
                    'confidence': float(d.get('confidence', 0.0))
                })
            ack = String()
            ack_data = {
                'status': 'pass',
                'obstacles': obstacles
            }
            ack.data = json.dumps(ack_data)
            self.ack_pub.publish(ack)
            self.get_logger().info(f'[vlm_obstacle_manager] JSON ACK sent after image: {ack.data}')
        except Exception as e:
            self.get_logger().warn(f'[vlm_obstacle_manager] Failed to parse image: {e}')
            self.get_logger().info('[vlm_obstacle_manager] Image processing: fail')

    def _on_debug_timer(self):
        if self.last_image is None or self.yolo_model is None:
            return
        dets = self._detect_full_frame()
        if self.verbose:
            self.get_logger().info(f"[vlm_obstacle_manager][DEBUG] Full-frame dets={len(dets)} sample={[d['type'] for d in dets[:5]]}")

    def _pose_to_pixel(self, pose, img_shape):
        h, w, _ = img_shape
        span_x = 5.0
        span_y = 5.0
        px = int((pose.position.x / span_x + 0.5) * w)
        py = int((pose.position.y / span_y + 0.5) * h)
        return max(0, min(w - 1, px)), max(0, min(h - 1, py))

    def _write_classified_json(self, dets):
        out = []
        for d in dets:
            out.append({
                'type': d.get('type', 'unknown'),
                'confidence': d.get('confidence', 0.0),
                'center': {'x': float(d.get('cx', 0.0)), 'y': float(d.get('cy', 0.0))}
            })
        try:
            out_path = os.path.join(os.path.dirname(__file__), 'classified_detections.json')
            with open(out_path, 'w') as f:
                json.dump({'detections': out}, f, indent=2)
        except Exception as e:
            self.get_logger().warn(f"[vlm_obstacle_manager] Failed to write classified_detections.json: {e}")

    def _normalize_obj(self, obj):
        t = obj.get('type', 'unknown')
        conf = float(obj.get('confidence', 0.5))
        return {'type': t, 'confidence': conf}

    def _detect_full_frame(self):
        """
        Robust full-frame detection using Ultralytics YOLO. Returns list of dicts:
          [{'cx':..., 'cy':..., 'type': str, 'confidence': float}, ...]
        Behavior:
          - If boxes are present, use them.
          - If boxes missing but keypoints exist, build bbox from keypoints.
        """
        if not self.vlm_enable or not YOLO_AVAILABLE or self.yolo_model is None or self.last_image is None:
            return []

        img = self.last_image.copy()

        # For visualization: draw detections on a copy
        vis_img = img.copy()

        # Optional CLAHE enhancement
        if self.yolo_use_clahe:
            try:
                lab = cv2.cvtColor(img, cv2.COLOR_BGR2Lab)
                l, a, b = cv2.split(lab)
                clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
                l2 = clahe.apply(l)
                lab2 = cv2.merge((l2, a, b))
                img = cv2.cvtColor(lab2, cv2.COLOR_Lab2BGR)
                vis_img = img.copy()
            except Exception:
                self.get_logger().warn('[vlm_obstacle_manager] CLAHE enhancement failed, using original image.')
                img = self.last_image.copy()
                vis_img = img.copy()

        # Ultralytics expects RGB frames for predict in many builds
        rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

        try:
            preds = self.yolo_model.predict(rgb, conf=self.yolo_conf, iou=self.yolo_iou, verbose=False, max_det=300)
            if not preds:
                if self.verbose:
                    self.get_logger().info("[vlm_obstacle_manager][DEBUG] YOLO returned empty preds list")
                self._write_classified_json([])
                # Publish blank visualization image
                vis_msg = Image()
                vis_msg.header.stamp = self.get_clock().now().to_msg()
                vis_msg.header.frame_id = 'map'
                vis_msg.height = vis_img.shape[0]
                vis_msg.width = vis_img.shape[1]
                vis_msg.encoding = 'bgr8'
                vis_msg.is_bigendian = False
                vis_msg.step = vis_img.shape[1] * 3
                vis_msg.data = vis_img.tobytes()
                self.image_pub.publish(vis_msg)
                return []
            res = preds[0]

            # Try get boxes and keypoints
            boxes = getattr(res, 'boxes', None)
            keypoints = getattr(res, 'keypoints', None)

            # Resolve class names (cached at model load) or attempt now
            class_names = self.class_names
            if class_names is None:
                class_names = self._resolve_class_names_from_model(self.yolo_model)
                self.class_names = class_names

            detections = []

            # If boxes exist and have data -> use them
            if boxes is not None and len(boxes) > 0:
                # Extract arrays safely
                try:
                    xyxy = _to_cpu_numpy(boxes.xyxy)  # shape (N,4)
                except Exception:
                    xyxy = None
                try:
                    confs = _to_cpu_numpy(boxes.conf).ravel().tolist()
                except Exception:
                    confs = []
                try:
                    cls_ids = _to_cpu_numpy(boxes.cls).ravel().tolist()
                except Exception:
                    cls_ids = []

                n = max(len(confs), len(cls_ids), (xyxy.shape[0] if xyxy is not None else 0))
                for i in range(n):
                    x1, y1, x2, y2 = (xyxy[i] if xyxy is not None and i < xyxy.shape[0] else (0, 0, 0, 0))
                    cx = float((x1 + x2) / 2.0)
                    cy = float((y1 + y2) / 2.0)
                    conf = float(confs[i]) if i < len(confs) else 0.0
                    cid = int(cls_ids[i]) if i < len(cls_ids) else -1
                    # readable class_name
                    if class_names and 0 <= cid < len(class_names) and class_names[cid] is not None:
                        class_name = str(class_names[cid])
                    else:
                        class_name = str(cid) if cid >= 0 else "object"
                    if not class_name:
                        class_name = "object"
                    detections.append({'cx': cx, 'cy': cy, 'type': class_name.lower(), 'confidence': conf})
                    # Draw box on vis_img
                    x1i, y1i, x2i, y2i = map(int, [x1, y1, x2, y2])
                    cv2.rectangle(vis_img, (x1i, y1i), (x2i, y2i), (0,255,0), 2)
                    label = f"{class_name}:{conf:.2f}"
                    cv2.putText(vis_img, label, (x1i, max(y1i-5,0)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)

                if self.verbose:
                    self.get_logger().info(f"[vlm_obstacle_manager][DEBUG] YOLO full-frame boxes={len(detections)} sample={(detections[0] if detections else {})}")
                self._write_classified_json(detections)
                # Publish visualization image
                vis_msg = Image()
                vis_msg.header.stamp = self.get_clock().now().to_msg()
                vis_msg.header.frame_id = 'map'
                vis_msg.height = vis_img.shape[0]
                vis_msg.width = vis_img.shape[1]
                vis_msg.encoding = 'bgr8'
                vis_msg.is_bigendian = False
                vis_msg.step = vis_img.shape[1] * 3
                vis_msg.data = vis_img.tobytes()
                self.image_pub.publish(vis_msg)
                return detections

            # If we reach here, no boxes — but maybe keypoints exist (pose models)
            if keypoints is not None:
                # convert keypoints arrays
                try:
                    kp_xy = _to_cpu_numpy(getattr(keypoints, 'xy', keypoints.xy))
                except Exception:
                    try:
                        kp_xy = _to_cpu_numpy(keypoints)
                    except Exception:
                        kp_xy = None
                try:
                    kp_conf = _to_cpu_numpy(getattr(keypoints, 'conf', None)) if hasattr(keypoints, 'conf') else None
                except Exception:
                    kp_conf = None

                if kp_xy is not None:
                    N = kp_xy.shape[0]
                    for i in range(N):
                        pts = []
                        for j in range(kp_xy.shape[1]):
                            x = float(kp_xy[i][j][0])
                            y = float(kp_xy[i][j][1])
                            c = float(kp_conf[i][j]) if (kp_conf is not None) else None
                            pts.append([x, y, c])
                        xs = [p[0] for p in pts]
                        ys = [p[1] for p in pts]
                        x1, y1, x2, y2 = min(xs), min(ys), max(xs), max(ys)
                        conf_values = [p[2] for p in pts if p[2] is not None]
                        mean_conf = float(sum(conf_values) / len(conf_values)) if len(conf_values) > 0 else 1.0
                        # choose class name: prefer first model class if available
                        if class_names and len(class_names) > 0 and class_names[0] is not None:
                            cls_name = class_names[0]
                        else:
                            cls_name = "person"
                        cx = float((x1 + x2) / 2.0)
                        cy = float((y1 + y2) / 2.0)
                        detections.append({'cx': cx, 'cy': cy, 'type': cls_name.lower(), 'confidence': mean_conf})
                    if self.verbose:
                        self.get_logger().info(f"[vlm_obstacle_manager][DEBUG] built {len(detections)} detections from keypoints")
                    self._write_classified_json(detections)
                    return detections

            # nothing found
            self._write_classified_json([])
            return []

        except Exception as e:
            if self.verbose:
                self.get_logger().warn(f'[vlm_obstacle_manager] YOLO full-frame detection error: {e}')
            self._write_classified_json([])
            return []

    def _on_obstacles(self, msg: PoseArray):
        # No ACK publishing here to avoid confusion; only log receipt
        self.get_logger().info(f'[vlm_obstacle_manager] Received obstacles from /perception/obstacles | count={len(msg.poses)}')
        self.get_logger().info('[vlm_obstacle_manager] Obstacles processing: pass')
    def _on_ack(self, msg):
        self.get_logger().info(f'[vlm_obstacle_manager] Received ACK from /mobility_controller/ack: {msg.data}')
        # No detection or ACK publishing here to avoid duplicate/confusing ACKs
        pass


def main():
    rclpy.init()
    node = VLMObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    # node.destroy_node()
    # rclpy.shutdown()