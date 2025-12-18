import math
import random
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo

from std_msgs.msg import String

class RealSenseSimNode(Node):
    def __init__(self):
        super().__init__('realsense_sim_node')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('fps', 10)
        self.declare_parameter('max_depth_mm', 2500)
        self.declare_parameter('scene_seed', 42)
        self.declare_parameter('video_path', '')
        self.declare_parameter('image_path', '')
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.fps = float(self.get_parameter('fps').value)
        self.max_depth_mm = int(self.get_parameter('max_depth_mm').value)
        random.seed(int(self.get_parameter('scene_seed').value))
        self.video_path = str(self.get_parameter('video_path').value)
        self.image_path = str(self.get_parameter('image_path').value)
        self.cap = None
        if self.video_path:
            self.cap = cv2.VideoCapture(self.video_path)
            if not self.cap.isOpened():
                self.get_logger().error(f'Failed to open video: {self.video_path}')
                self.cap = None

        self.static_image = None
        if self.image_path:
            img = cv2.imread(self.image_path)
            if img is None:
                self.get_logger().error(f'Failed to load image: {self.image_path}')
            else:
                self.static_image = cv2.resize(img, (self.width, self.height))
                self.get_logger().info(f'Loaded static image: {self.image_path}')

        self.color_pub = self.create_publisher(Image, '/camera/color/image_raw', 10)
        self.depth_pub = self.create_publisher(Image, '/camera/depth/image_rect_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/color/camera_info', 10)

        self.ack_sub = self.create_subscription(String, '/depth_estimator/ack', self._on_ack, 10)
        self.last_ack = None

        self.t = 0
        self.static_image_published = False
        if self.static_image is not None:
            self.get_logger().info(f'RealSenseSim started (static image): {self.width}x{self.height}')
            self.timer = self.create_timer(0.1, self._on_timer)  # Fast timer, will only publish once
        else:
            mode = 'video' if self.cap is not None else 'procedural'
            self.get_logger().info(f'RealSenseSim started ({mode}): {self.width}x{self.height} @ {self.fps} FPS')
            self.timer = self.create_timer(1.0 / self.fps, self._on_timer)

    def _now(self):
        # rclpy automatically fills header stamps when using self.get_clock()
        return self.get_clock().now().to_msg()

    def _on_timer(self):
        if self.static_image is not None:
            if self.static_image_published:
                return
            color = self.static_image
            depth = self._synthesize_depth_from_rgb(color)
            self.static_image_published = True
        elif self.cap is not None:
            ret, frame = self.cap.read()
            if not ret:
                # loop from start
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ret, frame = self.cap.read()
            color = cv2.resize(frame, (self.width, self.height))
            depth = self._synthesize_depth_from_rgb(color)
            self.t += 1
        else:
            color = self._generate_color_image(self.t)
            depth = self._generate_depth_image(self.t)
            self.t += 1

        color_msg = Image()
        color_msg.header.stamp = self._now()
        color_msg.header.frame_id = 'camera_color_optical_frame'
        color_msg.height = self.height
        color_msg.width = self.width
        color_msg.encoding = 'bgr8'
        color_msg.is_bigendian = False
        color_msg.step = self.width * 3
        color_msg.data = color.tobytes()

        self.color_pub.publish(color_msg)
        self.get_logger().info(f'[sensor_sim] Sent color image: stamp={color_msg.header.stamp.sec}.{color_msg.header.stamp.nanosec}, shape=({color_msg.height},{color_msg.width}), encoding={color_msg.encoding}')

        depth_msg = Image()
        depth_msg.header.stamp = color_msg.header.stamp
        depth_msg.header.frame_id = 'camera_depth_optical_frame'
        depth_msg.height = self.height
        depth_msg.width = self.width
        depth_msg.encoding = 'mono16'  # depth in millimeters
        depth_msg.is_bigendian = False
        depth_msg.step = self.width * 2
        depth_msg.data = depth.tobytes()

        self.depth_pub.publish(depth_msg)
        self.get_logger().info(f'[sensor_sim] Sent depth image: stamp={depth_msg.header.stamp.sec}.{depth_msg.header.stamp.nanosec}, shape=({depth_msg.height},{depth_msg.width}), encoding={depth_msg.encoding}')

        info = CameraInfo()
        info.header = color_msg.header
        info.height = self.height
        info.width = self.width
        fx = 525.0
        fy = 525.0
        cx = self.width / 2.0
        cy = self.height / 2.0
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]

        self.info_pub.publish(info)
        self.get_logger().info(f'[sensor_sim] Sent camera info: stamp={info.header.stamp.sec}.{info.header.stamp.nanosec}, shape=({info.height},{info.width})')

    def _on_ack(self, msg):
        self.last_ack = msg.data
        self.get_logger().info(f'[sensor_sim] Received ACK: {msg.data}')

    def _generate_color_image(self, t):
        img = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        # Draw ground gradient
        for y in range(self.height):
            shade = int(30 + 20 * (y / self.height))
            img[y, :, :] = (shade, shade, shade)
        # Add moving obstacles (rectangles/circles)
        rng = random.Random(1234)
        for i in range(5):
            x = int((i+1) * self.width / 6 + 20 * math.sin(0.03 * t + i))
            y = int(self.height/2 + 50 * math.cos(0.02 * t + i))
            color = (rng.randint(80, 255), rng.randint(80, 255), rng.randint(80, 255))
            cv2.rectangle(img, (x-30, y-20), (x+30, y+20), color, -1)
        for i in range(3):
            x = int((i+1) * self.width / 4 + 30 * math.sin(0.05 * t + i))
            y = int(self.height/3 + 40 * math.sin(0.04 * t + i))
            color = (rng.randint(60, 200), rng.randint(60, 200), rng.randint(60, 200))
            cv2.circle(img, (x, y), 18, color, -1)
        return img

    def _generate_depth_image(self, t):
        depth = np.full((self.height, self.width), self.max_depth_mm, dtype=np.uint16)
        # Simulate floor plane farther with gentle gradient
        for y in range(self.height):
            depth[y, :] = np.clip(int(self.max_depth_mm - (y / self.height) * 1000), 300, self.max_depth_mm)
        # Place closer obstacles (lower depth values)
        for i in range(5):
            x = int((i+1) * self.width / 6 + 20 * math.sin(0.03 * t + i))
            y = int(self.height/2 + 50 * math.cos(0.02 * t + i))
            cv2.rectangle(depth, (x-30, y-20), (x+30, y+20), int(600 + 50 * math.sin(0.1*t+i)), -1)
        for i in range(3):
            x = int((i+1) * self.width / 4 + 30 * math.sin(0.05 * t + i))
            y = int(self.height/3 + 40 * math.sin(0.04 * t + i))
            cv2.circle(depth, (x, y), 18, 500, -1)
        return depth

    def _synthesize_depth_from_rgb(self, bgr_img):
        gray = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2GRAY)
        norm = cv2.normalize(gray.astype(np.float32), None, 0.0, 1.0, cv2.NORM_MINMAX)
        depth_mm = (2000.0 - 1700.0 * norm).astype(np.float32)
        return depth_mm.astype(np.uint16)


def main():
    rclpy.init()
    node = RealSenseSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    # node.destroy_node()
    # rclpy.shutdown()
