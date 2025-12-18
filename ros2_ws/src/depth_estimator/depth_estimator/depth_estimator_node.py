import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

class DepthEstimatorNode(Node):
    def __init__(self):
        super().__init__('depth_estimator_node')
        self.declare_parameter('blur_kernel', 5)
        self.declare_parameter('synth_from_rgb', False)
        self.blur_kernel = int(self.get_parameter('blur_kernel').value)
        self.synth_from_rgb = bool(self.get_parameter('synth_from_rgb').value)

        self.color_sub = self.create_subscription(Image, '/camera/color/image_raw', self._on_color, 10)
        self.depth_sub = self.create_subscription(Image, '/camera/depth/image_rect_raw', self._on_depth, 10)
        self.depth_pub = self.create_publisher(Image, '/perception/depth_refined', 10)
        self.ack_pub = self.create_publisher(String, '/depth_estimator/ack', 10)
        self.ack_sub = self.create_subscription(String, '/perception/ack', self._on_ack, 10)

        self.last_color = None
        self.last_depth = None

    def _on_color(self, msg: Image):
        self.last_color = msg
        self.get_logger().info(f'[depth_estimator] Received color image from sensor_sim: stamp={msg.header.stamp.sec}.{msg.header.stamp.nanosec}, shape=({msg.height},{msg.width}), encoding={msg.encoding}')
        self._process()

    def _on_depth(self, msg: Image):
        self.last_depth = msg
        self.get_logger().info(f'[depth_estimator] Received depth image from sensor_sim: stamp={msg.header.stamp.sec}.{msg.header.stamp.nanosec}, shape=({msg.height},{msg.width}), encoding={msg.encoding}')
        self._process()

    def _img_to_np(self, msg: Image):
        if msg.encoding == 'bgr8':
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        elif msg.encoding in ['mono16','16UC1']:
            arr = np.frombuffer(msg.data, dtype=np.uint16).reshape((msg.height, msg.width))
        else:
            self.get_logger().warn(f'Unsupported encoding: {msg.encoding}')
            return None
        return arr

    def _np_to_image(self, arr, encoding, frame_id, stamp):
        out = Image()
        out.header.stamp = stamp
        out.header.frame_id = frame_id
        out.height = arr.shape[0]
        out.width = arr.shape[1]
        out.encoding = encoding
        out.is_bigendian = False
        out.step = arr.shape[1] * (3 if encoding=='bgr8' else 2)
        out.data = arr.tobytes()
        return out

    def _process(self):
        received_list = []
        sent_info = None
        if self.synth_from_rgb and self.last_color is not None:
            rgb = self._img_to_np(self.last_color)
            gray = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY)
            # Simple synthetic depth: invert, normalize to 300..2000 mm
            norm = cv2.normalize(gray, None, 0, 1, cv2.NORM_MINMAX)
            depth_mm = (2000 - 1700*norm).astype(np.float32)
            depth = depth_mm.astype(np.uint16)
            refined = cv2.GaussianBlur(depth, (self.blur_kernel|1, self.blur_kernel|1), 0)
            out = self._np_to_image(refined, 'mono16', 'camera_depth_optical_frame', self.last_color.header.stamp)
            self.depth_pub.publish(out)
            self.get_logger().info(f'[depth_estimator] Published refined depth to perception_stack: stamp={out.header.stamp.sec}.{out.header.stamp.nanosec}, shape=({out.height},{out.width}), encoding={out.encoding}')
            received_list.append(f"color image: stamp={self.last_color.header.stamp.sec}.{self.last_color.header.stamp.nanosec}, shape=({self.last_color.height},{self.last_color.width})")
            sent_info = f"refined depth: stamp={out.header.stamp.sec}.{out.header.stamp.nanosec}, shape=({out.height},{out.width})"
        elif self.last_depth is not None:
            depth = self._img_to_np(self.last_depth)
            refined = cv2.GaussianBlur(depth, (self.blur_kernel|1, self.blur_kernel|1), 0)
            out = self._np_to_image(refined, 'mono16', self.last_depth.header.frame_id, self.last_depth.header.stamp)
            self.depth_pub.publish(out)
            received_list.append(f"depth image: stamp={self.last_depth.header.stamp.sec}.{self.last_depth.header.stamp.nanosec}, shape=({self.last_depth.height},{self.last_depth.width})")
            sent_info = f"refined depth: stamp={out.header.stamp.sec}.{out.header.stamp.nanosec}, shape=({out.height},{out.width})"
        if sent_info:
            ack = String()
            ack.data = f"Received: [{'; '.join(received_list)}]; Sent to perception_stack: {sent_info}"
            self.ack_pub.publish(ack)
            self.get_logger().info(f'[depth_estimator] Sent ACK: {ack.data}')

    def _on_ack(self, msg):
        self.get_logger().info(f'[depth_estimator] Received ACK: {msg.data}')


def main():
    rclpy.init()
    node = DepthEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    # node.destroy_node()
    # rclpy.shutdown()
