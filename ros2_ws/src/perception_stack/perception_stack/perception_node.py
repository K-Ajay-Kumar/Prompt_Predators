from std_msgs.msg import String
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose, PoseArray
from visualization_msgs.msg import Marker, MarkerArray

from std_msgs.msg import String

class PerceptionNode(Node):
    def __init__(self):
        super().__init__('perception_node')
        self.get_logger().info('[perception_stack] Initializing PerceptionNode...')
        self.declare_parameter('grid_resolution', 0.1)
        self.declare_parameter('grid_width', 50)
        self.declare_parameter('grid_height', 50)
        self.declare_parameter('depth_threshold_mm', 900)
        self.res = float(self.get_parameter('grid_resolution').value)
        self.w = int(self.get_parameter('grid_width').value)
        self.h = int(self.get_parameter('grid_height').value)
        self.th_mm = int(self.get_parameter('depth_threshold_mm').value)

        self.depth_sub = self.create_subscription(Image, '/perception/depth_refined', self._on_depth, 10)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/perception/occupancy', 10)
        self.obstacles_pub = self.create_publisher(PoseArray, '/perception/obstacles', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/perception/markers', 10)
        self.ack_pub = self.create_publisher(String, '/camera/ack', 10)
        self.ack_pub = self.create_publisher(String, '/perception/ack', 10)
        self.image_pub = self.create_publisher(Image, '/perception/image_output', 10)
        self.get_logger().info('[perception_stack] Subscriptions and publishers initialized.')

    def _on_depth(self, msg: Image):
        self.get_logger().info('[perception_stack] Received depth image.')
        # Publish ack for received depth image from depth_estimator
        ack = String()
        ack.data = f"Received from depth_estimator: depth image: stamp={msg.header.stamp.sec}.{msg.header.stamp.nanosec}, shape=({msg.height},{msg.width}), encoding={msg.encoding}"
        self.ack_pub.publish(ack)
        depth = np.frombuffer(msg.data, dtype=np.uint16).reshape((msg.height, msg.width))
        # Downsample depth to grid
        ds_y = np.linspace(0, msg.height-1, self.h, dtype=np.int32)
        ds_x = np.linspace(0, msg.width-1, self.w, dtype=np.int32)
        grid = np.zeros((self.h, self.w), dtype=np.int8)
        for iy, y in enumerate(ds_y):
            row = depth[y, ds_x]
            grid[iy, :] = (row < self.th_mm).astype(np.int8) * 100

        # --- Visualization image publishing (after grid is defined) ---
        import cv2
        grid_img = ((grid > 0) * 255).astype(np.uint8)
        grid_img_color = cv2.cvtColor(grid_img, cv2.COLOR_GRAY2BGR)
        grid_img_resized = cv2.resize(grid_img_color, (msg.width, msg.height), interpolation=cv2.INTER_NEAREST)
        vis_msg = Image()
        vis_msg.header = msg.header
        vis_msg.height = msg.height
        vis_msg.width = msg.width
        vis_msg.encoding = 'bgr8'
        vis_msg.is_bigendian = False
        vis_msg.step = msg.width * 3
        vis_msg.data = grid_img_resized.tobytes()
        self.image_pub.publish(vis_msg)
        self.get_logger().info(f'[perception_stack] Published visualization image to /perception/image_output')

        # Build OccupancyGrid
        self.get_logger().info('[perception_stack] Building OccupancyGrid...')
        occ = OccupancyGrid()
        occ.header.stamp = msg.header.stamp
        occ.header.frame_id = 'map'
        occ.info.resolution = self.res
        occ.info.width = self.w
        occ.info.height = self.h
        occ.info.origin.position.x = - (self.w * self.res) / 2.0
        occ.info.origin.position.y = 0.0
        occ.info.origin.orientation.w = 1.0
        occ.data = grid.flatten().tolist()
        self.grid_pub.publish(occ)
        occ_info = f"OccupancyGrid: stamp={occ.header.stamp.sec}.{occ.header.stamp.nanosec}, shape=({occ.info.height},{occ.info.width})"
        self.get_logger().info(f'[perception_stack] Published {occ_info}')

        # Extract obstacle poses (centroids of occupied cells)
        self.get_logger().info('[perception_stack] Extracting obstacle poses...')
        poses = PoseArray()
        poses.header = occ.header
        markers = MarkerArray()
        marker_id = 0
        ys, xs = np.where(grid == 100)
        for y, x in zip(ys, xs):
            p = Pose()
            p.position.x = occ.info.origin.position.x + x * self.res
            p.position.y = occ.info.origin.position.y + y * self.res
            p.position.z = 0.0
            p.orientation.w = 1.0
            poses.poses.append(p)

            m = Marker()
            m.header = occ.header
            m.ns = 'obstacles'
            m.id = marker_id; marker_id += 1
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose = p
            m.scale.x = self.res
            m.scale.y = self.res
            m.scale.z = 0.05
            m.color.r = 1.0
            m.color.g = 0.0
            m.color.b = 0.0
            m.color.a = 0.7
            markers.markers.append(m)

        self.obstacles_pub.publish(poses)
        obstacles_info = f"obstacles: count={len(poses.poses)}"
        self.get_logger().info(f'[perception_stack] Published {obstacles_info}')
        self.markers_pub.publish(markers)
        markers_info = f"markers: count={len(markers.markers)}"
        self.get_logger().info(f'[perception_stack] Published {markers_info}')
        self.get_logger().info(f'[perception_stack] Published {len(poses.poses)} obstacle poses and markers.')
        # Publish ack for all data sent
        ack = String()
        ack.data = f"Sent: [{occ_info}; {obstacles_info}; {markers_info}]"
        self.ack_pub.publish(ack)

        # Publish detailed acknowledgement to sensor_sim
        ack_msg = String()
        # List all obstacle positions as acknowledgement content
        content_list = []
        for p in poses.poses:
            content_list.append(f"({p.position.x:.2f},{p.position.y:.2f},{p.position.z:.2f})")
        ack_msg.data = f"Obstacles detected: {len(poses.poses)}; Positions: [{', '.join(content_list)}]"
        self.ack_pub.publish(ack_msg)


def main():
    rclpy.init()
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
