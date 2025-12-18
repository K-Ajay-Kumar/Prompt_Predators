import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
import tf2_ros

class SlamNode(Node):
    def __init__(self):
        super().__init__('slam_node')
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('angular_speed', 0.1)
        self.v = float(self.get_parameter('linear_speed').value)
        self.w = float(self.get_parameter('angular_speed').value)
        self.pose_pub = self.create_publisher(PoseStamped, '/slam/pose', 10)
        self.odom_pub = self.create_publisher(Odometry, '/slam/odom', 10)
        self.path_pub = self.create_publisher(Path, '/slam/path', 10)
        self.timer = self.create_timer(0.1, self._on_timer)
        self.x = 0.0; self.y = 0.0; self.th = 0.0
        self.path = Path()
        self.path.header.frame_id = 'map'

        # TF broadcasters
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.static_tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self._publish_static_camera_tfs()

    def _on_timer(self):
        dt = 0.1
        self.th += self.w * dt
        self.x += self.v * math.cos(self.th) * dt
        self.y += self.v * math.sin(self.th) * dt

        ps = PoseStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = 'map'
        ps.pose.position.x = self.x
        ps.pose.position.y = self.y
        ps.pose.orientation.w = math.cos(self.th/2.0)
        ps.pose.orientation.z = math.sin(self.th/2.0)
        self.pose_pub.publish(ps)

        # Publish TF map -> base_link
        ts = TransformStamped()
        ts.header = ps.header
        ts.child_frame_id = 'base_link'
        ts.transform.translation.x = self.x
        ts.transform.translation.y = self.y
        ts.transform.translation.z = 0.0
        ts.transform.rotation.z = ps.pose.orientation.z
        ts.transform.rotation.w = ps.pose.orientation.w
        self.tf_broadcaster.sendTransform(ts)

        od = Odometry()
        od.header = ps.header
        od.child_frame_id = 'base_link'
        od.pose.pose = ps.pose
        od.twist.twist.linear.x = self.v
        od.twist.twist.angular.z = self.w
        self.odom_pub.publish(od)

        self.path.header.stamp = ps.header.stamp
        self.path.poses.append(ps)
        if len(self.path.poses) > 1000:
            self.path.poses = self.path.poses[-1000:]
        self.path_pub.publish(self.path)

    def _publish_static_camera_tfs(self):
        # base_link -> camera_link
        base_to_cam = TransformStamped()
        base_to_cam.header.frame_id = 'base_link'
        base_to_cam.child_frame_id = 'camera_link'
        base_to_cam.transform.translation.x = 0.1
        base_to_cam.transform.translation.y = 0.0
        base_to_cam.transform.translation.z = 0.2
        base_to_cam.transform.rotation.w = 1.0

        # camera_link -> camera_color_optical_frame
        cam_to_color = TransformStamped()
        cam_to_color.header.frame_id = 'camera_link'
        cam_to_color.child_frame_id = 'camera_color_optical_frame'
        cam_to_color.transform.translation.x = 0.0
        cam_to_color.transform.translation.y = 0.0
        cam_to_color.transform.translation.z = 0.0
        cam_to_color.transform.rotation.w = 1.0

        # camera_link -> camera_depth_optical_frame
        cam_to_depth = TransformStamped()
        cam_to_depth.header.frame_id = 'camera_link'
        cam_to_depth.child_frame_id = 'camera_depth_optical_frame'
        cam_to_depth.transform.translation.x = 0.0
        cam_to_depth.transform.translation.y = 0.0
        cam_to_depth.transform.translation.z = 0.0
        cam_to_depth.transform.rotation.w = 1.0

        self.static_tf_broadcaster.sendTransform([base_to_cam, cam_to_color, cam_to_depth])


def main():
    rclpy.init()
    node = SlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    # node.destroy_node()
    # rclpy.shutdown()
