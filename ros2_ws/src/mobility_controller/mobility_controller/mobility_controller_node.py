import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String

class MobilityControllerNode(Node):
    def __init__(self):
        super().__init__('mobility_controller_node')
        self.sub = self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.ack_pub = self.create_publisher(String, '/mobility_controller/ack', 10)
        self.ack_sub = self.create_subscription(String, '/vlm_obstacle_manager/ack', self._on_ack, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info('Mobility controller listening on /cmd_vel and /vlm_obstacle_manager/ack')

    def _on_cmd(self, msg: Twist):
        self.get_logger().info(f'Received cmd: linear.x={msg.linear.x:.2f} angular.z={msg.angular.z:.2f}')
        # Publish ack for received command
        ack = String()
        ack.data = f"Received cmd_vel: linear.x={msg.linear.x:.2f} angular.z={msg.angular.z:.2f}"
        self.ack_pub.publish(ack)

    def _on_ack(self, msg):
        self.get_logger().info(f'[mobility_controller] Received ACK: {msg.data}')
        import json
        obstacles = []
        # Debug: print raw ACK
        self.get_logger().info(f'[mobility_controller][DEBUG] Raw ACK message: {msg.data}')
        if msg.data.strip().startswith('{'):
            try:
                data = json.loads(msg.data)
                if 'obstacles' in data:
                    obstacles = data['obstacles']
                self.get_logger().info(f'[mobility_controller][DEBUG] Parsed obstacles: {obstacles}')
            except Exception as e:
                self.get_logger().warn(f'Failed to parse obstacles from ACK: {e}')
        else:
            self.get_logger().info('[mobility_controller][DEBUG] ACK message is not JSON.')
        # Find obstacles in the danger zone (center of frame, very close to y=0)
        # Only consider obstacles with |y| < 0.15 (tighter center band)
        danger = [o for o in obstacles if o.get('type','unknown')!='unknown' and 0.0 <= o.get('x',99) <= 100 and abs(o.get('y',99)) < 200] # Specific tweaking of values is needed here based upon the required field of view
        self.get_logger().info(f'[mobility_controller][DEBUG] Center danger zone obstacles: {danger}')
        cmd = Twist()
        if danger:
            # Find the closest obstacle
            closest = min(danger, key=lambda o: o.get('x',99))
            obstacle_name = closest.get('type', 'unknown')
            cmd.linear.x = 0.0
            cmd.angular.z = 0.5  # turn in place
            self.get_logger().info(f'[mobility_controller] Obstacle detected ahead! Turning... Obstacle: {obstacle_name}')
            # Optionally, publish the obstacle name as an ACK or log
            ack_msg = String()
            ack_msg.data = f'Obstacle detected: {obstacle_name}'
            self.ack_pub.publish(ack_msg)
        else:
            cmd.linear.x = 0.3
            cmd.angular.z = 0.0
            self.get_logger().info('[mobility_controller] Path clear. Walking forward.')
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = MobilityControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    # node.destroy_node()
    # rclpy.shutdown()
