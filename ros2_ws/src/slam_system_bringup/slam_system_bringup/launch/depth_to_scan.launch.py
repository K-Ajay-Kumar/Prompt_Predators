import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    depth_topic = os.environ.get('DEPTH_TOPIC', '/camera/depth/image_rect_raw')
    return LaunchDescription([
        Node(
            package='depthimage_to_laserscan',
            executable='depthimage_to_laserscan_node',
            name='depthimage_to_laserscan',
            output='screen',
            parameters=[{
                'output_frame_id': 'camera_depth_optical_frame',
                'range_min': 0.2,
                'range_max': 5.0,
                'scan_time': 0.033,
                'depth_img_topic': depth_topic,
                'scan_topic': '/scan',
                'depth_img_transport': 'raw',
            }],
            remappings=[
                ('/depth', depth_topic),
                ('/scan', '/scan')
            ]
        )
    ])
