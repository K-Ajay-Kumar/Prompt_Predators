from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='depth_image_proc',
            executable='point_cloud_xyz',
            name='depth_to_pointcloud',
            remappings=[
                ('image_rect', '/camera/depth/image_rect_raw'),
                ('camera_info', '/camera/color/camera_info'),
                ('points', '/camera/depth/points')
            ],
            output='screen'
        )
    ])
