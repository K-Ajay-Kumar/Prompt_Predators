from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    default_sensor_params = os.path.join(get_package_share_directory('sensor_sim'), 'config', 'sensor_params.yaml')
    default_depth_params = os.path.join(get_package_share_directory('depth_estimator'), 'config', 'depth_params.yaml')
    default_perception_params = os.path.join(get_package_share_directory('perception_stack'), 'config', 'perception_params.yaml')
    default_slam_params = os.path.join(get_package_share_directory('slam_sim'), 'config', 'slam_params.yaml')
    default_vlm_obstacle_manager = os.path.join(get_package_share_directory('vlm_obstacle_manager'), 'config', 'vlm_params.yaml')
    rviz_cfg = os.path.join(get_package_share_directory('slam_system_bringup'), 'rviz', 'slam_system.rviz')
    urdf_path = os.path.join(get_package_share_directory('slam_system_bringup'), 'urdf', 'minimal.urdf')

    sensor_params = LaunchConfiguration('sensor_params')
    depth_params = LaunchConfiguration('depth_params')
    perception_params = LaunchConfiguration('perception_params')
    slam_params = LaunchConfiguration('slam_params')
    vlm_obstacle_params = LaunchConfiguration('vlm_obstacle_params')

    return LaunchDescription([
        DeclareLaunchArgument('sensor_params', default_value=default_sensor_params, description='Path to sensor_sim YAML params'),
        DeclareLaunchArgument('depth_params', default_value=default_depth_params, description='Path to depth_estimator YAML params'),
        DeclareLaunchArgument('perception_params', default_value=default_perception_params, description='Path to perception_stack YAML params'),
        DeclareLaunchArgument('slam_params', default_value=default_slam_params, description='Path to slam_sim YAML params'),
        DeclareLaunchArgument('vlm_obstacle_params', default_value=default_vlm_obstacle_manager, description='Path to vlm_obstacle_manager YAML params'),
        Node(
            package='sensor_sim',
            executable='realsense_sim_node',
            name='sensor_sim',
            parameters=[sensor_params]
        ),
        Node(
            package='depth_estimator',
            executable='depth_estimator_node',
            name='depth_estimator',
            parameters=[depth_params]
        ),
        Node(
            package='perception_stack',
            executable='perception_node',
            name='perception_stack',
            parameters=[perception_params]
        ),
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
                'depth_img_topic': '/camera/depth/image_rect_raw',
                'scan_topic': '/scan',
                'depth_img_transport': 'raw',
            }],
            remappings=[
                ('/depth', '/camera/depth/image_rect_raw'),
                ('/scan', '/scan')
            ]
        ),
        Node(
            package='slam_toolbox',
            executable='sync_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'odom_frame': 'odom',
                'map_frame': 'map',
                'base_frame': 'base_link',
                'scan_topic': '/scan',
            }],
            remappings=[
                ('/scan', '/scan')
            ]
        ),
        Node(
            package='slam_sim',
            executable='slam_node',
            name='slam_sim',
            parameters=[slam_params]
        ),
        Node(
            package='vlm_obstacle_manager',
            executable='vlm_obstacle_node',
            name='vlm_obstacle_manager',
            parameters=[vlm_obstacle_params]
        ),
        Node(
            package='mobility_controller',
            executable='mobility_controller_node',
            name='mobility_controller'
        ),
        Node(
            package='depth_image_proc',
            executable='point_cloud_xyz_node',
            name='depth_to_pointcloud',
            remappings=[
                ('image_rect', '/camera/depth/image_rect_raw'),
                ('camera_info', '/camera/color/camera_info'),
                ('points', '/camera/depth/points')
            ],
            output='screen'
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': open(urdf_path, 'r').read()}]
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_cfg]
        ),
    ])
