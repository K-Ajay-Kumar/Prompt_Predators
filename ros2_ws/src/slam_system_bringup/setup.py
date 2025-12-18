from setuptools import setup

package_name = 'slam_system_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['slam_system_bringup/launch/bringup.launch.py', 'slam_system_bringup/launch/bringup_rviz.launch.py', 'slam_system_bringup/launch/slam_toolbox_sim.launch.py','slam_system_bringup/launch/depth_to_scan.launch.py']),
        ('share/' + package_name + '/rviz', ['slam_system_bringup/rviz/slam_system.rviz']),
        ('share/' + package_name + '/urdf', ['slam_system_bringup/urdf/minimal.urdf']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Dev',
    maintainer_email='dev@example.com',
    description='Bringup package with launch files',
    license='MIT',
    # tests_require=['pytest'],
    entry_points={
        'console_scripts': [],
    },
)
