from setuptools import setup

package_name = 'slam_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/slam_params.yaml']),
    ],
    install_requires=['setuptools','numpy'],
    zip_safe=True,
    maintainer='Dev',
    maintainer_email='dev@example.com',
    description='Simulated SLAM node producing odometry and path',
    license='MIT',
    # tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'slam_node = slam_sim.slam_node:main'
        ],
    },
)
