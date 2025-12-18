from setuptools import setup

package_name = 'sensor_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/sensor_params.yaml']),
    ],
    install_requires=['setuptools','numpy','opencv-python'],
    zip_safe=True,
    maintainer='Dev',
    maintainer_email='dev@example.com',
    description='Simulated RealSense sensor publishing RGB and depth images',
    license='MIT',
    # tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'realsense_sim_node = sensor_sim.realsense_sim_node:main'
        ],
    },
)
