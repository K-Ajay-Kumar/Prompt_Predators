from setuptools import setup

package_name = 'perception_stack'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/perception_params.yaml']),
    ],
    install_requires=['setuptools','numpy'],
    zip_safe=True,
    maintainer='Dev',
    maintainer_email='dev@example.com',
    description='Perception stack producing occupancy grid and obstacles',
    license='MIT',
    # tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception_node = perception_stack.perception_node:main'
        ],
    },
)
