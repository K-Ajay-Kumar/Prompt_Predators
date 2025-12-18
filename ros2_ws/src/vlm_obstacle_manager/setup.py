from setuptools import setup

package_name = 'vlm_obstacle_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools','numpy','openai','requests','opencv-python'],
    zip_safe=True,
    maintainer='Dev',
    maintainer_email='dev@example.com',
    description='Simulated VLM classification and avoidance controller',
    license='MIT',
    # tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vlm_obstacle_node = vlm_obstacle_manager.vlm_obstacle_node:main'
        ],
    },
)
