from setuptools import setup

package_name = 'depth_estimator'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/depth_params.yaml']),
    ],
    install_requires=['setuptools','numpy','opencv-python'],
    zip_safe=True,
    maintainer='Dev',
    maintainer_email='dev@example.com',
    description='Depth refinement/synthesis node',
    license='MIT',
    # # tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'depth_estimator_node = depth_estimator.depth_estimator_node:main'
        ],
    },
)
