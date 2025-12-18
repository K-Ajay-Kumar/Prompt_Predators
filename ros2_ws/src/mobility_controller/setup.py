from setuptools import setup

package_name = 'mobility_controller'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Dev',
    maintainer_email='dev@example.com',
    description='Mobility controller sink node',
    license='MIT',
    # tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mobility_controller_node = mobility_controller.mobility_controller_node:main'
        ],
    },
)
