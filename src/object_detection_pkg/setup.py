from setuptools import setup

package_name = 'object_detection_pkg'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/object_detection_system.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shiv',
    maintainer_email='shiv@example.com',
    description='ROS 2 package for YOLOv8-based object detection, avoidance, and visualization using RealSense depth camera and VLP16 LiDAR',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'object_detection_node = object_detection_pkg.object_detection_node:main',
            'object_avoidance_node = object_detection_pkg.object_avoidance_node:main',
            'vlp16_viz_node = object_detection_pkg.vlp16_viz_node:main',
        ],
    },
)

