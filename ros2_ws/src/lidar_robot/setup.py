from setuptools import setup
from glob import glob

package_name = 'lidar_robot'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/resource', ['resource/lidar_robot.urdf']),
        ('share/' + package_name + '/resource', ['resource/ros2control.yml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='diogo',
    maintainer_email='diogo@todo.com',
    description='LIDAR Robot with ROS2 and Webots',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
		'navigation_node = lidar_robot.navigation_node:main',
		'odom_publisher = lidar_robot.odom_publisher:main',
		'aruco_node = lidar_robot.aruco_node:main',
	],
    },
)
