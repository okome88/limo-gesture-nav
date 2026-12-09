from glob import glob

from setuptools import setup

package_name = 'limo_gesture_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml') + glob('config/*.rviz')),
        ('share/' + package_name + '/scripts',
         glob('scripts/*.sh') + glob('scripts/*.cpp') + glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    license='Apache-2.0',
    description='Gesture-controlled waypoint navigation for a differential-drive LIMO.',
    entry_points={'console_scripts': [
        'gesture_recognizer_node = limo_gesture_nav.gesture_recognizer_node:main',
        'behavior_manager_node = limo_gesture_nav.behavior_manager_node:main',
        'velocity_watchdog_node = limo_gesture_nav.velocity_watchdog_node:main',
        'ros1_sensor_bridge_node = limo_gesture_nav.ros1_sensor_bridge_node:main',
        'slam_map_node = limo_gesture_nav.slam_map_node:main',
        'relocalization_node = limo_gesture_nav.relocalization_node:main',
        'exploration_node = limo_gesture_nav.exploration_node:main',
        'orbbec_obstacle_node = limo_gesture_nav.orbbec_obstacle_node:main',
        'rgbd_map_node = limo_gesture_nav.rgbd_map_node:main',
    ]},
)
