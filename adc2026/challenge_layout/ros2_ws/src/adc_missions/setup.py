import os
from glob import glob
from setuptools import setup

package_name = 'adc_missions'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hyun',
    maintainer_email='pch751pch@gmail.com',
    description='2026 AI 자율주행 경진대회 미션 노드 통합 패키지',
    license='MIT',
    entry_points={
        'console_scripts': [
            'lane_detector = adc_missions.lane_detector_node:ros_main',
            'pure_pursuit = adc_missions.lane_pure_pursuit_node:main',
            'obstacle_avoidance = adc_missions.obstacle_avoidance_node:ros_main',
            'traffic_stop_go = adc_missions.traffic_stop_go_node:ros_main',
            'parking = adc_missions.parking_node:ros_main',
            'parking_line = adc_missions.parking_line_node:ros_main',
            'serial_bridge = adc_missions.serial_bridge_node:ros_main',
        ],
    },
)
