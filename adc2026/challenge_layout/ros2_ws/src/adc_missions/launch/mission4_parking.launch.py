"""미션④ 후진 수직주차 = 공통 스택 + 라이다 + 주차 FSM.

공통(차선) 스택을 포함하는 이유: 주차 노드는 motion_override로 개입하고,
출차 완료(DONE) 후 override가 끊기면 pure_pursuit가 차선추종을 재개해
반대편 OUT선 통과까지 자연스럽게 이어진다.

라이다: 후미 저위치(15~22cm), 후방향(yaw 180°) 장착 — static TF는 실측 후 아래 수정.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    common = os.path.join(get_package_share_directory('adc_missions'),
                          'launch', 'common.launch.py')
    lidar_port = LaunchConfiguration('lidar_port')
    slot_right = LaunchConfiguration('slot_side_right')
    rear_cam = LaunchConfiguration('rear_cam')

    return LaunchDescription([
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0',
                              description='RPLIDAR 포트 (udev 적용 시 /dev/lidar)'),
        DeclareLaunchArgument('slot_side_right', default_value='true',
                              description='후진 기준 슬롯이 우측이면 true (당일 추첨 위치에 따라)'),
        # 기존 기본값 /dev/video1은 전방캠의 metadata 노드라 열리지 않았다 —
        # 후방 C920(/dev/video4)으로 교정. (usb_cam은 심볼릭 링크 경로를 못 받는다)
        DeclareLaunchArgument('rear_cam', default_value='/dev/video4',
                              description='후방 C920e 장치 (주차선 백업 검출용)'),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(common)),

        # 후방캠 + 주차선 검출 (라이다 주차의 백업/교차검증 — 없어도 라이다로 동작)
        Node(package='usb_cam', executable='usb_cam_node_exe',
             name='cam_rear', namespace='cam_rear', output='screen',
             parameters=[{'video_device': rear_cam, 'pixel_format': 'mjpeg2rgb',
                          'image_width': 1920, 'image_height': 1080,  # C920 MJPG 1080p@30
                          'framerate': 30.0, 'camera_frame_id': 'cam_rear'}]),
        Node(package='adc_missions', executable='parking_line',
             name='parking_line', output='screen',
             parameters=[{'image_topic': '/cam_rear/image_raw'}]),

        Node(package='sllidar_ros2', executable='sllidar_node',
             name='sllidar', output='screen',
             parameters=[{'serial_port': lidar_port,
                          'serial_baudrate': 115200,   # A1M8
                          'frame_id': 'laser',
                          'scan_mode': 'Standard'}]),

        # base_link(뒷차축)→laser static TF — SETUP_CHECKLIST §1 추천치:
        # 후미 최후단 x≈-0.28m(오버행 25+마운트 3cm), h=0.18m, 후방향(yaw π).
        # 📏 실측 장착값으로 최종 교체 (x[m] y z yaw pitch roll)
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='laser_tf',
             arguments=['-0.28', '0', '0.18', '3.14159', '0', '0',
                        'base_link', 'laser']),

        Node(package='adc_missions', executable='parking',
             name='parking', output='screen',
             parameters=[{'slot_side_right':
                          ParameterValue(slot_right, value_type=bool)}]),
    ])
