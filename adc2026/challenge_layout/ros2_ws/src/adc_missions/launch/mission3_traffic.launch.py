"""미션③ 신호등 = 공통 스택 + 정지·출발 FSM (+선택 YOLO).

traffic_stop_go는 YOLO 없이도 동작(글로우 블롭 백업 — 실물 사진 검증됨).
YOLO 병행 시 bbox 판정이 자동 우선. 기본은 백업 단독(use_yolo=false).
장애물+신호등 연속 미션은 mission2 launch에 이 노드를 추가해 조합.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    common = os.path.join(get_package_share_directory('adc_missions'),
                          'launch', 'common.launch.py')
    use_yolo = LaunchConfiguration('use_yolo')

    return LaunchDescription([
        DeclareLaunchArgument('use_yolo', default_value='false'),
        DeclareLaunchArgument('model', default_value='best.pt'),
        DeclareLaunchArgument('device', default_value='cpu'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(common)),

        # ⚠️ LifecycleNode — 활성화: ros2 lifecycle set /yolov8_node configure/activate
        # traffic_stop_go는 YOLO 없이도 동작(블롭 백업)이라 use_yolo 기본 false
        Node(package='camera_perception_pkg', executable='yolov8_node',
             name='yolov8_node', output='screen',
             condition=IfCondition(use_yolo),
             parameters=[{'model': LaunchConfiguration('model'),
                          'device': LaunchConfiguration('device')}]),

        Node(package='adc_missions', executable='traffic_stop_go',
             name='traffic_stop_go', output='screen'),
    ])
