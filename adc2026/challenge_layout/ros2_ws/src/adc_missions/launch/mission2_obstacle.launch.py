"""미션② 장애물 회피 = 공통 스택 + YOLO 검출 + 회피 FSM.

주의: yolov8_node는 ros2_book의 camera_perception_pkg 소속 — 같은 워크스페이스에서
함께 빌드돼 있어야 함. 실행자 이름이 다르면 아래 executable 수정.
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
        DeclareLaunchArgument('use_yolo', default_value='true',
                              description='YOLO 검출 노드 실행 여부'),
        DeclareLaunchArgument('model',
                              default_value=os.path.expanduser('~/adc2026_models/yolov8n.pt'),
                              description='YOLO 모델 경로. 커스텀 학습 전: COCO 사전학습 yolov8n.pt '
                                          '(obstacle_avoidance_node의 OBS_CLASSES가 COCO \'car\' 클래스도 '
                                          '허용하도록 이미 되어 있음). 학습 후 best.pt 절대경로로 교체 — '
                                          '~/adc2026_models/ 에 두는 걸 권장(CWD 상대경로면 launch 실행 위치에 '
                                          '따라 재다운로드 시도함).'),
        DeclareLaunchArgument('device', default_value='cpu',
                              description='cpu 또는 cuda:0'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(common)),

        # YOLO 검출 노드 (camera_perception_pkg, 번들 포함).
        # ⚠️ LifecycleNode — 실행 후 수동 활성화 필요(README 참조):
        #   ros2 lifecycle set /yolov8_node configure && ros2 lifecycle set /yolov8_node activate
        # model 파라미터에 학습한 best.pt 절대경로 지정. GPU면 device:=cuda:0
        Node(package='camera_perception_pkg', executable='yolov8_node',
             name='yolov8_node', output='screen',
             condition=IfCondition(use_yolo),
             parameters=[{'model': LaunchConfiguration('model'),
                          'device': LaunchConfiguration('device')}]),

        Node(package='adc_missions', executable='obstacle_avoidance',
             name='obstacle_avoidance', output='screen'),
    ])
