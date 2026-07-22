"""공통 기본 주행 스택: 전방캠 → 차선검출 → pure_pursuit(mux) → 시리얼브릿지.

모든 미션의 토대. 미션 노드들은 두 채널로 이 스택 위에 개입한다:
  motion_override      — 주행 개입 (회피 S-턴, 감속 등). last-writer-wins.
  motion_override_stop — 안전정지 우선 채널 (EMERG/적신호 STOPPED/주차 FAIL·WAIT_OBS).
                         신선(0.5s)하면 일반 override보다 우선해 (0,0,0) 강제. (리뷰(2차)#4)
(pure_pursuit가 /topic_control_signal의 유일한 최종 발행자 — override 0.5s 두절 시
 자동으로 차선추종 복귀, 아두이노 워치독 0.5s가 최후 안전선)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arduino_port = LaunchConfiguration('arduino_port')
    front_cam = LaunchConfiguration('front_cam')
    view = LaunchConfiguration('view')
    view_topic = LaunchConfiguration('view_topic')

    return LaunchDescription([
        DeclareLaunchArgument('arduino_port', default_value='/dev/ttyACM0',
                              description='아두이노 시리얼 포트 (udev 적용 시 /dev/arduino)'),
        # 전방 C920 = /dev/video2 (후방 C920 = video4, video0은 별개의 저가 720p캠).
        # usb_cam은 심볼릭 링크를 잘못 해석하므로(/dev/v4l/by-path/... → `/dev/../../videoN`)
        # 반드시 실제 장치 번호로 줄 것. 번호가 바뀌면 `v4l2-ctl --list-devices`로 확인.
        DeclareLaunchArgument('front_cam', default_value='/dev/video2',
                              description='전방 C920e 장치'),
        DeclareLaunchArgument('view', default_value='true',
                              description='카메라/차선 뷰어(rqt_image_view) 자동 실행 여부'),
        DeclareLaunchArgument('view_topic', default_value='/lane_debug_image',
                              description='뷰어에 표시할 토픽 (원본은 /cam_front/image_raw)'),

        Node(package='usb_cam', executable='usb_cam_node_exe',
             name='cam_front', namespace='cam_front', output='screen',
             parameters=[{
                 'video_device': front_cam,
                 'pixel_format': 'mjpeg2rgb',
                 'image_width': 1920, 'image_height': 1080,  # C920 MJPG 1080p@30
                 'framerate': 30.0,
                 'camera_frame_id': 'cam_front',
             }]),

        Node(package='adc_missions', executable='lane_detector',
             name='lane_detector', output='screen',
             parameters=[{'image_topic': '/cam_front/image_raw',
                          'publish_debug': True}]),

        Node(package='adc_missions', executable='pure_pursuit',
             name='pure_pursuit', output='screen'),

        Node(package='adc_missions', executable='serial_bridge',
             name='serial_bridge', output='screen',
             parameters=[{'port': arduino_port}]),

        # 카메라/차선 뷰어 자동 실행 (view:=false 로 끌 수 있음).
        # rqt_image_view는 인자로 받은 토픽을 시작 시 자동 선택한다.
        Node(package='rqt_image_view', executable='rqt_image_view',
             name='image_viewer', output='screen',
             arguments=[view_topic],
             condition=IfCondition(view)),
    ])
