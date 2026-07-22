"""미션① 타임트라이얼 = 공통 주행 스택 그대로 (2차선 반시계 2바퀴).

출발: 심판 신호음과 동시에 이 launch 실행(노트북 키) → 즉시 주행.
종료: 2바퀴 후 Ctrl-C (규정상 수동 종료 허용 — 랩 카운트 불필요).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    common = os.path.join(get_package_share_directory('adc_missions'),
                          'launch', 'common.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(common)),
    ])
