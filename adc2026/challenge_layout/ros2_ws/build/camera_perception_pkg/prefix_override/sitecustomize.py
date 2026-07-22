import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/chyun/adc2026/challenge_layout/ros2_ws/install/camera_perception_pkg'
