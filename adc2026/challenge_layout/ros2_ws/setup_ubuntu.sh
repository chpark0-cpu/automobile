#!/bin/bash
# 우분투 22.04 + ROS2 Humble 원클릭 셋업 — ros2_ws 루트에서 실행: ./setup_ubuntu.sh
# (번들에 없는 표준 의존만 설치 → sllidar 클론 → colcon build)
set -e
WS="$(cd "$(dirname "$0")" && pwd)"
cd "$WS"

echo "==== [1/5] ROS2 Humble 확인 ===="
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "ROS2 Humble 미설치. https://docs.ros.org/en/humble 참조 (ros-humble-desktop)"; exit 1
fi
source /opt/ros/humble/setup.bash

echo "==== [2/5] apt 의존 (드라이버·브릿지·빌드도구) ===="
sudo apt update
sudo apt install -y \
  ros-humble-usb-cam ros-humble-cv-bridge ros-humble-tf2-ros \
  ros-humble-vision-msgs python3-colcon-common-extensions \
  python3-serial python3-opencv python3-numpy python3-rosdep

echo "==== [3/5] pip 의존 (YOLO — 미션2/3만 필요) ===="
pip3 install --user ultralytics    # torch 자동 동반. GPU면 CUDA용 torch 별도 설치 권장

echo "==== [4/5] sllidar_ros2 (RPLIDAR 드라이버, 미션4) ===="
if [ ! -d src/sllidar_ros2 ]; then
  git clone https://github.com/Slamtec/sllidar_ros2 src/sllidar_ros2
fi

echo "==== [5/5] colcon build ===="
# 빌드 순서: interfaces_pkg(메시지) → 나머지. colcon이 의존 자동 정렬.
colcon build --symlink-install
echo
echo "완료. 매 터미널에서:  source $WS/install/setup.bash"
echo "시리얼 권한(1회):     sudo usermod -aG dialout \$USER  (재로그인)"
echo "장치 확인:            ls /dev/ttyACM* /dev/ttyUSB* /dev/video*"
