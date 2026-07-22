#!/bin/bash
# 주행 중 로그 녹화 — mission launch와 별도 터미널에서 실행.
# 사용: ./record_run.sh [추가 라벨]
set -e
LABEL="${1:-run}"
OUT="$HOME/adc2026_logs/$(date +%Y%m%d_%H%M%S)_${LABEL}"

echo "녹화 시작 → $OUT"
echo "(Ctrl+C로 종료)"

ros2 bag record -o "$OUT" \
  /cam_front/image_raw/compressed \
  /cam_rear/image_raw/compressed \
  /lane_debug_image \
  /yolov8_lane_info \
  /topic_control_signal \
  /motion_override \
  /motion_override_stop \
  /ultrasonic \
  /detections \
  /traffic_state \
  /scan \
  /rosout
