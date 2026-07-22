#!/bin/bash
# 미션 폴더(개발·셀프테스트 원본) → adc_missions 패키지 모듈로 노드 복사
# 사용: ./sync_nodes.sh  (colcon build 전에 실행)
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
SRC="$HERE/.."                              # challenge_layout/
DST="$HERE/src/adc_missions/adc_missions"

cp "$SRC/mission1_lane/lane_detector_node.py"        "$DST/"
cp "$SRC/mission1_lane/lane_pure_pursuit_node.py"    "$DST/"
cp "$SRC/mission2_obstacle/obstacle_avoidance_node.py" "$DST/"
cp "$SRC/mission3_traffic/traffic_stop_go_node.py"   "$DST/"
cp "$SRC/mission4_parking/parking_node.py"           "$DST/"
cp "$SRC/mission4_parking/parking_line_node.py"      "$DST/"
cp "$SRC/arduino_integrated/serial_bridge_node.py"   "$DST/"

echo "synced → $DST"
ls "$DST"
