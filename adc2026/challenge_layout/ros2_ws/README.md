# ros2_ws — 대회 통합 ROS2 워크스페이스 (Ubuntu 22.04 + Humble)

이 번들은 **자체 포함(self-contained)** 이다. 커스텀 패키지 3개가 `src/`에 모두 들어있고,
표준 의존(드라이버·YOLO)만 `setup_ubuntu.sh`가 설치한다.

## 구조
```
ros2_ws/
├── setup_ubuntu.sh                # 원클릭: apt+pip 의존 → sllidar 클론 → colcon build
├── sync_nodes.sh                  # 미션 폴더(원본) → adc_missions 모듈 복사 (개발 시)
└── src/
    ├── adc_missions/              # ★ 우리 패키지 (노드 7 + launch 5)
    ├── interfaces_pkg/            # ✅ 번들 포함 (메시지 — MotionCommand/LaneInfo/DetectionArray…)
    ├── camera_perception_pkg/     # ✅ 번들 포함 (yolov8_node — 미션2/3용, 데이터셋 제거해 슬림)
    └── sllidar_ros2/              # ← setup_ubuntu.sh가 git clone (미션4)
```

## 의존성 전체 그림
| 구분 | 항목 | 조달 |
|---|---|---|
| **번들 포함** | interfaces_pkg, camera_perception_pkg, adc_missions | zip 안에 있음 |
| apt | ros-humble-usb-cam, cv-bridge, tf2-ros, vision-msgs, colcon | `setup_ubuntu.sh` |
| pip | ultralytics(+torch) — **미션2/3만** | `setup_ubuntu.sh` |
| git | sllidar_ros2 — **미션4만** | `setup_ubuntu.sh` |
| 런타임 | 학습한 `best.pt`(YOLO), 시리얼 권한(dialout) | 사용자 |

> **미션1·4는 camera_perception_pkg/ultralytics 없이도 빌드·동작.** YOLO는 미션2/3 전용.

## 셋업 (우분투에서 3줄)
```bash
unzip ADC2026_challenge_layout_*.zip && cd challenge_layout/ros2_ws
./setup_ubuntu.sh
source install/setup.bash
```

## 실행 (출발신호 = 해당 launch 실행 = "노트북 키" 규정)
```bash
ros2 launch adc_missions mission1_timetrial.launch.py
ros2 launch adc_missions mission3_traffic.launch.py            # 블롭 백업 단독(기본)
ros2 launch adc_missions mission4_parking.launch.py slot_side_right:=true
# 공통 인자: arduino_port:=/dev/ttyACM0 front_cam:=/dev/video0 lidar_port:=/dev/ttyUSB0 rear_cam:=/dev/video1
```

### ⚠️ 미션2/3에서 YOLO 쓸 때 (LifecycleNode 활성화 필수)
`yolov8_node`는 lifecycle 노드라 실행만으로는 검출을 안 한다. **학습한 모델 + 2단계 전환** 필요:
```bash
# 1) 모델 경로 주고 실행
ros2 launch adc_missions mission2_obstacle.launch.py use_yolo:=true \
     model:=/path/to/best.pt device:=cpu          # GPU면 device:=cuda:0
# 2) 다른 터미널에서 활성화 (source 후)
ros2 lifecycle set /yolov8_node configure
ros2 lifecycle set /yolov8_node activate
```
- `best.pt` 없으면 `on_activate`에서 "Model file not found" 로그 후 비활성 → /detections 안 나옴
- 학습 전이라면: 미션3는 `use_yolo:=false`(블롭 백업)로 전체 파이프라인 시험 가능

## 아키텍처 (모든 launch 공통)
```
cam_front ─► lane_detector ─► pure_pursuit(mux) ─► serial_bridge ─► 아두이노
미션노드(②③④) ──┬─ motion_override      (주행 개입, last-writer-wins)
                └─ motion_override_stop (안전정지 우선 — EMERG/적신호/주차FAIL·WAIT_OBS)
serial_bridge ──► /ultrasonic 수신
```
- pure_pursuit가 `/topic_control_signal` 유일 최종 발행자. stop 채널이 신선(0.5s)하면
  일반 override보다 우선해 (0,0,0) 강제. 두 채널 모두 두절 시 차선추종 복귀 + 아두이노 워치독.

## 빌드 전 확인 (이 Mac에서 검증 못 한 것 — 정직 노트)
1. **colcon build는 우분투에서만 최종 확인** — 여기선 py_compile·msg 필드호환·패키지구조까지만 검증
2. 메시지 필드 호환 ✅ 확인: MotionCommand(int32 steering/left/right_speed), LaneInfo.target_points,
   TargetPoint(int64 x/y), Detection.class_name/bbox, BoundingBox2D.center.position.x·size.x
3. `interfaces_pkg`가 먼저 빌드돼야 함 (colcon 자동 정렬 — 문제 시 `--packages-up-to adc_missions`)
4. usb_cam 파라미터명 버전차 가능 → `--list-params`로 확인
5. 노드 수정은 **미션 폴더에서** → `./sync_nodes.sh` → 재빌드 (패키지 모듈 직접수정 금지)
