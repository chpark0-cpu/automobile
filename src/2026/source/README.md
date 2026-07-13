# 센서 퍼블리셔 노드 (실제 하드웨어)

미션 노드들(`src/*.py`)이 구독하는 센서 토픽을 실제 하드웨어에서 읽어 발행하는
센서별 개별 노드 모음 + 수신 확인용 통합 모니터(subscriber).
패키지 빌드 없이 `python3`로 바로 실행하는 bare 스크립트.

| 파일 | 센서 | 발행 토픽 | 메시지 | 소비 노드 |
|---|---|---|---|---|
| `camera_publisher_node.py` | 전방 카메라 (C920 #1, /dev/video2) | `/cam_front/image_raw` | `sensor_msgs/Image` (bgr8 640x480) | lane_detector, traffic_stop_go |
| `camera_publisher_node.py` | 후방 카메라 (C920 #2, /dev/video4) | `/cam_rear/image_raw` | `sensor_msgs/Image` (bgr8 640x480) | parking_line |
| `lidar_publisher_node.py` | RPLIDAR A1M8 (/dev/ttyUSB0) | `/scan` | `sensor_msgs/LaserScan` (frame_id `laser`) | parking |
| `ultrasonic_publisher_node.py` | 초음파 6채널 (아두이노 /dev/ttyACM0) | `ultrasonic` | `std_msgs/Float32MultiArray` (6개, [m]) | obstacle_avoidance, parking |
| `steering_pot_publisher_node.py` | 핸들 가변저항 (POT 보드 /dev/ttyACM1) | `steering_pot` / `steering_angle` | `std_msgs/Int32` (raw ADC) / `std_msgs/Float32` (deg) | (신규 토픽 — 아직 구독자 없음) |
| `sensor_check_node.py` | (구독 전용 모니터) | — | 위 토픽 6개 전부 구독 | — |

## 시리얼 포트 배치 — 센서마다 전용 포트

| 장치 | 포트 | udev 별칭 |
|---|---|---|
| RPLIDAR A1M8 | `/dev/ttyUSB0` | `/dev/lidar` |
| 초음파 아두이노 (`"U ..."` 라인) | `/dev/ttyACM0` | `/dev/arduino` |
| 조향 POT 보드 (`"P ..."` 라인) | `/dev/ttyACM1` | (udev 규칙 추가 권장, 예: `/dev/steering`) |

- 포트가 전부 달라 **세 시리얼 노드를 동시에 실행 가능**.
- 실제 연결 후 `ls /dev/ttyACM* /dev/ttyUSB*`로 번호를 확인하고
  `-p port:=`로 맞출 것. ACM 번호는 꽂는 순서에 따라 바뀔 수 있으므로
  udev 규칙으로 고정하는 것을 권장.
- ⚠ 기존 `serial_bridge_node`(adc_missions)도 `/dev/ttyACM0`을 사용:
  주행 스택 전체(모터 명령 포함)를 돌릴 때는 serial_bridge가 그 포트를
  소유하고 초음파도 그쪽에서 발행되므로, 이 폴더의 ultrasonic 노드는
  **센서 단독 테스트용**으로만 사용.

## 사전 준비

```bash
source /opt/ros/humble/setup.bash        # ROS2 Humble
sudo usermod -aG dialout $USER           # 시리얼 포트 권한 (최초 1회, 재로그인 필요)
pip3 install pyserial                    # 미설치 시
```

- 카메라 장치 확인: `v4l2-ctl --list-devices`
  - ⚠ USB 카메라 하나가 노드 **2개**를 만듦: index0(짝수 쪽)=영상 캡처,
    index1=메타데이터 — **메타데이터 노드는 열리지 않음** (예: 노트북에서
    /dev/video0+1=내장캠, /dev/video2+3=C920 #1, /dev/video4+5=C920 #2
    → 실제 사용은 video2, video4)
  - 두 C920은 모델명이 같아 by-id 링크가 충돌 → 번호 고정이 필요하면
    USB 포트 위치 기반 **by-path** 경로 사용:
    `ls /dev/v4l/by-path/*video-index0` (index0만 캡처 노드)

## 실행법

모든 명령은 이 폴더(`src/2026/source/`) 기준.

### 1. 전방 카메라 → `/cam_front/image_raw`

USB 포트 위치(by-path) 기준 — 재부팅해도 경로가 안 바뀜 (현재 /dev/video2):

```bash
python3 camera_publisher_node.py --ros-args \
  -p device:=/dev/v4l/by-path/pci-0000:00:14.0-usb-0:3.4.3:1.0-video-index0 \
  -p topic:=/cam_front/image_raw -p frame_id:=cam_front
```

### 2. 후방 카메라 → `/cam_rear/image_raw`

현재 /dev/video4:

```bash
python3 camera_publisher_node.py --ros-args \
  -p device:=/dev/v4l/by-path/pci-0000:00:14.0-usb-0:3.4.4:1.0-video-index0 \
  -p topic:=/cam_rear/image_raw -p frame_id:=cam_rear
```

- 전방/후방이 반대로 나오면 두 명령의 `device` 값만 서로 교환
  (`rqt_image_view`로 영상을 보며 손 흔들어 확인).
- by-path는 **카메라를 항상 같은 USB 포트에 꽂는 전제** — 포트를 옮겼다면
  `ls /dev/v4l/by-path/*video-index0`로 새 경로 확인.
- 간단히 하려면 `-p device:=/dev/video2` / `/dev/video4`처럼 번호로 지정해도
  되지만, 번호는 부팅/연결 순서에 따라 바뀔 수 있음.

파라미터: `device`(장치 경로 또는 인덱스), `topic`, `frame_id`,
`width`(640), `height`(480), `fps`(30.0).
두 대 동시 사용 시 USB 대역폭 때문에 MJPG 포맷을 강제함 — 같은 USB 허브에
몰려 있으면 프레임 드랍 가능, 포트 분산 권장.

### 3. 라이다 → `/scan`

```bash
python3 lidar_publisher_node.py --ros-args -p port:=/dev/ttyUSB0
```

파라미터: `port`, `frame_id`(`laser`).
sllidar_ros2 없이 SCAN 프로토콜을 직접 파싱. 모터는 DTR 핀으로 자동
켜고(시작) 끔(종료). 후방향 장착(yaw 180°) 보정은 미션4 launch의
static TF(base_link→laser)가 담당하므로 이 노드는 라이다 프레임 그대로 발행.

### 4. 초음파 6채널 → `ultrasonic`

```bash
python3 ultrasonic_publisher_node.py --ros-args -p port:=/dev/ttyACM0
```

아두이노가 보내는 `"U d0 d1 d2 d3 d4 d5\n"`(cm) 라인을 [m]로 변환해 발행.
채널: `data[0..2]`=전방 좌/중/우, `data[3..4]`=후방 좌/우, `data[5]`=예비.
무효 채널은 9.9m (미션 필터 0.02<v<4.0가 자동 배제).
**QoS RELIABLE 고정** — obstacle_avoidance가 RELIABLE로 구독하므로
BEST_EFFORT면 데이터가 아예 안 감.

### 5. 핸들 가변저항 → `steering_pot` + `steering_angle`

```bash
python3 steering_pot_publisher_node.py --ros-args -p port:=/dev/ttyACM1 \
  -p adc_left:=460.0 -p adc_right:=352.0
```

두 토픽 동시 발행: `steering_pot`(Int32, raw ADC 0~1023),
`steering_angle`(Float32, deg — 기본 캘리브레이션 460→+20°, 352→-20°, 클램프).
캘리브레이션 기본값은 ros2_book 레퍼런스 차량 값 — 실차 POT 장착 후 실측
교체 필요.

**⚠ POT 보드 펌웨어 필요**: 전용 보드(/dev/ttyACM1)가 `"P <adc>\n"` 라인을
보내야 함. POT을 A2에 연결하고 아래 스케치 업로드 (50Hz):

```cpp
void setup() { Serial.begin(115200); }
void loop()  { Serial.print("P "); Serial.println(analogRead(A2)); delay(20); }
```

### 6. 수신 확인 모니터 (subscriber) — 다 켠 뒤 이걸로 검증

```bash
python3 sensor_check_node.py
```

위 토픽 6개를 전부 구독해서 1초마다 상태를 출력:

```
──────── 센서 수신 상태 (t+4s) ────────
/cam_front/image_raw   [OK]    29.8Hz n=119    640x480 bgr8
/cam_rear/image_raw    [대기]   0.0Hz n=0      (아직 수신 없음)
/scan                  [OK]     5.4Hz n=21     유효 214/360점, 최근접 0.48m @ 173°
ultrasonic             [OK]    10.0Hz n=40     전방 0.52/0.60/0.48 후방 1.20/-- 예비 --
steering_pot           [OK]    20.0Hz n=80     ADC 407
steering_angle         [끊김]   0.0Hz n=28     마지막 3.1s 전 | +0.2°
```

- `[OK]` 최근 2초 내 수신 중 / `[대기]` 아직 수신 없음 /
  `[끊김]` 2초 이상 두절 (마지막 수신 경과 표시)
- 구독 QoS는 전부 BEST_EFFORT라 어떤 퍼블리셔(RELIABLE/BE)와도 매칭됨
- 초음파 요약에서 무효값(9.9)은 `--`로 표시

## 오프라인 셀프테스트 (하드웨어 불필요)

```bash
python3 camera_publisher_node.py --selftest
python3 lidar_publisher_node.py --selftest
python3 ultrasonic_publisher_node.py --selftest
python3 steering_pot_publisher_node.py --selftest
python3 sensor_check_node.py --selftest
```

## 개별 토픽 확인 (ros2 CLI)

```bash
ros2 topic hz /cam_front/image_raw     # ≈30Hz
ros2 topic hz /cam_rear/image_raw      # ≈30Hz
ros2 topic hz /scan                    # ≈5.5Hz (A1 회전수)
ros2 topic echo ultrasonic             # 6개 float [m], 무효=9.9
ros2 topic echo steering_pot           # raw ADC
ros2 topic echo steering_angle         # deg
ros2 run rqt_image_view rqt_image_view # 카메라 영상 눈으로 확인
```
