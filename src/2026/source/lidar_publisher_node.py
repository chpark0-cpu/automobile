#!/usr/bin/env python3
"""
RPLIDAR A1M8 라이다 퍼블리셔 노드 (실제 하드웨어 — pyserial 직접 구동)

  /dev/ttyUSB0 (115200) ──► sensor_msgs/LaserScan ──► /scan (frame_id: laser)

- sllidar_ros2 드라이버 없이 표준 SCAN 프로토콜(0xA5 0x20)을 직접 파싱
- 모터: USB 어댑터의 DTR 핀이 MOTOCTL — DTR=False면 회전, True면 정지
- 측정 노드(5바이트) 검증비트(S^!S, C)로 스트림 재동기화
- RPLIDAR 원시각도는 시계방향(CW) — REP-103(반시계 CCW, x=전방)에 맞게
  미러 매핑해서 360빈 ranges로 발행 (빈 빈은 inf → parking_node의
  isfinite 필터가 자동 배제)
- 소비자: parking_node(/scan, BEST_EFFORT 구독) — RELIABLE 발행으로 호환
- 장착(후방향 yaw 180°)은 미션4 launch의 static TF(base_link→laser) 담당,
  이 노드는 라이다 자체 프레임 기준 그대로 발행

실행:
  python3 lidar_publisher_node.py --ros-args -p port:=/dev/ttyUSB0
오프라인 테스트: python3 lidar_publisher_node.py --selftest (하드웨어 불필요)
"""
import math
import sys

BAUD = 115200
DEFAULT_PORT = '/dev/ttyUSB0'   # udev 규칙 적용 시 /dev/lidar
FRAME_ID = 'laser'
N_BINS = 360                    # A1 Standard 모드 ≈ 360샘플/회전
RANGE_MIN, RANGE_MAX = 0.15, 12.0

CMD_STOP = b'\xa5\x25'
CMD_RESET = b'\xa5\x40'
CMD_SCAN = b'\xa5\x20'
SCAN_DESCRIPTOR = b'\xa5\x5a\x05\x00\x00\x40\x81'


def parse_node(b):
    """5바이트 측정 노드 → (new_scan, quality, angle_deg, dist_m) | None(비정렬).

    b0: bit0=S(새 회전), bit1=!S, bit2-7=quality
    b1: bit0=C(항상 1), bit1-7=angle 하위  b2: angle 상위 (q6, /64=deg)
    b3,b4: distance (q2, /4=mm)
    """
    s = b[0] & 0x01
    ns = (b[0] >> 1) & 0x01
    if s == ns or not (b[1] & 0x01):
        return None
    quality = b[0] >> 2
    angle_deg = ((b[1] >> 1) | (b[2] << 7)) / 64.0
    dist_m = ((b[3] | (b[4] << 8)) / 4.0) / 1000.0
    return bool(s), quality, angle_deg, dist_m


def build_ranges(points, n_bins=N_BINS):
    """1회전 측정 리스트 [(quality, angle_deg, dist_m)] → CCW ranges 배열.

    CW 원시각도를 CCW로 미러(idx = (n - bin) % n), 무효(dist=0/quality=0)
    제외, 같은 빈 중복 시 근거리 우선(안전측).
    """
    ranges = [float('inf')] * n_bins
    for quality, angle_deg, dist_m in points:
        if quality == 0 or dist_m <= 0.0:
            continue
        b = int(round(angle_deg * n_bins / 360.0)) % n_bins
        idx = (n_bins - b) % n_bins
        if dist_m < ranges[idx]:
            ranges[idx] = dist_m
    return ranges


def ros_main():
    import time
    import threading
    import serial
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from sensor_msgs.msg import LaserScan

    class LidarPublisherNode(Node):
        def __init__(self):
            super().__init__('lidar_publisher_node')
            self.declare_parameter('port', DEFAULT_PORT)
            self.declare_parameter('frame_id', FRAME_ID)
            self.frame_id = self.get_parameter('frame_id').value
            qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.pub = self.create_publisher(LaserScan, '/scan', qos)
            self.ser = None
            self._stop = False
            self._last_pub = time.monotonic()
            self._reader = threading.Thread(target=self.read_loop,
                                            daemon=True)
            self._reader.start()

        # ---------------- 시리얼/프로토콜 ----------------
        def _connect(self):
            import serial as _serial
            port = self.get_parameter('port').value
            self.ser = _serial.Serial(port, BAUD, timeout=1.0)
            self.ser.dtr = False          # 모터 ON (DTR=MOTOCTL, low=회전)
            self.ser.write(CMD_RESET)     # 초기상태 통일
            import time as _t
            _t.sleep(0.8)                 # 리셋 배너 출력 대기
            self.ser.reset_input_buffer()
            self.ser.write(CMD_SCAN)
            desc = self.ser.read(len(SCAN_DESCRIPTOR))
            if desc != SCAN_DESCRIPTOR:
                raise IOError(f'SCAN 디스크립터 불일치: {desc.hex()}')
            self.get_logger().info(f'lidar 스캔 시작: {port} @ {BAUD}')

        def read_loop(self):
            import time as _t
            buf = b''
            points = []
            while not self._stop:
                if self.ser is None:
                    try:
                        self._connect()
                        buf, points = b'', []
                    except Exception as e:
                        self.get_logger().error(
                            f'lidar 접속 실패: {e} — 1s 후 재시도')
                        self._close()
                        _t.sleep(1.0)
                        continue
                try:
                    chunk = self.ser.read(max(5, self.ser.in_waiting))
                except Exception as e:
                    self.get_logger().error(f'lidar read 실패: {e} — 재접속')
                    self._close()
                    continue
                buf += chunk
                while len(buf) >= 5:
                    node = parse_node(buf[:5])
                    if node is None:
                        buf = buf[1:]     # 검증비트 불일치 → 1바이트 재동기
                        continue
                    buf = buf[5:]
                    new_scan, quality, angle_deg, dist_m = node
                    if new_scan and points:
                        self.publish_scan(points)
                        points = []
                    points.append((quality, angle_deg, dist_m))

        def _close(self):
            try:
                if self.ser is not None:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None

        # ---------------- 발행 ----------------
        def publish_scan(self, points):
            import time as _t
            now = _t.monotonic()
            scan_time = max(now - self._last_pub, 1e-3)
            self._last_pub = now
            msg = LaserScan()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.angle_min = 0.0
            msg.angle_increment = 2.0 * math.pi / N_BINS
            msg.angle_max = msg.angle_increment * (N_BINS - 1)
            msg.scan_time = scan_time
            msg.time_increment = scan_time / N_BINS
            msg.range_min = RANGE_MIN
            msg.range_max = RANGE_MAX
            msg.ranges = build_ranges(points)
            self.pub.publish(msg)

        def destroy_node(self):
            self._stop = True
            try:
                if self.ser is not None:
                    self.ser.write(CMD_STOP)
                    self.ser.dtr = True   # 모터 OFF
                    self.ser.close()
            except Exception:
                pass
            super().destroy_node()

    rclpy.init()
    node = LidarPublisherNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # Ctrl+C / launch 종료(SIGTERM) 모두 조용히
    finally:
        node.destroy_node()
        if rclpy.ok():   # SIGTERM 등으로 이미 종료됐으면 이중호출 금지
            rclpy.shutdown()


def selftest():
    def make(s, angle_deg, dist_mm, quality=47):
        b0 = (quality << 2) | ((0 if s else 1) << 1) | (1 if s else 0)
        a = int(angle_deg * 64)
        b1 = ((a & 0x7F) << 1) | 0x01
        b2 = (a >> 7) & 0xFF
        d = int(dist_mm * 4)
        return bytes([b0, b1, b2, d & 0xFF, (d >> 8) & 0xFF])

    n = parse_node(make(True, 90.0, 1500))
    r = build_ranges([(47, 90.0, 1.5)])
    r2 = build_ranges([(47, 10.0, 2.0), (47, 10.0, 1.0)])  # 같은 빈 중복
    fails = 0
    checks = [
        ('새회전 플래그', n is not None and n[0] is True),
        ('각도 파싱(90°)', n is not None and abs(n[2] - 90.0) < 0.02),
        ('거리 파싱(1.5m)', n is not None and abs(n[3] - 1.5) < 1e-6),
        ('검증비트 불일치 거부', parse_node(b'\x03\x01\x00\x00\x00') is None
         and parse_node(b'\x01\x00\x00\x00\x00') is None),
        ('CW→CCW 미러(90°→270번빈)',
         r[270] == 1.5 and math.isinf(r[90])),
        ('0°는 0번빈', build_ranges([(47, 0.0, 1.0)])[0] == 1.0),
        ('무효(dist=0) 배제', math.isinf(build_ranges([(47, 45.0, 0.0)])[315])),
        ('중복 빈은 근거리 우선', r2[350] == 1.0),
    ]
    for name, ok in checks:
        fails += not ok
        print(f'[{"OK" if ok else "FAIL"}] {name}')
    print(f'\n결과: {len(checks) - fails}/{len(checks)} 통과')
    return 1 if fails else 0


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        sys.exit(selftest())
    ros_main()
