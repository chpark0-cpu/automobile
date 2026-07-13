#!/usr/bin/env python3
"""
초음파 6채널 퍼블리셔 노드 (실제 하드웨어 — 아두이노 시리얼)

  아두이노 ──► "U d0 d1 d2 d3 d4 d5\n" [cm] ──► ultrasonic (Float32MultiArray, [m])

- 채널 맵 (arduino_integrated.ino 기준):
    data[0..2] = 전방 좌/중/우, data[3..4] = 후방 좌/우, data[5] = 예비
- 무효 채널(-1/타임아웃)은 9.9m로 발행 → 미션 코드의 유효범위 필터
  (0.02<v<4.0)가 자동 배제
- QoS RELIABLE 필수: obstacle_avoidance_node가 RELIABLE로 구독하므로
  BEST_EFFORT 발행이면 매칭 자체가 안 됨 (parking_node의 BE 구독과도 호환)
- "U" 이외의 라인(예: 조향 "P" 라인)은 무시 — 스트림이 섞여도 파싱 안전
- 센서별 전용 포트 운용: 이 노드는 초음파 아두이노 /dev/ttyACM0 전용,
  조향 POT 보드는 /dev/ttyACM1 — 서로 겹치지 않아 동시 실행 가능.
  단 같은 포트를 쓰는 serial_bridge_node(adc_missions)와는 동시 실행 금지
  (README 참고)

실행:
  python3 ultrasonic_publisher_node.py --ros-args -p port:=/dev/ttyACM0
오프라인 테스트: python3 ultrasonic_publisher_node.py --selftest (하드웨어 불필요)
"""
import sys

BAUD = 115200
DEFAULT_PORT = '/dev/ttyACM0'   # udev 규칙 적용 시 /dev/arduino
INVALID_M = 9.9                 # 무효 채널 표기 (미션 필터가 배제하는 값)


def parse_ultra_line(line):
    """'U d0 .. d5'(cm) → [m] 6개 리스트 | None (serial_bridge_node와 동일)."""
    parts = line.strip().split()
    if len(parts) != 7 or parts[0] != 'U':
        return None
    out = []
    for p in parts[1:]:
        try:
            cm = int(p)
        except ValueError:
            return None
        out.append(INVALID_M if cm < 0 else cm / 100.0)
    return out


def ros_main():
    import time
    import threading
    import serial
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from std_msgs.msg import Float32MultiArray

    class UltrasonicPublisherNode(Node):
        def __init__(self):
            super().__init__('ultrasonic_publisher_node')
            self.declare_parameter('port', DEFAULT_PORT)
            port = self.get_parameter('port').value
            self.ser = serial.Serial(port, BAUD, timeout=0.2)
            qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.pub = self.create_publisher(Float32MultiArray,
                                             'ultrasonic', qos)
            self._stop = False
            self._reader = threading.Thread(target=self.read_loop,
                                            daemon=True)
            self._reader.start()
            self.get_logger().info(f'ultrasonic on {port} @ {BAUD}')

        def read_loop(self):
            # 포트 사망 시 busy-spin 금지 — 에러 로그 + 1s 백오프 재접속
            # (serial_bridge_node의 read_loop 패턴 재사용)
            import time as _time
            while not self._stop:
                try:
                    line = self.ser.readline().decode(errors='ignore')
                except (serial.SerialException, OSError, TypeError) as e:
                    self.get_logger().error(f'serial read 실패: {e} — 1s 후 재접속')
                    _time.sleep(1.0)
                    try:
                        self.ser.close()
                    except Exception:
                        pass
                    try:
                        self.ser = serial.Serial(
                            self.get_parameter('port').value, BAUD,
                            timeout=0.2)
                        self.get_logger().info('serial 재접속 성공')
                    except Exception as e2:
                        self.get_logger().error(f'재접속 실패(계속 재시도): {e2}')
                    continue
                vals = parse_ultra_line(line)
                if vals is not None:
                    m = Float32MultiArray()
                    m.data = vals
                    self.pub.publish(m)

        def destroy_node(self):
            self._stop = True
            try:
                self.ser.close()
            except Exception:
                pass
            super().destroy_node()

    rclpy.init()
    node = UltrasonicPublisherNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # Ctrl+C / launch 종료(SIGTERM) 모두 조용히
    finally:
        node.destroy_node()
        if rclpy.ok():   # SIGTERM 등으로 이미 종료됐으면 이중호출 금지
            rclpy.shutdown()


def selftest():
    fails = 0
    checks = [
        ('U라인 파싱', parse_ultra_line('U 100 45 -1 30 250 -1')
         == [1.0, 0.45, INVALID_M, 0.30, 2.50, INVALID_M]),
        ('무효 채널이 미션 필터(0.02<v<4.0) 밖', not (0.02 < INVALID_M < 4.0)),
        ('깨진 라인 거부', parse_ultra_line('U 1 2 3') is None
         and parse_ultra_line('X 1 2 3 4 5 6') is None
         and parse_ultra_line('U a 2 3 4 5 6') is None),
        ('P라인(조향) 무시', parse_ultra_line('P 407') is None),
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
