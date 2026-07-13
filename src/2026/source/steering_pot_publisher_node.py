#!/usr/bin/env python3
"""
핸들 가변저항(조향 POT) 퍼블리셔 노드 (실제 하드웨어 — 아두이노 시리얼)

  아두이노 ──► "P <adc>\n" (0~1023) ──► steering_pot   (std_msgs/Int32,  raw ADC)
                                     └► steering_angle (std_msgs/Float32, 도[deg])

- 두 토픽을 동시 발행: raw 값(캘리브레이션/디버그용)과 변환된 조향각(소비용)
- ADC→각도 선형 매핑 (HANDOFF.md의 A2 핀 캘리브레이션 상수 기본값):
    adc_left=460 → +20°(좌),  adc_right=352 → -20°(우), 범위 밖은 클램프
  실차 POT 장착 후 캘리브레이션 값으로 파라미터 교체 필요 📏
- ⚠ 현재 arduino_integrated.ino는 POT 미장착으로 "P" 라인을 보내지 않음.
  펌웨어 loop()에 아래 두 줄 추가 필요 (POT을 A2에 연결):
    Serial.print("P "); Serial.println(analogRead(A2));
- "P" 이외의 라인(예: 초음파 "U" 라인)은 무시 — 스트림이 섞여도 파싱 안전
- 센서별 전용 포트 운용: 이 노드는 POT 보드 /dev/ttyACM1 전용.
  초음파 아두이노(/dev/ttyACM0)와 포트가 달라 동시 실행 가능 (README 참고)

실행:
  python3 steering_pot_publisher_node.py --ros-args -p port:=/dev/ttyACM1
오프라인 테스트: python3 steering_pot_publisher_node.py --selftest (하드웨어 불필요)
"""
import sys

BAUD = 115200
DEFAULT_PORT = '/dev/ttyACM1'   # POT 전용 보드 (초음파 아두이노와 별도 포트)
# ros2_book 레퍼런스 차량의 A2 캘리브레이션 상수 (실측 후 교체)
ADC_LEFT, ADC_RIGHT = 460.0, 352.0
ANGLE_LEFT_DEG, ANGLE_RIGHT_DEG = 20.0, -20.0


def parse_pot_line(line):
    """'P <adc>' → int(0~1023) | None."""
    parts = line.strip().split()
    if len(parts) != 2 or parts[0] != 'P':
        return None
    try:
        adc = int(parts[1])
    except ValueError:
        return None
    return adc if 0 <= adc <= 1023 else None


def adc_to_deg(adc, adc_left=ADC_LEFT, adc_right=ADC_RIGHT,
               angle_left=ANGLE_LEFT_DEG, angle_right=ANGLE_RIGHT_DEG):
    """ADC → 조향각[deg] 선형 매핑 + 클램프."""
    t = (adc - adc_right) / (adc_left - adc_right)
    deg = angle_right + t * (angle_left - angle_right)
    lo, hi = min(angle_left, angle_right), max(angle_left, angle_right)
    return max(lo, min(hi, deg))


def ros_main():
    import threading
    import serial
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from std_msgs.msg import Int32, Float32

    class SteeringPotPublisherNode(Node):
        def __init__(self):
            super().__init__('steering_pot_publisher_node')
            self.declare_parameter('port', DEFAULT_PORT)
            self.declare_parameter('adc_left', ADC_LEFT)
            self.declare_parameter('adc_right', ADC_RIGHT)
            self.declare_parameter('angle_left_deg', ANGLE_LEFT_DEG)
            self.declare_parameter('angle_right_deg', ANGLE_RIGHT_DEG)
            port = self.get_parameter('port').value
            self.cal = (self.get_parameter('adc_left').value,
                        self.get_parameter('adc_right').value,
                        self.get_parameter('angle_left_deg').value,
                        self.get_parameter('angle_right_deg').value)
            self.ser = serial.Serial(port, BAUD, timeout=0.2)
            qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.pub_raw = self.create_publisher(Int32, 'steering_pot', qos)
            self.pub_deg = self.create_publisher(Float32, 'steering_angle',
                                                 qos)
            self._stop = False
            self._reader = threading.Thread(target=self.read_loop,
                                            daemon=True)
            self._reader.start()
            self.get_logger().info(
                f'steering pot on {port} @ {BAUD} '
                f'(cal: {self.cal[0]:.0f}→{self.cal[2]:+.0f}°, '
                f'{self.cal[1]:.0f}→{self.cal[3]:+.0f}°)')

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
                adc = parse_pot_line(line)
                if adc is None:
                    continue
                raw = Int32()
                raw.data = adc
                self.pub_raw.publish(raw)
                deg = Float32()
                deg.data = float(adc_to_deg(adc, *self.cal))
                self.pub_deg.publish(deg)

        def destroy_node(self):
            self._stop = True
            try:
                self.ser.close()
            except Exception:
                pass
            super().destroy_node()

    rclpy.init()
    node = SteeringPotPublisherNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # Ctrl+C / launch 종료(SIGTERM) 모두 조용히
    finally:
        node.destroy_node()
        if rclpy.ok():   # SIGTERM 등으로 이미 종료됐으면 이중호출 금지
            rclpy.shutdown()


def selftest():
    mid = (ADC_LEFT + ADC_RIGHT) / 2
    fails = 0
    checks = [
        ('P라인 파싱', parse_pot_line('P 407') == 407),
        ('범위 밖 ADC 거부', parse_pot_line('P 2000') is None
         and parse_pot_line('P -1') is None),
        ('깨진 라인 거부', parse_pot_line('P') is None
         and parse_pot_line('P a') is None
         and parse_pot_line('U 1 2 3 4 5 6') is None),
        ('좌 최대(460→+20°)', abs(adc_to_deg(460) - 20.0) < 1e-9),
        ('우 최대(352→-20°)', abs(adc_to_deg(352) + 20.0) < 1e-9),
        ('중앙(406→0°)', abs(adc_to_deg(mid)) < 1e-9),
        ('범위 밖 클램프', adc_to_deg(1023) == 20.0
         and adc_to_deg(0) == -20.0),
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
