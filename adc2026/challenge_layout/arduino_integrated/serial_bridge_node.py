#!/usr/bin/env python3
"""
양방향 아두이노 시리얼 브릿지 (ros2_book serial_sender_node 대체)

  /topic_control_signal (MotionCommand) ──► "s{steer}l{left}r{right}\n" ──► 아두이노
  아두이노 ──► "U d0 d1 d2 d3 d4 d5\n" [cm] ──► /ultrasonic (Float32MultiArray, [m])

- 포트는 하나뿐이므로 송수신을 이 노드 하나가 소유 (serial_sender와 동시 실행 금지)
- 무효 채널(-1/타임아웃)은 9.9m로 발행 → 미션 코드의 유효범위 필터(0.02<v<4.0)가 자동 배제
- baud 115200 (스케치와 일치; 기존 ros2_book은 9600이었음 — 양방향 트래픽 때문에 상향)

오프라인 테스트: python3 serial_bridge_node.py --selftest   (파싱/포맷 검증, 하드웨어 불필요)
"""
import sys

BAUD = 115200
DEFAULT_PORT = '/dev/ttyACM0'   # udev 규칙 적용 시 /dev/arduino
INVALID_M = 9.9                 # 무효 채널 표기 (미션 필터가 배제하는 값)
BOOT_SETTLE_S = 2.5             # 포트 오픈 후 아두이노 부팅 대기 (리셋 시 스케치 기동까지)
RECONNECT_AFTER_FAILS = 25      # 연속 read 실패가 이 이상일 때만 재접속(=아두이노 재리셋)
                                # — 리셋 순간의 일시적 USB 드롭 1~2회로 재접속하면
                                #   재오픈→DTR토글→아두이노 재리셋→다시 드롭... 무한루프.
                                #   (2026-07-08 실차: 바퀴 안 움직임·U라인0의 근본원인)


def format_cmd(steering, left, right):
    return f's{int(steering)}l{int(left)}r{int(right)}\n'


def parse_ultra_line(line):
    """'U d0 .. d5'(cm) → [m] 6개 리스트 | None"""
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
    import serial
    import threading
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from std_msgs.msg import Float32MultiArray
    from interfaces_pkg.msg import MotionCommand

    class SerialBridgeNode(Node):
        def __init__(self):
            super().__init__('serial_bridge_node')
            self.declare_parameter('port', DEFAULT_PORT)
            port = self.get_parameter('port').value
            # 리뷰(2차)#6: 포트 객체를 cmd_cb(executor 스레드)와 read_loop(재접속 시
            # close/재할당)가 공유 — write가 닫히는 중인 포트에 닿지 않게 락으로 보호
            self._ser_lock = threading.Lock()
            self.ser = self._make_serial(port)   # DTR리셋 억제 + 부팅대기 포함
            qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.create_subscription(MotionCommand, 'topic_control_signal',
                                     self.cmd_cb, qos)
            self.pub_ultra = self.create_publisher(Float32MultiArray,
                                                   'ultrasonic', qos)
            self._stop = False
            self._reader = threading.Thread(target=self.read_loop, daemon=True)
            self._reader.start()
            self.get_logger().info(f'serial bridge on {port} @ {BAUD}')

        def _make_serial(self, port):
            # 아두이노 자동리셋(DTR 토글) 억제하며 포트 오픈 + 부팅 대기.
            # DTR 리셋을 억제하면 (재)오픈이 아두이노를 죽이지 않아 재접속 루프가 안 생김.
            import subprocess
            import time as _time
            try:  # HUPCL 끄기 — 닫힘/열림 시 모뎀선을 내리지 않게 (best effort)
                subprocess.run(['stty', '-F', port, '-hupcl'],
                               check=False, timeout=2)
            except Exception:
                pass
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = BAUD
            ser.timeout = 0.2
            try:
                ser.dtr = False   # 오픈 시 DTR 비활성 → 아두이노 리셋 억제
                ser.rts = False
            except Exception:
                pass
            ser.open()
            _time.sleep(BOOT_SETTLE_S)   # 리셋됐을 경우 스케치 기동까지 대기 후 읽기
            try:
                ser.reset_input_buffer()
            except Exception:
                pass
            return ser

        def cmd_cb(self, msg: MotionCommand):
            try:
                with self._ser_lock:
                    self.ser.write(format_cmd(msg.steering, msg.left_speed,
                                              msg.right_speed).encode())
            except (serial.SerialException, OSError) as e:
                self.get_logger().error(f'serial write: {e}')

        def read_loop(self):
            # 일시적 read 드롭(아두이노 리셋 순간 등)엔 재접속하지 않고 재시도한다.
            # 재접속(close+재오픈)은 DTR 토글로 아두이노를 또 리셋시켜, 한 번의 드롭이
            # 무한 리셋 루프로 번지기 때문 (2026-07-08 근본원인). 지속 실패 시에만 재접속.
            import time as _time
            fails = 0
            while not self._stop:
                try:
                    line = self.ser.readline().decode(errors='ignore')
                    fails = 0
                except (serial.SerialException, OSError, TypeError) as e:
                    fails += 1
                    if fails < RECONNECT_AFTER_FAILS:
                        _time.sleep(0.1)   # 일시적 — 같은 포트로 재시도(재리셋 안 함)
                        continue
                    # 지속 실패 → 진짜 단절로 보고 재접속 (이때만 리셋 감수)
                    self.get_logger().error(
                        f'serial read 지속 실패({fails}회): {e} — 재접속')
                    with self._ser_lock:   # close→재할당 구간 락 보호 (write와 경합 방지)
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                        try:
                            self.ser = self._make_serial(
                                self.get_parameter('port').value)
                            self.get_logger().info('serial 재접속 성공')
                            fails = 0
                        except Exception as e2:
                            self.get_logger().error(f'재접속 실패(계속 재시도): {e2}')
                            _time.sleep(1.0)
                    continue
                vals = parse_ultra_line(line)
                if vals is not None:
                    m = Float32MultiArray()
                    m.data = vals
                    self.pub_ultra.publish(m)

        def destroy_node(self):
            self._stop = True
            try:
                with self._ser_lock:
                    self.ser.write(format_cmd(0, 0, 0).encode())  # 종료 시 정지
                    self.ser.close()
            except Exception:
                pass
            super().destroy_node()

    rclpy.init()
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def selftest():
    fails = 0
    checks = [
        ('명령 포맷(후진 음수)', format_cmd(-3, -85, -85) == 's-3l-85r-85\n'),
        ('명령 포맷(전진)', format_cmd(7, 150, 150) == 's7l150r150\n'),
        ('U라인 파싱', parse_ultra_line('U 100 45 -1 30 250 -1')
         == [1.0, 0.45, INVALID_M, 0.30, 2.50, INVALID_M]),
        ('무효 채널이 미션 필터(0.02<v<4.0) 밖', not (0.02 < INVALID_M < 4.0)),
        ('깨진 라인 거부', parse_ultra_line('U 1 2 3') is None
         and parse_ultra_line('X 1 2 3 4 5 6') is None
         and parse_ultra_line('U a 2 3 4 5 6') is None),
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
