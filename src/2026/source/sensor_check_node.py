#!/usr/bin/env python3
"""
센서 수신 확인(모니터) 노드 — 퍼블리셔들이 제대로 쏘는지 구독으로 검증

구독 토픽 (이 폴더의 퍼블리셔 노드들이 발행하는 전부):
  /cam_front/image_raw  sensor_msgs/Image
  /cam_rear/image_raw   sensor_msgs/Image
  /scan                 sensor_msgs/LaserScan
  ultrasonic            std_msgs/Float32MultiArray (6채널 [m])
  steering_pot          std_msgs/Int32   (raw ADC)
  steering_angle        std_msgs/Float32 (deg)

1초마다 토픽별 상태 한 줄씩 출력:
  [OK]   최근 2초 내 수신 중 — Hz, 누적 수신수, 최근 값 요약
  [대기]  아직 한 번도 수신 없음
  [끊김]  수신되다가 2초 이상 두절 (마지막 수신 경과 표시)

- 구독 QoS는 전부 BEST_EFFORT: RELIABLE 퍼블리셔(이 폴더 노드들)와도,
  BEST_EFFORT 퍼블리셔(sllidar 등 실드라이버)와도 항상 매칭됨
  (반대로 RELIABLE 구독이면 BE 퍼블리셔와 매칭 실패)
- 이미지는 픽셀 변환 없이 헤더(WxH/인코딩)만 읽음 — CPU 부담 없음

실행:
  python3 sensor_check_node.py
오프라인 테스트: python3 sensor_check_node.py --selftest (하드웨어 불필요)
"""
import math
import sys

WINDOW_S = 5.0   # Hz 계산 창
STALE_S = 2.0    # 이 시간 넘게 무수신이면 [끊김]
INVALID_LO, INVALID_HI = 0.02, 4.0   # 초음파 유효범위 (미션 필터와 동일)


def hz_of(stamps, now, window=WINDOW_S):
    """최근 window초 수신 시각 리스트 → Hz (2개 미만이면 0)."""
    recent = [t for t in stamps if now - t <= window]
    if len(recent) < 2:
        return 0.0
    span = recent[-1] - recent[0]
    return (len(recent) - 1) / span if span > 0 else 0.0


def fmt_ultra(vals):
    """6채널 [m] → '전방 0.52/0.60/0.48 후방 1.20/-- 예비 --' (무효는 --)."""
    def f(v):
        return f'{v:.2f}' if INVALID_LO < v < INVALID_HI else '--'
    v = list(vals) + [float('nan')] * (6 - len(vals))
    return (f'전방 {f(v[0])}/{f(v[1])}/{f(v[2])} '
            f'후방 {f(v[3])}/{f(v[4])} 예비 {f(v[5])}')


def scan_summary(ranges, angle_min, angle_increment):
    """LaserScan → (유효점수, 최근접거리 m|None, 최근접각도 deg|None)."""
    best_d, best_i, n_ok = None, None, 0
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= 0.0:
            continue
        n_ok += 1
        if best_d is None or r < best_d:
            best_d, best_i = r, i
    if best_d is None:
        return 0, None, None
    ang = math.degrees(angle_min + best_i * angle_increment) % 360.0
    return n_ok, best_d, ang


def ros_main():
    import time
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import Float32MultiArray, Int32, Float32

    class SensorCheckNode(Node):
        def __init__(self):
            super().__init__('sensor_check_node')
            qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            # 토픽별 상태: 수신시각 리스트(창 내), 누적수, 최근값 요약문
            self.stat = {}
            for name in ('/cam_front/image_raw', '/cam_rear/image_raw',
                         '/scan', 'ultrasonic', 'steering_pot',
                         'steering_angle'):
                self.stat[name] = {'stamps': [], 'count': 0, 'detail': ''}

            def img_cb(name):
                def cb(msg):
                    self._mark(name, f'{msg.width}x{msg.height} '
                                     f'{msg.encoding or "(인코딩없음)"}')
                return cb
            self.create_subscription(Image, '/cam_front/image_raw',
                                     img_cb('/cam_front/image_raw'), qos)
            self.create_subscription(Image, '/cam_rear/image_raw',
                                     img_cb('/cam_rear/image_raw'), qos)
            self.create_subscription(LaserScan, '/scan', self.scan_cb, qos)
            self.create_subscription(Float32MultiArray, 'ultrasonic',
                                     self.ultra_cb, qos)
            self.create_subscription(Int32, 'steering_pot',
                                     self.pot_cb, qos)
            self.create_subscription(Float32, 'steering_angle',
                                     self.angle_cb, qos)
            self._t0 = time.monotonic()
            self.create_timer(1.0, self.report)
            print('센서 수신 모니터 시작 — 1초마다 상태 출력 (Ctrl+C로 종료)')

        def _mark(self, name, detail):
            import time as _t
            now = _t.monotonic()
            s = self.stat[name]
            s['stamps'] = [t for t in s['stamps']
                           if now - t <= WINDOW_S] + [now]
            s['count'] += 1
            s['detail'] = detail

        def scan_cb(self, msg):
            n_ok, d, ang = scan_summary(msg.ranges, msg.angle_min,
                                        msg.angle_increment)
            if d is None:
                detail = f'유효 0/{len(msg.ranges)}점 (전부 inf?)'
            else:
                detail = (f'유효 {n_ok}/{len(msg.ranges)}점, '
                          f'최근접 {d:.2f}m @ {ang:.0f}°')
            self._mark('/scan', detail)

        def ultra_cb(self, msg):
            self._mark('ultrasonic', fmt_ultra(msg.data))

        def pot_cb(self, msg):
            self._mark('steering_pot', f'ADC {msg.data}')

        def angle_cb(self, msg):
            self._mark('steering_angle', f'{msg.data:+.1f}°')

        def report(self):
            import time as _t
            now = _t.monotonic()
            lines = [f'──────── 센서 수신 상태 (t+{now - self._t0:.0f}s) '
                     f'────────']
            for name, s in self.stat.items():
                if s['count'] == 0:
                    state, extra = '[대기]', '(아직 수신 없음)'
                elif now - s['stamps'][-1] > STALE_S:
                    state = '[끊김]'
                    extra = (f'마지막 {now - s["stamps"][-1]:.1f}s 전 | '
                             f'{s["detail"]}')
                else:
                    state, extra = '[OK]  ', s['detail']
                hz = hz_of(s['stamps'], now)
                lines.append(f'{name:<22} {state} {hz:5.1f}Hz '
                             f'n={s["count"]:<6} {extra}')
            print('\n'.join(lines), flush=True)

    rclpy.init()
    node = SensorCheckNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # Ctrl+C / launch 종료(SIGTERM) 모두 조용히
    finally:
        node.destroy_node()
        if rclpy.ok():   # SIGTERM 등으로 이미 종료됐으면 이중호출 금지
            rclpy.shutdown()


def selftest():
    inf = float('inf')
    n_ok, d, ang = scan_summary([inf, 2.0, 0.5, inf], 0.0,
                                math.radians(1.0))
    fails = 0
    checks = [
        ('Hz 계산(10Hz)', abs(hz_of([0.0, 0.1, 0.2, 0.3], 0.3) - 10.0) < 1e-6),
        ('수신 1개면 0Hz', hz_of([0.0], 0.5) == 0.0),
        ('창 밖 스탬프 배제', hz_of([0.0, 0.1, 6.0, 6.1], 6.1) > 5.0),
        ('초음파 포맷(무효=--)',
         fmt_ultra([0.52, 0.60, 9.9, 1.20, 9.9, 9.9])
         == '전방 0.52/0.60/-- 후방 1.20/-- 예비 --'),
        ('초음파 채널 부족 허용', '--' in fmt_ultra([0.5])),
        ('스캔 요약(유효/최근접)', n_ok == 2 and d == 0.5 and abs(ang - 2.0) < 1e-6),
        ('스캔 전부 inf', scan_summary([inf, inf], 0.0, 0.1) == (0, None, None)),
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
