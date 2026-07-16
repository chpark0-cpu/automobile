#!/usr/bin/env python3
"""
(c) 카메라 차선 기반 로컬 Pure-Pursuit 조향 노드 (ROS2 Humble)

F1TENTH pure_pursuit(ROS1 + 전역 위치추정 의존)에서 조향 수식만 가져와,
우리 대회 구성(무인코더/무IMU, 전방 웹캠 차선검출, 아커만 ±20°, 축거 0.55m)에 맞춘
"로컬" pure-pursuit. 전역 localization 없이, 차선검출이 주는 차량좌표계 타겟점만으로
lookahead 조향각을 계산한다.

입력  : /yolov8_lane_info (LaneInfo)  ← 보유 lane_info_extractor_node가 발행
        (target_points: 이미지/차량좌표계 상의 차선중앙 점들)
출력  : /topic_control_signal (MotionCommand: steering[-7..7], left_speed, right_speed)
        ← 보유 serial_sender_node가 아두이노로 전달 ("s{steer}l{L}r{R}")

의존  : rclpy, interfaces_pkg(보유), numpy
주의  : 픽셀→미터 스케일(PX_PER_M)과 CAR_BUMPER_PX는 실제 카메라 장착 후 캘리브 필요.
        속도는 무인코더라 개루프 PWM(곡률 기반 스케줄).
"""
import math
import os
import csv
import time
import datetime
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSDurabilityPolicy, QoSReliabilityPolicy

from interfaces_pkg.msg import LaneInfo, MotionCommand


# ---------------- 차량/카메라 파라미터 (실측 후 조정) ----------------
WHEELBASE_M = 0.55           # 축거
STEER_LIMIT_DEG = 20.0       # 전륜 최대 조향각 (±20°)
STEER_CMD_MAX = 7            # 아두이노 조향 명령 단수 (±7 = ±20°에 매핑)

# 좌표계: lane_detector의 BEV(320×240) 픽셀 프레임 — 두 노드 기본값 정합 (리뷰#4)
#   이전 기본값 (320,179)/320.0은 원근 이미지 관례라 BEV 타겟과 모순 → 전방거리 전부
#   음수로 걸러져 무유도 직진하는 확정 오동작이었음
BEV_W, BEV_H = 320, 240      # lane_detector와 동일하게 유지
CAR_CENTER_PX = (BEV_W // 2, BEV_H - 1)   # BEV 하단 중앙 = 앞범퍼 (160, 239)
PX_PER_M = 176.0             # 차선폭 150px/0.85m에서 유도한 정합 기본값 — 📏 실측 교체
LOST_STOP_N = 15             # 리뷰#9: 차선 연속 소실 이 횟수(≈0.5s@30fps) 이상 → 정지

# Pure-Pursuit lookahead (속도 적응형)
LD_MIN_M = 0.35
LD_MAX_M = 1.20
LD_GAIN = 0.25               # ld = clamp(LD_GAIN * speed_proxy, min, max)

# 개루프 속도 스케줄 (무인코더 → PWM 명령값 자체가 속도 proxy)
# 📏 실차: 배터리 등 하중으로 정지마찰이 커서 PWM 90은 출발 불가 → 최저 130으로 상향
#    (2026-07-08 실측: 차체 내린 상태에서 90 출발 실패, 130~에서 구동 확인)
SPEED_STRAIGHT = 150         # 직선 PWM (0..255)
SPEED_CURVE = 130            # 급커브 PWM (출발 가능한 하한)
CURVE_STEER_DEG_FOR_MIN = 14.0   # 이 조향각 이상이면 최저속


class LanePurePursuitNode(Node):
    def __init__(self):
        super().__init__('lane_pure_pursuit_node')
        qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                         history=QoSHistoryPolicy.KEEP_LAST,
                         durability=QoSDurabilityPolicy.VOLATILE, depth=1)
        self.sub = self.create_subscription(LaneInfo, 'yolov8_lane_info',
                                            self.lane_cb, qos)
        # 미션층 개입 채널: ②회피 S-턴 / ③적신호 정지 등이 MotionCommand를 보내면
        # 최근 OVERRIDE_TIMEOUT_S 이내 수신분에 한해 차선추종 대신 그대로 통과(mux)
        self.sub_ovr = self.create_subscription(MotionCommand, 'motion_override',
                                                self.override_cb, qos)
        # 리뷰(2차)#4: 안전정지 우선 채널 — 일반 override는 last-writer-wins라
        # 두 미션 노드 동시 활성 시(통합 리허설 등) 정지 명령이 주행 명령에 덮일 수
        # 있음. stop 채널이 신선하면 내용과 무관하게 (0,0,0)을 강제 발행.
        self.sub_stop = self.create_subscription(MotionCommand,
                                                 'motion_override_stop',
                                                 self.stop_cb, qos)
        self.pub = self.create_publisher(MotionCommand, 'topic_control_signal', qos)
        self._last_steer_deg = 0.0
        self._override_msg = None
        self._override_time = None
        self._stop_time = None
        self._lost = 0
        # 리뷰#6: override 전달을 lane_cb(카메라 생존)에 묶지 않고 독립 타이머로 —
        # 미션④ 주차 중 전방캠/차선노드가 죽어도 제어 경로 유지
        self._ovr_timer = self.create_timer(0.05, self._ovr_tick)   # 20Hz

        # ---- 주행 데이터 로그 (CSV, 나중 분석용) ----
        # 매 제어결정마다 1행 append. 라인버퍼라 Ctrl+C/강제종료돼도 보존됨.
        log_dir = os.path.expanduser(
            self.declare_parameter('log_dir', '~/auto_ws/drive_logs').value)
        os.makedirs(log_dir, exist_ok=True)
        fn = os.path.join(
            log_dir, datetime.datetime.now().strftime('drive_%Y%m%d_%H%M%S.csv'))
        self._logf = open(fn, 'w', buffering=1, newline='')
        self._logw = csv.writer(self._logf)
        self._logw.writerow(
            ['t_iso', 't_mono', 'mode', 'n_pts', 'goal_x_fwd_m', 'goal_y_left_m',
             'ld_m', 'alpha_deg', 'delta_deg', 'steer_cmd', 'left', 'right', 'lost'])
        self._logpath = fn
        self.get_logger().info(f'주행 로그 → {fn}')

    def _logrow(self, mode, steer, left, right, n_pts=0, goal=None,
                ld=0.0, alpha_deg=0.0, delta_deg=0.0):
        # 로깅 실패가 절대 제어 루프를 죽이지 않게 (best effort)
        try:
            gx = f'{goal[0]:.3f}' if goal is not None else ''
            gy = f'{goal[1]:.3f}' if goal is not None else ''
            self._logw.writerow([
                datetime.datetime.now().isoformat(timespec='milliseconds'),
                f'{time.monotonic():.3f}', mode, n_pts, gx, gy,
                f'{ld:.3f}', f'{alpha_deg:.2f}', f'{delta_deg:.2f}',
                int(steer), int(left), int(right), self._lost])
        except Exception:
            pass

    def destroy_node(self):
        try:
            self._logf.close()
        except Exception:
            pass
        super().destroy_node()

    def _ovr_tick(self):
        if self._stop_active():
            m = MotionCommand()
            m.steering, m.left_speed, m.right_speed = 0, 0, 0
            self.pub.publish(m)
            self._logrow('STOP', 0, 0, 0)
        elif self._override_active():
            self.pub.publish(self._override_msg)
            o = self._override_msg
            self._logrow('OVERRIDE', o.steering, o.left_speed, o.right_speed)

    def override_cb(self, msg: MotionCommand):
        self._override_msg = msg
        self._override_time = self.get_clock().now()

    def stop_cb(self, msg: MotionCommand):
        self._stop_time = self.get_clock().now()

    def _age_ok(self, stamp):
        if stamp is None:
            return False
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9 < 0.5

    def _stop_active(self):
        return self._age_ok(self._stop_time)      # OVERRIDE_TIMEOUT_S

    def _override_active(self):
        return self._age_ok(self._override_time)  # OVERRIDE_TIMEOUT_S

    # ---- 이미지/차량좌표계 타겟점 → 차량 기준 (x=전방, y=좌측) [m] ----
    def _to_vehicle_frame(self, tx_px, ty_px):
        # 이미지: x 오른쪽+, y 아래+. 차량앞범퍼(CAR_CENTER_PX)를 원점으로.
        dx_px = CAR_CENTER_PX[1] - ty_px      # 위로 갈수록(작아지는 ty) 전방 +
        dy_px = CAR_CENTER_PX[0] - tx_px      # 왼쪽으로 갈수록(작아지는 tx) 좌 +
        x_fwd = dx_px / PX_PER_M
        y_left = dy_px / PX_PER_M
        return x_fwd, y_left

    def _pick_lookahead(self, pts_vf, ld):
        """차량 기준 점들 중 전방거리가 ld 이상인 가장 가까운 점 선택."""
        cand = [(x, y) for (x, y) in pts_vf if x > 0.05]
        if not cand:
            return None
        cand.sort(key=lambda p: p[0])
        for x, y in cand:
            if math.hypot(x, y) >= ld:
                return x, y
        return cand[-1]  # 없으면 가장 먼 점

    def _handle_lost(self):
        """리뷰#9: 차선 소실 — 점선 빈틈은 잠깐 감속직진으로 버티되,
        연속 LOST_STOP_N 초과면 정지 (무한 전진 이탈 방지)"""
        self._lost += 1
        if self._lost >= LOST_STOP_N:
            self._publish(0, 0, 0)
            self._logrow('LOST_STOP', 0, 0, 0)
        else:
            self._publish(0, SPEED_CURVE, SPEED_CURVE)
            self._logrow('LOST', 0, SPEED_CURVE, SPEED_CURVE)

    def lane_cb(self, msg: LaneInfo):
        # 미션층 개입 중 (발행은 _ovr_tick 타이머가)
        if self._stop_active() or self._override_active():
            return
        tps = getattr(msg, 'target_points', [])
        if tps is None or len(tps) < 2:
            self._handle_lost()
            return

        pts_vf = [self._to_vehicle_frame(tp.target_x, tp.target_y) for tp in tps]

        # 속도 proxy로 lookahead 결정 (직전 조향이 작을수록 빠르다고 가정)
        speed_proxy = SPEED_STRAIGHT if abs(self._last_steer_deg) < 5 else SPEED_CURVE
        ld = min(LD_MAX_M, max(LD_MIN_M, LD_GAIN * (speed_proxy / 100.0)))

        goal = self._pick_lookahead(pts_vf, ld)
        if goal is None:
            self._handle_lost()
            return
        self._lost = 0

        gx, gy = goal
        ld_actual = math.hypot(gx, gy)
        # Pure-Pursuit: alpha = 타겟점 방위각, delta = atan(2 L sin(alpha)/ld)
        alpha = math.atan2(gy, gx)
        delta = math.atan2(2.0 * WHEELBASE_M * math.sin(alpha), ld_actual)
        delta_deg = math.degrees(delta)
        delta_deg = max(-STEER_LIMIT_DEG, min(STEER_LIMIT_DEG, delta_deg))
        self._last_steer_deg = delta_deg

        # 조향각(deg) → 아두이노 단수(-7..7)
        steer_cmd = int(round(delta_deg / STEER_LIMIT_DEG * STEER_CMD_MAX))
        steer_cmd = max(-STEER_CMD_MAX, min(STEER_CMD_MAX, steer_cmd))

        # 곡률 기반 개루프 속도 (급커브면 감속)
        t = min(1.0, abs(delta_deg) / CURVE_STEER_DEG_FOR_MIN)
        speed = int(round(SPEED_STRAIGHT * (1 - t) + SPEED_CURVE * t))

        self._publish(steer_cmd, speed, speed)
        self._logrow('LANE', steer_cmd, speed, speed, n_pts=len(tps),
                     goal=goal, ld=ld_actual,
                     alpha_deg=math.degrees(alpha), delta_deg=delta_deg)

    def _publish(self, steer, left, right):
        m = MotionCommand()
        m.steering = int(steer)
        m.left_speed = int(left)
        m.right_speed = int(right)
        self.pub.publish(m)
        self.get_logger().info(f'steer={steer} speed={left}')


def main(args=None):
    rclpy.init(args=args)
    node = LanePurePursuitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
