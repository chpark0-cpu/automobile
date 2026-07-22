#!/usr/bin/env python3
"""
미션 ② 장애물 회피 노드

역할: yolov8_node의 검출(DetectionArray)에서 장애물차를 골라
  (1) 단안 known-size 거리추정 (장애물차 후면폭 0.52m ↔ bbox 폭)
  (2) BEV 발점(foot point) 투영으로 "내 차선인가" 판정
  (3) 내 차선 + 트리거거리 이내 → 시간제 개루프 S-턴으로 차선변경
  (4) 초음파/비전 근접 시 비상정지
제어 개입은 'motion_override' 채널(미션1 pure_pursuit 내 mux)로만 수행.

설계 근거(무오도메트리):
  차선변경 중 차선검출기가 새 차선으로 재락온하는 순간 타겟이 한 차선 더 튀는
  문제가 있어, 변경 동작은 고정 조향 시퀀스(개루프)로 하고 완료 후 추종 복귀.
  ±20°/축거0.55m → 저속(SPEED_AVOID)에서 T_TURN 튜닝은 연습일(📏).

오프라인 셀프테스트 (ROS 불필요):
  python3 obstacle_avoidance_node.py --selftest
"""
import sys
import math
import time
import numpy as np

# ---------------- 파라미터 (📏=실차 캘리브) ----------------
IMG_W, IMG_H = 640, 480
FOCAL_PX = 554.0          # 📏 C920 640x480 기준 근사(hFOV≈60°). 체스보드 캘리브로 확정
OBS_WIDTH_M = 0.52        # 장애물차 후면 폭 (동일 유아전동차 모델)
OBS_CLASSES = ('car', 'obstacle_car')   # YOLO 클래스명 (커스텀 학습 후 조정)

# 미션1과 반드시 동일하게 유지 (BEV 좌표계 공유) 📏
SRC_FRAC = [(0.02, 0.98), (0.35, 0.60), (0.65, 0.60), (0.98, 0.98)]
BEV_W, BEV_H = 320, 240
LANE_WIDTH_PX = 150

D_TRIGGER_M = 2.0         # 이 거리 안 + 내 차선 → 차선변경 시작
D_EMERG_M = 0.45          # 비전 기준 비상정지
ULTRA_EMERG_M = 0.35      # 초음파 기준 비상정지
START_LANE = 2            # 규정: 2차선 출발

# 시간제 S-턴 (📏 연습일 튜닝 1순위)
SPEED_AVOID = 90          # 변경 중 PWM
STEER_AVOID = 5           # 변경 조향 단수 (of ±7)
T_TURN_S = 1.2            # 1단계(진입 방향 조향) 시간
T_COUNTER_S = 1.1         # 2단계(반대 조향으로 정렬) 시간
T_COOLDOWN_S = 1.5        # 변경 후 재트리거 금지(검출기 재락온 대기)

FOLLOW, CHANGING, EMERG = 'FOLLOW', 'CHANGING', 'EMERG'


def mono_distance_m(bbox_w_px, real_w_m=OBS_WIDTH_M, focal_px=FOCAL_PX):
    """단안 known-size 거리: Z = f·W/w"""
    if bbox_w_px <= 1:
        return float('inf')
    return focal_px * real_w_m / float(bbox_w_px)


def pick_nearest_in_lane(cands):
    """리뷰#5: FSM에 넘길 장애물 선택 — **내 차선 최근접 우선**.
    '전체 최근접'만 유지하면 옆차선 장애물이 더 가까울 때 내 차선 장애물의
    회피 트리거가 가려짐 (obs2/obs3 동시 가시 배치에서 실제 발생 가능).
    cands: [(dist_m, in_my_lane)] → (dist, in_lane)"""
    in_lane = [d for d, il in cands if il]
    if in_lane:
        return (min(in_lane), True)
    if cands:
        return (min(d for d, _ in cands), False)
    return (None, False)


class BevProjector:
    """이미지 픽셀(발점) → BEV 픽셀. 미션1 lane_detector와 동일한 호모그래피."""

    def __init__(self, img_w=IMG_W, img_h=IMG_H):
        import cv2
        src = np.float32([[fx * img_w, fy * img_h] for fx, fy in SRC_FRAC])
        dst = np.float32([[0, BEV_H], [0, 0], [BEV_W, 0], [BEV_W, BEV_H]])
        self.M = cv2.getPerspectiveTransform(src, dst)

    def to_bev(self, px, py):
        p = np.array([px, py, 1.0])
        q = self.M @ p
        return float(q[0] / q[2]), float(q[1] / q[2])


class AvoidanceFSM:
    """ROS 독립 상태머신. tick()에 관측을 넣으면 (state, override or None) 반환.
    override = (steer_cmd, left_pwm, right_pwm) — None이면 차선추종에 맡김."""

    def __init__(self, start_lane=START_LANE, now_fn=time.monotonic):
        self.now = now_fn
        self.state = FOLLOW
        self.lane = start_lane          # 1=내측(좌), 2=외측(우)
        self._t0 = 0.0
        self._dir = 0                   # 변경 방향: -1=좌(→lane1), +1=우(→lane2)
        self._cooldown_until = 0.0

    def tick(self, obs_dist_m, obs_in_my_lane, ultra_min_m=None):
        t = self.now()

        # --- 비상정지 (모든 상태에서 최우선) ---
        near = (ultra_min_m is not None and ultra_min_m < ULTRA_EMERG_M) or \
               (obs_dist_m is not None and obs_in_my_lane and obs_dist_m < D_EMERG_M)
        if near:
            self.state = EMERG
            return self.state, (0, 0, 0)
        if self.state == EMERG:         # 해제되면 추종 복귀
            self.state = FOLLOW
            self._cooldown_until = t + 0.5

        # --- 차선변경 시퀀스 진행 ---
        if self.state == CHANGING:
            dt = t - self._t0
            if dt < T_TURN_S:
                return self.state, (STEER_AVOID * self._dir, SPEED_AVOID, SPEED_AVOID)
            if dt < T_TURN_S + T_COUNTER_S:
                return self.state, (-STEER_AVOID * self._dir, SPEED_AVOID, SPEED_AVOID)
            # 완료
            self.lane = 1 if self._dir < 0 else 2
            self.state = FOLLOW
            self._cooldown_until = t + T_COOLDOWN_S
            return self.state, None

        # --- 추종 중 트리거 판단 ---
        if (obs_dist_m is not None and obs_in_my_lane
                and obs_dist_m < D_TRIGGER_M and t >= self._cooldown_until):
            # 반대 차선으로: lane2(우측)에 있으면 좌(-1)로, lane1이면 우(+1)로
            self._dir = -1 if self.lane == 2 else +1
            self._t0 = t
            self.state = CHANGING
            return self.state, (STEER_AVOID * self._dir, SPEED_AVOID, SPEED_AVOID)

        return FOLLOW, None


# ============================ ROS2 래퍼 ============================
def ros_main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from std_msgs.msg import Float32MultiArray
    from interfaces_pkg.msg import DetectionArray, LaneInfo, MotionCommand

    class ObstacleAvoidanceNode(Node):
        def __init__(self):
            super().__init__('obstacle_avoidance_node')
            qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            # 리뷰(2차)#3: 센서성 토픽은 BEST_EFFORT 구독 — RELIABLE 구독은
            # 발행자(yolov8_node)가 BEST_EFFORT면 '에러 없이' 매칭 실패해 수신 0.
            # BE 구독은 RELIABLE/BE 발행자 모두와 호환 (traffic 노드와도 통일).
            qos_sensor = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                                    history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.proj = BevProjector()
            self.fsm = AvoidanceFSM()
            self.lane_targets = []      # BEV px, lane_detector 발행분
            self.ultra_min = None
            self._ultra_time = None
            self.create_subscription(DetectionArray, 'detections',
                                     self.det_cb, qos_sensor)
            self.create_subscription(LaneInfo, 'yolov8_lane_info', self.lane_cb, qos)
            self.create_subscription(Float32MultiArray, 'ultrasonic',
                                     self.ultra_cb, qos)
            self.pub_ovr = self.create_publisher(MotionCommand, 'motion_override', qos)
            # 리뷰(2차)#4: 비상정지는 우선 stop 채널 (pure_pursuit mux가 최우선 처리)
            self.pub_stop = self.create_publisher(MotionCommand,
                                                  'motion_override_stop', qos)
            self.timer = self.create_timer(0.1, self.step)   # 10Hz
            self._last_obs = (None, False)   # (dist, in_my_lane)
            self._det_time = None            # 리뷰(2차)#2: 검출 신선도

        def _fresh(self, stamp, max_age=0.5):
            return (stamp is not None and
                    (self.get_clock().now() - stamp).nanoseconds * 1e-9 < max_age)

        def lane_cb(self, msg):
            self.lane_targets = [(tp.target_x, tp.target_y)
                                 for tp in msg.target_points]

        def ultra_cb(self, msg):
            front = msg.data[:3]        # 전방 3개 채널 가정 (배선에 맞게 조정)
            vals = [v for v in front if 0.02 < v < 4.0]
            self.ultra_min = min(vals) if vals else None
            self._ultra_time = self.get_clock().now()

        def det_cb(self, msg):
            try:
                cands = []
                for det in msg.detections:
                    if det.class_name not in OBS_CLASSES:
                        continue
                    bw = det.bbox.size.x
                    dist = mono_distance_m(bw)
                    foot_x = det.bbox.center.position.x
                    foot_y = det.bbox.center.position.y + det.bbox.size.y / 2
                    bx, by = self.proj.to_bev(foot_x, foot_y)
                    cands.append((dist, self._in_my_lane(bx, by)))
                self._last_obs = pick_nearest_in_lane(cands)  # 내 차선 최근접 우선
                self._det_time = self.get_clock().now()
            except Exception as e:      # 리뷰(2차)#5: 콜백 예외 = 노드 사망 방지
                self.get_logger().error(f'det_cb 예외(계속 진행): {e}')

        def _in_my_lane(self, bx, by):
            if not self.lane_targets:
                # 차선정보 없으면 화면 중앙부 폭 기준 fallback
                return abs(bx - BEV_W / 2) < LANE_WIDTH_PX * 0.5
            tx, _ = min(self.lane_targets, key=lambda p: abs(p[1] - by))
            return abs(bx - tx) < LANE_WIDTH_PX * 0.5

        def step(self):
            # 리뷰(2차)#2: YOLO 노드 두절 시 마지막 관측 고정 → 유령 장애물에
            # 재트리거되는 것 방지. 관측이 오래되면 '장애물 없음'으로 강등.
            if self._fresh(self._det_time):
                dist, in_lane = self._last_obs
            else:
                dist, in_lane = (None, False)
            ultra = self.ultra_min if self._fresh(self._ultra_time) else None
            state, ovr = self.fsm.tick(dist, in_lane, ultra)
            if ovr is not None:
                m = MotionCommand()
                m.steering, m.left_speed, m.right_speed = ovr
                # 비상정지는 stop 채널(우선), 회피 조향은 일반 override
                if state == EMERG:
                    self.pub_stop.publish(m)
                else:
                    self.pub_ovr.publish(m)
            self.get_logger().info(
                f'{state} lane={self.fsm.lane} '
                f'd={dist if dist is not None else -1:.2f}')

    rclpy.init()
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ========================= 셀프테스트 =========================
def selftest():
    fails = 0

    # 1) 단안 거리식: f=554, W=0.52, bbox 100px → 2.88m
    d = mono_distance_m(100)
    ok = abs(d - 2.88) < 0.01
    fails += not ok
    print(f'[1] mono_distance(100px) = {d:.2f} m (기대 2.88) {"OK" if ok else "FAIL"}')

    # 2) BEV 발점 투영: 이미지 하단 중앙 → BEV 하단 중앙 부근
    proj = BevProjector()
    bx, by = proj.to_bev(IMG_W / 2, IMG_H * 0.98)
    ok = abs(bx - BEV_W / 2) < 25 and by > BEV_H * 0.9
    fails += not ok
    print(f'[2] foot(320,470) → BEV({bx:.0f},{by:.0f}) (기대 ~160,~240) {"OK" if ok else "FAIL"}')

    # 3) FSM 시나리오: lane2 주행, 장애물 접근 → 좌변경 → 완료 후 lane1
    clock = [0.0]
    fsm = AvoidanceFSM(start_lane=2, now_fn=lambda: clock[0])
    log = []
    dist = 3.0
    for i in range(60):                 # 0.1s 틱 × 6s
        clock[0] = i * 0.1
        if fsm.state == FOLLOW and fsm.lane == 2 and dist > 0.8:
            dist -= 0.08                # 접근 (아직 lane2에서 추종 중일 때만)
        in_lane = (fsm.lane == 2)       # 장애물은 lane2에 있음 → 변경 후엔 남의 차선
        st, ovr = fsm.tick(dist, in_lane)
        log.append((round(clock[0], 1), st, ovr))
    states = [s for _, s, _ in log]
    t_change = next(t for t, s, _ in log if s == CHANGING)
    first_ovr = next(o for _, s, o in log if s == CHANGING)
    ok = (CHANGING in states and fsm.lane == 1 and fsm.state == FOLLOW
          and first_ovr[0] == -STEER_AVOID)   # 좌(-) 조향으로 시작
    fails += not ok
    print(f'[3] FSM: t={t_change}s에 CHANGING(첫 조향 {first_ovr[0]}), '
          f'종료 lane={fsm.lane}, state={fsm.state} {"OK" if ok else "FAIL"}')

    # 4) 비상정지: 초음파 0.2m → (0,0,0)
    st, ovr = fsm.tick(None, False, ultra_min_m=0.2)
    ok = st == EMERG and ovr == (0, 0, 0)
    fails += not ok
    print(f'[4] EMERG(초음파 0.2m) → {st}, {ovr} {"OK" if ok else "FAIL"}')

    # 5) lane1에서 트리거 → 우(+) 변경
    clock[0] += 5.0
    fsm2 = AvoidanceFSM(start_lane=1, now_fn=lambda: clock[0])
    st, ovr = fsm2.tick(1.5, True)
    ok = st == CHANGING and ovr[0] == +STEER_AVOID
    fails += not ok
    print(f'[5] lane1 트리거 → {st}, 조향 {ovr[0]} (기대 +{STEER_AVOID}) {"OK" if ok else "FAIL"}')

    # 6) 리뷰#5 회귀: 옆차선이 더 가까워도 내 차선 최근접이 FSM에 전달돼야 함
    ok = (pick_nearest_in_lane([(1.0, False), (1.8, True)]) == (1.8, True)
          and pick_nearest_in_lane([(1.0, False)]) == (1.0, False)
          and pick_nearest_in_lane([]) == (None, False)
          and pick_nearest_in_lane([(2.5, True), (1.2, True)]) == (1.2, True))
    fails += not ok
    print(f'[6] 내차선 최근접 선택(옆차선 1.0m vs 내차선 1.8m → 1.8m 채택) '
          f'{"OK" if ok else "FAIL"}')

    print(f'\n결과: {6 - fails}/6 통과')
    return 1 if fails else 0


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        sys.exit(selftest())
    ros_main()
