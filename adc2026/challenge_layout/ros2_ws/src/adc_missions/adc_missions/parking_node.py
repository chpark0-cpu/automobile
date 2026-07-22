#!/usr/bin/env python3
"""
미션 ④ 후진 수직(T)주차 노드 — v2 반응형 슬롯 서보잉 (PARKING_PIPELINE_DESIGN.md)

핵심 원리(무인코더·무IMU·무오도메트리):
  매 스캔마다 양옆 주차차량 2대를 라이다로 직접 보고 상대자세를 측정 → 적분 없음 → drift 없음.
    e_theta : 슬롯 축과 내 후진방향의 각도차 [rad]
    e_y     : 슬롯 중심선의 횡오차 [m] (후방프레임 Y)
    d       : 옆차들이 내 라이다보다 뒤로 뻗은 깊이 [m] → 0에 가까우면 옆차 후미와 정렬(입고 완료)
  ※ 뒷벽이 없는 트랙(주차선만)이므로 깊이는 옆차 후미 기준이 물리적으로 옳음.

FSM: WAIT_OBS(arming — 첫 유효 검출까지 정지; sllidar 스핀업 대비) → PRE_REV(직진후진 —
     스윙 착지조건 |e_y|=R(1-cos e_θ) 충족까지) → A_SWING(풀조향 후진 스윙인)
     → B_ALIGN(e_θ·e_y P제어 후진) → HOLD(3~5s) → EXIT_FWD(전진 출차) → DONE.
     실패(깊이 진입 중 |e_y| 초과) 시 KTURN: 같은 조향으로 '전진'해 자세를 풀고(|e_θ|≥60°)
     PRE_REV부터 재시도 (최대 3회).

좌표계(후방프레임): X_r = 차량 후방(후진 진행방향), Y_r = 그 좌측. 라이다는 후미에 후방향(yaw180°) 장착.
제어: motion_override 채널(MotionCommand). **후진 = 음수 PWM 규약** — 제공 driving.ino는
     전진만 지원하므로 아두이노 통합 스케치에서 음수 처리 필수(README 참조). 조향 부호도 실차 확인 📏.

오프라인 검증 (2026-07-06 2차 코드리뷰 반영 후 11/11 통과):
  python3 parking_node.py --selftest
    [1] 레이캐스트 검출 기하 ×4 — '슬롯 옆(시작자세)' 포함 (리뷰#1 회귀)
    [2~4] 자전거모델 폐루프 ×3 — **실검출기(레이캐스트→SlotDetector)를 루프에 포함**
          (정상주차 / 먼시작 PRE_REV / 교란 K-turn — 해석적 참값 주입 제거, 리뷰 지적 반영)
    [5] 후진 중 검출소실 → FAIL=정지 유지 (리뷰#2 회귀)
    [6] EXIT 드롭아웃 1틱 → DONE 금지, 연속확인만 성공 (리뷰#3 회귀)
"""
import sys
import math
import time
import numpy as np

# ---------------- 차량/기하 파라미터 ----------------
WHEELBASE_M = 0.55
DELTA_MAX_RAD = math.radians(20.0)     # 조향 ±20°
STEER_STEP_MAX = 7                     # 아두이노 단수
CAR_LEN, CAR_W = 1.05, 0.52
SLOT_W, SLOT_D = 0.95, 1.50

# ---------------- 슬롯 검출 (📏=실차 캘리브) ----------------
ROI_X = (0.05, 3.5)                    # 후방 전방(=차 뒤) 거리 범위
ROI_Y = 3.0                            # 횡 범위 ± (리뷰#1: 시작자세에서 옆차 y≈2.1 포함 필요)
CLUSTER_GAP = 0.20                     # 인접점 거리 점프 → 클러스터 분리
CLUSTER_MIN_PTS = 5
GAP_RANGE = (0.70, 1.90)               # 두 옆차 안쪽면 간격 허용범위
GAP_EXPECT = SLOT_W + (SLOT_W - CAR_W)  # 기대 간격 ≈1.38m (쌍 선택 점수 기준)

# ---------------- FSM 파라미터 (📏 연습일 튜닝) ----------------
PWM_REV, PWM_FWD = -85, 85             # 후진 음수 규약
E_TH_TO_B = 0.25                       # [rad] 스윙인→정렬 전환 (≈14° — 늦게 전환해 잔여횡오차 최소화)
KP_TH, KP_Y = 10.0, 8.0                # 정렬 P게인 (조향 1단=2.86° 양자화 데드존 극복)
D_STOP = 0.40                          # [m] 깊이 정지 임계 (후축 기준; 후미 오버행 0.25 감안)
HOLD_S = 3.5                           # 정지 유지 (규정 3~5s)
EXIT_CLEAR_D = 1.30                    # 출차 완료 판정 깊이
KTURN_EY = 0.25                        # |e_y| 이 값 초과 + 깊이 진입 → K-turn
KTURN_D = 1.60                         # 이 깊이 안에서 횡오차 크면 위험한 대각진입 → 조기 리셋
KTURN_T_MAX = 8.0                      # K-turn 전진 탈출 최대시간 [s] (안전 타임아웃)
MAX_KTURN = 3
# 리뷰#1: |e_θ|가 이보다 크면 부호가 접힘(±90°) 경계라 불안정 → 고정 스윙조향 사용
FIXED_SWING_ETH = 1.2                  # [rad] ≈69°
# 리뷰#2: 후진 상태 연속 미검출 한도 (초과 시 FAIL=정지 유지 — 뒷벽 없어 초음파 백스톱 무효)
OBS_MISS_MAX = 10                      # 틱(10Hz) = 1.0s
# 리뷰#3: EXIT 성공은 d>EXIT_CLEAR_D 연속 확인, 드롭아웃은 전진 유지 후 타임아웃
EXIT_CONFIRM_N = 3
EXIT_MISS_MAX = 20                     # 틱 = 2.0s (전진 방향이라 안전측)
ULTRA_REAR_STOP = 0.25                 # 후방 초음파 안전정지 [m]
CAM_D_STOP = 0.30                      # 후방캠 back선이 이보다 가까우면 정지 (라이다와 OR)

PRE_REV, A_SWING, B_ALIGN, HOLD, EXIT_FWD, KTURN, DONE, FAIL = (
    'PRE_REV', 'A_SWING', 'B_ALIGN', 'HOLD', 'EXIT_FWD', 'KTURN', 'DONE', 'FAIL')
# 리뷰(2차)#1: 기동 arming 상태 — 첫 유효 슬롯검출 전까지 정지 유지.
#   launch 동시 기동 시 sllidar 첫 /scan(스핀업 2~5s)보다 OBS_MISS_MAX(1s) FAIL이
#   먼저 완주해 "출발 전 영구 FAIL"이 되는 경쟁 조건 해소. 블라인드 초기후진도 제거.
WAIT_OBS = 'WAIT_OBS'

# PRE_REV → 스윙 시작 조건(일반화): 현재 자세(ψ0)에서 반경 R 원호로 90° 스윙하면
# 끝점 횡위치 = |e_y| - R(1-sinψ0) = |e_y| - R(1-cos e_θ).  이것이 0이 되는 순간 스윙
# → 어떤 시작 횡위치·헤딩에서도 정중앙 착지 (K-turn 후 기울어진 자세 포함)
R_SWING = WHEELBASE_M / math.tan(DELTA_MAX_RAD)   # ≈1.511m
SWING_MARGIN = 0.06
KTURN_EXIT_ETH = 1.05                  # [rad] K-turn 전진탈출 종료: ψ가 이만큼 풀리면(≈60°)


def _wrap_half(a):
    """각도를 [-π/2, π/2)로 접기 (슬롯축은 180° 대칭)"""
    while a >= math.pi / 2:
        a -= math.pi
    while a < -math.pi / 2:
        a += math.pi
    return a


def _face_angle(C, is_upper):
    """클러스터 안쪽면 밴드에 LSQ 선적합(+잔차 트리밍) → (각도, 밴드길이).
    is_upper: 회전좌표계에서 위쪽(큰 y') 클러스터면 안쪽면=min y', 아래쪽이면 max y'.
    양끝점 방식은 후면 코너 점 오염에 취약해 폐기. 밴드 짧으면 None."""
    y_in = C[:, 1].min() if is_upper else C[:, 1].max()
    band = C[np.abs(C[:, 1] - y_in) < 0.10]
    if len(band) < 6 or np.ptp(band[:, 0]) < 0.25:
        return None
    k = 0.0
    for _ in range(2):
        k, b = np.polyfit(band[:, 0], band[:, 1], 1)
        res = np.abs(band[:, 1] - (k * band[:, 0] + b))
        keep = res < 0.03
        if keep.sum() < 6 or keep.all():
            break
        band = band[keep]
    return math.atan2(k, 1.0), float(np.ptp(band[:, 0]))


class SlotObs:
    def __init__(self, e_y, e_theta, d, gap):
        self.e_y, self.e_theta, self.d, self.gap = e_y, e_theta, d, gap

    def __repr__(self):
        return (f'SlotObs(e_y={self.e_y:+.3f}, e_th={math.degrees(self.e_theta):+.1f}deg, '
                f'd={self.d:.2f}, gap={self.gap:.2f})')


class SlotDetector:
    """후방프레임 점군에서 양옆 주차차량 2클러스터 → 슬롯 상대자세."""

    # 슬롯축 추정: 두 옆차 '안쪽면' 중심을 잇는 선에 수직 방향.
    # (PCA는 보이는 면이 측면이냐 후면이냐에 따라 90° 튀는 약점 → 이 방식이 강건)

    def detect(self, points):
        """points: Nx2 (x back, y left), 각도순 정렬 가정. → SlotObs | None"""
        if points is None or len(points) < CLUSTER_MIN_PTS * 2:
            return None
        pts = np.asarray(points, float)
        m = ((pts[:, 0] > ROI_X[0]) & (pts[:, 0] < ROI_X[1])
             & (np.abs(pts[:, 1]) < ROI_Y))
        pts = pts[m]
        if len(pts) < CLUSTER_MIN_PTS * 2:
            return None

        # 각도순 재정렬 후 순차 클러스터링
        order = np.argsort(np.arctan2(pts[:, 1], pts[:, 0]))
        pts = pts[order]
        clusters, cur = [], [pts[0]]
        for p in pts[1:]:
            if np.linalg.norm(p - cur[-1]) > CLUSTER_GAP:
                if len(cur) >= CLUSTER_MIN_PTS:
                    clusters.append(np.array(cur))
                cur = [p]
            else:
                cur.append(p)
        if len(cur) >= CLUSTER_MIN_PTS:
            clusters.append(np.array(cur))
        if len(clusters) < 2:
            return None

        # 리뷰#1 수정: 좌/우(y부호) 페어링 전제 제거 — 슬롯이 차량 '옆'에 보이는
        # PRE_REV/스윙초반 자세에서도 검출되도록 **임의 클러스터 쌍**을 평가.
        # 위/아래 구분·간격은 슬롯축 회전좌표계에서 판정하므로 어느 쪽에 있든 동일.
        best = None
        for i in range(len(clusters)):
            for j in range(i + 1, len(clusters)):
                A, B = clusters[i], clusters[j]
                # 1) 슬롯축 2단계 추정:
                #    (러프) 두 클러스터 전체 중심을 잇는 선의 수직 — 큰 회전에도 강건
                #    (정밀) 러프축 회전좌표계에서 안쪽면 밴드(≈수평화됨)에 LSQ 적합 ×2
                v = A.mean(axis=0) - B.mean(axis=0)
                th = _wrap_half(math.atan2(-v[0], v[1]))
                for _ in range(2):
                    ci, si = math.cos(-th), math.sin(-th)
                    Rot = np.array([[ci, -si], [si, ci]])
                    Ai, Bi = A @ Rot.T, B @ Rot.T
                    up, lo = ((Ai, Bi) if Ai[:, 1].mean() > Bi[:, 1].mean()
                              else (Bi, Ai))
                    num = den = 0.0
                    for Ci, is_up in ((up, True), (lo, False)):
                        fa = _face_angle(Ci, is_up)
                        if fa is not None:
                            num += fa[0] * fa[1]
                            den += fa[1]
                    if den == 0:
                        break
                    th = _wrap_half(th + num / den)
                # 2) 최종 회전. 접힘(±180°) 분기: 슬롯/옆차는 항상 후방(x'>0)에
                #    있어야 물리적으로 맞음 — 아니면 좌표 반전으로 분기 해소
                ci, si = math.cos(-th), math.sin(-th)
                Rot = np.array([[ci, -si], [si, ci]])
                Ar, Br = A @ Rot.T, B @ Rot.T
                if max(Ar[:, 0].max(), Br[:, 0].max()) < 0.0:
                    Ar, Br = -Ar, -Br
                up, lo = (Ar, Br) if Ar[:, 1].mean() > Br[:, 1].mean() else (Br, Ar)
                u_in = up[:, 1].min()         # 위쪽 차 안쪽면
                l_in = lo[:, 1].max()         # 아래쪽 차 안쪽면
                gap = u_in - l_in
                if not (GAP_RANGE[0] < gap < GAP_RANGE[1]):
                    continue
                center_y = (u_in + l_in) / 2.0
                d = max(Ar[:, 0].max(), Br[:, 0].max())
                score = abs(gap - GAP_EXPECT)  # 기대 간격(1.38m)에 가까운 쌍 우선
                if best is None or score < best[0]:
                    best = (score, SlotObs(center_y, th, d, gap))
        return best[1] if best else None


class ParkingFSM:
    """반응형 주차 상태머신. tick(obs, ultra_rear) → (state, (steer_step, pwm)|None)"""

    def __init__(self, swing_steer=-STEER_STEP_MAX, now_fn=time.monotonic):
        self.now = now_fn
        self.state = WAIT_OBS      # 리뷰(2차)#1: 첫 검출 전 후진 금지
        self.swing_steer = swing_steer     # 슬롯이 후진 기준 어느 쪽인가에 따라 ±7 📏
        self.kturn_count = 0
        self._t0 = None
        self._miss = 0        # 리뷰#2: 후진 중 연속 미검출 카운터
        self._exit_ok = 0     # 리뷰#3: EXIT 성공 연속 확인 카운터
        self._exit_miss = 0

    def _steer_align(self, obs):
        u = -(KP_TH * obs.e_theta + KP_Y * obs.e_y)   # [단수 스케일 P제어]
        return int(np.clip(round(u), -STEER_STEP_MAX, STEER_STEP_MAX))

    def tick(self, obs, ultra_rear=None, cam_stop=False):
        # cam_stop: 후방캠이 back선을 정지거리 내로 본 경우(라이다와 독립). 안전측 —
        # 두 센서 중 먼저 "충분히 깊다"는 쪽이 정지시켜 과입고(백선 관통) 방지 (백업층)
        t = self.now()

        if self.state == DONE:
            return DONE, None             # 차선추종/수동에 인계
        if self.state == FAIL:
            return FAIL, (0, 0)           # 리뷰#2: FAIL은 정지 '유지' (인계 금지)

        # 리뷰(2차)#1: arming — 첫 유효 검출까지 정지 유지 (차선추종 인계도 금지:
        # 주차 출발점에서 전방캠 차선추종이 차를 끌고 가는 것도 막아야 함)
        if self.state == WAIT_OBS:
            if obs is None:
                return WAIT_OBS, (0, 0)
            self.state = PRE_REV          # 같은 틱에 PRE_REV 로직으로 진행

        # 후방 초음파 안전 (후진 상태에서만)
        if (self.state in (A_SWING, B_ALIGN) and ultra_rear is not None
                and ultra_rear < ULTRA_REAR_STOP):
            self._enter_kturn(t)
            return self.state, (0, 0)

        # 리뷰#2: 후진 상태 연속 미검출 → 블라인드 후진 금지 (뒷벽 없어 초음파 무효)
        if self.state in (PRE_REV, A_SWING, B_ALIGN):
            if obs is None:
                self._miss += 1
                if self._miss > OBS_MISS_MAX:
                    self.state = FAIL
                    return FAIL, (0, 0)
            else:
                self._miss = 0

        if self.state == KTURN:
            # K-turn: 스윙과 같은 조향으로 '전진' → ψ가 풀리며 옆·위로 빠져나감.
            # |e_θ|가 충분히 커지면(자세가 풀리면) PRE_REV로 넘겨 재정렬 후 재스윙
            done_pullout = (obs is not None
                            and abs(obs.e_theta) >= KTURN_EXIT_ETH)
            if done_pullout or (t - self._t0 > KTURN_T_MAX):
                self.state = PRE_REV
                return PRE_REV, (0, PWM_REV)
            return KTURN, (self.swing_steer, PWM_FWD)

        if self.state == PRE_REV:
            ready = False
            if obs is not None:
                if abs(obs.e_theta) < E_TH_TO_B:
                    ready = True              # 이미 정렬됨 → 바로 B로 흘러감
                else:
                    need = R_SWING * (1.0 - math.cos(obs.e_theta))
                    ready = abs(obs.e_y) <= need + SWING_MARGIN
            if ready:
                self.state = A_SWING          # 같은 틱에 스윙 로직으로 진행
            else:
                return PRE_REV, (0, PWM_REV)  # 직진 후진 정렬

        if self.state == A_SWING:
            if obs is not None and abs(obs.e_theta) < E_TH_TO_B:
                self.state = B_ALIGN
                return B_ALIGN, (self._steer_align(obs), PWM_REV)
            # 조향부호 적응: e_θ>0이면 ψ를 키우는 방향(δ<0), 반대면 반대 —
            # K-turn 후 ψ>90° 상태에서도 짧은 경로로 복귀 (고정부호면 후진 원돌기 발생)
            # 단, |e_θ|≥FIXED_SWING_ETH(±90° 접힘 경계)에선 부호가 노이즈로 뒤집힘
            # → 슬롯 방향 파라미터(swing_steer) 고정 사용 (리뷰#1)
            if (obs is not None
                    and 0.05 < abs(obs.e_theta) < FIXED_SWING_ETH):
                steer = -STEER_STEP_MAX if obs.e_theta > 0 else STEER_STEP_MAX
            else:
                steer = self.swing_steer
            return A_SWING, (steer, PWM_REV)

        if self.state == B_ALIGN:
            if obs is None:
                return B_ALIGN, (0, PWM_REV)                 # 순간 미검출 → 직후진 유지
            # 정렬 실패 판정 → K-turn
            if abs(obs.e_y) > KTURN_EY and obs.d < KTURN_D:
                self._enter_kturn(t)
                return KTURN, (self.swing_steer, PWM_FWD)
            # 입고 완료: 라이다 깊이 OR 후방캠 back선 근접 (안전측 OR)
            if obs.d < D_STOP or cam_stop:
                self.state = HOLD
                self._t0 = t
                return HOLD, (0, 0)
            return B_ALIGN, (self._steer_align(obs), PWM_REV)

        if self.state == HOLD:
            if t - self._t0 >= HOLD_S:
                self.state = EXIT_FWD
                return EXIT_FWD, (0, PWM_FWD)
            return HOLD, (0, 0)

        if self.state == EXIT_FWD:
            # 리뷰#3: 'obs is None' 즉시 DONE 금지 — 1스캔 드롭아웃이면 슬롯 안에서
            # 인계돼 차선추종이 주차구역을 주행. 성공은 d>임계 '연속 확인'으로만.
            if obs is None:
                self._exit_miss += 1
                if self._exit_miss > EXIT_MISS_MAX:           # 전진 2s면 이미 벗어남
                    self.state = DONE
                    return DONE, None
                return EXIT_FWD, (0, PWM_FWD)
            self._exit_miss = 0
            if obs.d > EXIT_CLEAR_D:
                self._exit_ok += 1
                if self._exit_ok >= EXIT_CONFIRM_N:
                    self.state = DONE
                    return DONE, None
            else:
                self._exit_ok = 0
            return EXIT_FWD, (self._steer_align(obs), PWM_FWD)

        return self.state, None

    def _enter_kturn(self, t):
        self.kturn_count += 1
        if self.kturn_count > MAX_KTURN:
            self.state = FAIL
        else:
            self.state = KTURN
            self._t0 = t


# ============================ ROS2 래퍼 ============================
def ros_main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String, Float32MultiArray
    from interfaces_pkg.msg import MotionCommand

    class ParkingNode(Node):
        def __init__(self):
            super().__init__('parking_node')
            self.declare_parameter('slot_side_right', True)   # 후진 기준 슬롯 방향 📏
            right = self.get_parameter('slot_side_right').value
            qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.det = SlotDetector()
            self.fsm = ParkingFSM(swing_steer=(-STEER_STEP_MAX if right
                                               else STEER_STEP_MAX))
            self._pts = None
            self._scan_time = None        # 리뷰(2차)#2: 스캔 신선도 (스테일 방어)
            self._ultra_rear = None
            self._cam_stop = False        # 후방캠 back선 근접 플래그 (백업 정지)
            self.create_subscription(LaserScan, '/scan', self.scan_cb, qos)
            self.create_subscription(Float32MultiArray, 'ultrasonic',
                                     self.ultra_cb, qos)
            # 후방캠 주차선 노드(parking_line_node) 출력 — 있으면 백업, 없으면 무시
            self.create_subscription(Float32MultiArray, 'parking_line_info',
                                     self.pline_cb, qos)
            self.pub_ovr = self.create_publisher(MotionCommand, 'motion_override', 1)
            # 리뷰(2차)#4: 안전정지(FAIL/WAIT_OBS)는 우선 stop 채널로 —
            # pure_pursuit mux가 일반 override보다 우선 처리 + 내용 무관 강제 (0,0,0)
            self.pub_stop = self.create_publisher(MotionCommand,
                                                  'motion_override_stop', 1)
            self.pub_state = self.create_publisher(String, 'parking_state', 1)
            self.timer = self.create_timer(0.1, self.step)

        def scan_cb(self, msg: LaserScan):
            try:
                n = len(msg.ranges)
                ang = msg.angle_min + np.arange(n) * msg.angle_increment
                r = np.asarray(msg.ranges)
                ok = np.isfinite(r) & (r > 0.05) & (r < 6.0)
                # 라이다 후방향(yaw180°) 장착: 라이다 +x = 차량 후방 = 후방프레임 X_r
                self._pts = np.stack([r[ok] * np.cos(ang[ok]),
                                      r[ok] * np.sin(ang[ok])], axis=1)
                self._scan_time = self.get_clock().now()
            except Exception as e:        # 리뷰(2차)#5: 콜백 예외 = 노드 사망 방지
                self.get_logger().error(f'scan_cb 예외(계속 진행): {e}')

        def ultra_cb(self, msg):
            rear = [v for v in msg.data[3:5] if 0.02 < v < 4.0]
            self._ultra_rear = min(rear) if rear else None

        def pline_cb(self, msg):
            # [valid, e_y, e_theta, d_back(-1=None), conf]
            d = msg.data
            valid = len(d) >= 4 and d[0] > 0.5
            self._cam_stop = valid and 0.0 <= d[3] < CAM_D_STOP

        def step(self):
            # 리뷰(2차)#2: 마지막 스캔이 오래됐으면(라이다 두절) 검출 성공처럼 보여도
            # 스테일 — obs=None으로 강등해 미검출 카운터/FAIL 경로가 잡게 함
            fresh = (self._scan_time is not None and
                     (self.get_clock().now() - self._scan_time).nanoseconds
                     * 1e-9 < 0.5)
            obs = self.det.detect(self._pts) if fresh else None
            state, cmd = self.fsm.tick(obs, self._ultra_rear, self._cam_stop)
            if cmd is not None:
                m = MotionCommand()
                m.steering = int(cmd[0])
                m.left_speed = int(cmd[1])
                m.right_speed = int(cmd[1])
                # 안전정지 상태는 stop 채널(우선), 주행 명령은 일반 override
                if state in (FAIL, WAIT_OBS):
                    self.pub_stop.publish(m)
                else:
                    self.pub_ovr.publish(m)
            s = String()
            s.data = f'{state}|{obs}'
            self.pub_state.publish(s)
            self.get_logger().info(s.data)

    rclpy.init()
    node = ParkingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ========================= 셀프테스트 =========================
def _raycast_rect_points(rects, n_rays=360, max_r=6.0):
    """원점에서 360° 레이캐스트 근사: 사각형 둘레 샘플→각도 빈별 최소거리.
    (벡터화 — 폐루프 시뮬에서 매 틱 호출되므로)"""
    per = []
    for (cx, cy, w, h, ang) in rects:
        t = np.linspace(0, 1, 200)
        ex = np.concatenate([-w / 2 + t * w, -w / 2 + t * w,
                             np.full_like(t, -w / 2), np.full_like(t, w / 2)])
        ey = np.concatenate([np.full_like(t, -h / 2), np.full_like(t, h / 2),
                             -h / 2 + t * h, -h / 2 + t * h])
        c, s = math.cos(ang), math.sin(ang)
        per.append(np.stack([cx + c * ex - s * ey, cy + s * ex + c * ey], axis=1))
    per = np.concatenate(per)
    ang = np.arctan2(per[:, 1], per[:, 0])
    rng = np.hypot(per[:, 0], per[:, 1])
    bins = ((ang + math.pi) / (2 * math.pi) * n_rays).astype(int) % n_rays
    best = np.full(n_rays, np.inf)
    np.minimum.at(best, bins, rng)
    ok = best < max_r
    a = np.arange(n_rays)[ok] / n_rays * 2 * math.pi - math.pi
    return np.stack([best[ok] * np.cos(a), best[ok] * np.sin(a)], axis=1)


def _neighbor_rects_rear_frame(car_xy, car_psi):
    """월드: 슬롯 중심선 x=0, 입구 y=0, 내부 y<0. 옆차 2대(인접 슬롯 중앙)를
    차량 후방프레임으로 변환해 사각형 파라미터 반환."""
    rects_w = [(-SLOT_W, -SLOT_D + CAR_LEN / 2 + 0.05, CAR_W, CAR_LEN, 0.0),
               (+SLOT_W, -SLOT_D + CAR_LEN / 2 + 0.05, CAR_W, CAR_LEN, 0.0)]
    # 후방프레임: X_r=-forward, Y_r=R90(X_r)
    px, py = car_xy
    c, s = math.cos(car_psi), math.sin(car_psi)
    Xr = np.array([-c, -s])
    Yr = np.array([s, -c])
    out = []
    for (wx, wy, w, h, ang) in rects_w:
        rel = np.array([wx - px, wy - py])
        rx, ry = rel @ Xr, rel @ Yr
        # 사각형 로컬 +x(폭 방향)는 월드 +x와 평행 → 월드 x축의 후방프레임 각도
        a = math.atan2(Yr[0], Xr[0])
        out.append((rx, ry, w, h, a))
    return out


# (리뷰#1 후속) 해석적 _true_obs 제거 — 폐루프 시뮬은 반드시 실제 검출기
# (레이캐스트→SlotDetector)를 통과시킨다. 해석적 주입이 검출기-FSM 통합 갭을 가렸었음.


def _car_collides(x, y, psi):
    """차량 4모서리가 옆차 사각형(월드 |wx∓0.95|≤0.26, wy∈[-1.45,-0.40]) 안이면 충돌."""
    fwd = np.array([math.cos(psi), math.sin(psi)])
    left = np.array([-math.sin(psi), math.cos(psi)])
    for f in (-0.25, 0.80):               # 후미 오버행 / 전축+전방 오버행
        for l in (-CAR_W / 2, CAR_W / 2):
            cx, cy = np.array([x, y]) + f * fwd + l * left
            for sx in (-SLOT_W, SLOT_W):
                if abs(cx - sx) <= CAR_W / 2 and -1.45 <= cy <= -0.40:
                    return True
    return False


def _simulate(start_xy, start_psi, max_t=60.0, dt=0.05):
    """자전거모델 폐루프 + 충돌검사 + **실검출기**(레이캐스트→SlotDetector).
    반환 (fsm, 궤적, collided)"""
    clock = [0.0]
    det = SlotDetector()
    fsm = ParkingFSM(swing_steer=-STEER_STEP_MAX, now_fn=lambda: clock[0])
    x, y, psi = start_xy[0], start_xy[1], start_psi
    traj = [(x, y, psi, fsm.state)]
    collided = False
    while clock[0] < max_t:
        clock[0] += dt
        pts = _raycast_rect_points(_neighbor_rects_rear_frame((x, y), psi))
        obs = det.detect(pts)
        state, cmd = fsm.tick(obs)
        if state in (DONE, FAIL):
            break
        if cmd is None:
            continue
        steer, pwm = cmd
        if pwm == 0:
            traj.append((x, y, psi, state))
            continue
        v = 0.25 * (1 if pwm > 0 else -1)
        delta = steer / STEER_STEP_MAX * DELTA_MAX_RAD
        x += v * math.cos(psi) * dt
        y += v * math.sin(psi) * dt
        psi += v / WHEELBASE_M * math.tan(delta) * dt
        if _car_collides(x, y, psi):
            collided = True
        traj.append((x, y, psi, state))
    return fsm, traj, collided


def selftest():
    fails = 0
    det = SlotDetector()

    # [1] 레이캐스트 슬롯검출 기하 4케이스 — '슬롯 옆(시작자세)' = 리뷰#1 회귀 테스트
    cases = [('정면 정렬', (0.0, 1.2), math.radians(90), 0.0, 0.0),
             ('횡오프셋 0.3', (0.3, 1.2), math.radians(90), -0.3, 0.0),
             ('회전 20°', (0.0, 1.2), math.radians(70), None, math.radians(20)),
             ('슬롯 옆(시작자세)', (1.5, 1.2), 0.0, -1.5, None)]  # e_θ는 ±90° 접힘→크기만
    for name, xy, psi, ey_true, eth_true in cases:
        pts = _raycast_rect_points(_neighbor_rects_rear_frame(xy, psi))
        obs = det.detect(pts)
        ok = obs is not None
        if ok and eth_true is not None:
            ok = abs(obs.e_theta - eth_true) < math.radians(7)
        if ok and eth_true is None and name.startswith('슬롯 옆'):
            ok = abs(abs(obs.e_theta) - math.pi / 2) < math.radians(8)
        if ok and ey_true is not None:
            ok = abs(obs.e_y - ey_true) < 0.15
        fails += not ok
        print(f'[1-{name}] {obs} {"OK" if ok else "FAIL"}')

    # [2] 폐루프 정상 주차: 기하계산 시작점 (1.5, 1.2, ψ=0) — 무충돌 필수
    fsm, traj, col = _simulate((1.5, 1.2), 0.0)
    states = {s for *_, s in traj}
    ymin = min(t[1] for t in traj)
    # 최심 시점의 횡오차
    x_deep = min(traj, key=lambda t: t[1])[0]
    parked_ok = (fsm.state == DONE and abs(x_deep) < 0.20
                 and -1.2 < ymin < -0.7 and not col
                 and {A_SWING, B_ALIGN, HOLD, EXIT_FWD} <= states)
    fails += not parked_ok
    print(f'[2] 정상주차: 최종={fsm.state}, 최심 y={ymin:.2f}(목표 -1.2~-0.7), '
          f'|x|@최심={abs(x_deep):.2f}, 충돌={col}, kturn={fsm.kturn_count} '
          f'{"OK" if parked_ok else "FAIL"}')

    # [3] 먼 초기위치(횡 1.9m > R) → PRE_REV 사전정렬로 K-turn 없이 정확 착지
    fsm3, traj3, col3 = _simulate((1.9, 1.2), 0.0, max_t=150.0)
    ymin3 = min(t[1] for t in traj3)
    x3 = min(traj3, key=lambda t: t[1])[0]
    ok3 = (fsm3.state == DONE and fsm3.kturn_count == 0
           and ymin3 < -0.7 and abs(x3) < 0.20 and not col3)
    fails += not ok3
    print(f'[3] PRE_REV 정렬: 최종={fsm3.state}, kturn={fsm3.kturn_count}, '
          f'최심 y={ymin3:.2f}, |x|@최심={abs(x3):.2f}, 충돌={col3} '
          f'{"OK" if ok3 else "FAIL"}')

    # [4] 중간 교란(스윙 후 횡 0.5m 틀어진 상태) → K-turn 복구 후 성공
    fsm4, traj4, col4 = _simulate((0.5, 0.35), math.radians(80), max_t=150.0)
    ymin4 = min(t[1] for t in traj4)
    x4 = min(traj4, key=lambda t: t[1])[0]
    ok4 = (fsm4.state == DONE and fsm4.kturn_count >= 1
           and ymin4 < -0.7 and abs(x4) < 0.20 and not col4)
    fails += not ok4
    print(f'[4] K-turn 복구: 최종={fsm4.state}, kturn={fsm4.kturn_count}, '
          f'최심 y={ymin4:.2f}, |x|@최심={abs(x4):.2f}, 충돌={col4} '
          f'{"OK" if ok4 else "FAIL"}')

    # [5] 리뷰#2 회귀: 후진 중 검출 소실 → FAIL=정지 '유지' (블라인드 후진 금지)
    clock5 = [0.0]
    f5 = ParkingFSM(now_fn=lambda: clock5[0])
    f5.state = B_ALIGN
    out = None
    for k in range(OBS_MISS_MAX + 1):
        clock5[0] += 0.1
        out = f5.tick(None)
    clock5[0] += 0.1
    ok5 = out == (FAIL, (0, 0)) and f5.tick(None) == (FAIL, (0, 0))
    fails += not ok5
    print(f'[5] 검출소실 안전정지: {OBS_MISS_MAX + 1}틱 None → {out}, '
          f'유지 확인 {"OK" if ok5 else "FAIL"}')

    # [6] 리뷰#3 회귀: EXIT 중 1틱 드롭아웃은 DONE 금지, 성공은 연속 확인으로만
    clock6 = [0.0]
    f6 = ParkingFSM(now_fn=lambda: clock6[0])
    f6.state = EXIT_FWD
    st_drop, cmd_drop = f6.tick(None)                 # 드롭아웃 1틱
    ok6 = st_drop == EXIT_FWD and cmd_drop == (0, PWM_FWD)
    st1, _ = f6.tick(SlotObs(0.0, 0.0, 2.0, 1.38))    # d>임계 1회 → 아직 EXIT
    ok6 = ok6 and st1 == EXIT_FWD
    for _ in range(EXIT_CONFIRM_N):
        st_fin, _ = f6.tick(SlotObs(0.0, 0.0, 2.0, 1.38))
    ok6 = ok6 and st_fin == DONE
    fails += not ok6
    print(f'[6] EXIT 드롭아웃 내성: 드롭={st_drop}, 1회확인={st1}, '
          f'연속확인 후={st_fin} {"OK" if ok6 else "FAIL"}')

    # [7] 후방캠 백업 정지: 라이다 깊이 미달(d>D_STOP)이라도 cam_stop=True면 HOLD
    clock7 = [0.0]
    f7 = ParkingFSM(now_fn=lambda: clock7[0])
    f7.state = B_ALIGN
    far = SlotObs(0.0, 0.0, D_STOP + 0.3, 1.38)        # 라이다는 아직 안 깊음
    st_no, _ = f7.tick(far, cam_stop=False)            # 카메라 없으면 계속 후진
    f7.state = B_ALIGN
    st_yes, cmd_yes = f7.tick(far, cam_stop=True)      # 카메라 back선 근접 → 정지
    ok7 = st_no == B_ALIGN and st_yes == HOLD and cmd_yes == (0, 0)
    fails += not ok7
    print(f'[7] 후방캠 백업정지: cam_stop=F→{st_no} / cam_stop=T→{st_yes} '
          f'{"OK" if ok7 else "FAIL"}')

    # [8] 리뷰(2차)#1 회귀: 기동 arming — 라이다 첫 스캔 전(장시간 None)에도
    #     FAIL로 잠기지 않고 정지 유지, 첫 검출 즉시 시퀀스 시작
    clock8 = [0.0]
    f8 = ParkingFSM(now_fn=lambda: clock8[0])
    ok8 = True
    for k in range(50):                    # 5s 동안 스캔 없음 (sllidar 스핀업 가정)
        clock8[0] = (k + 1) * 0.1
        st8, cmd8 = f8.tick(None)
        ok8 = ok8 and st8 == WAIT_OBS and cmd8 == (0, 0)
    clock8[0] += 0.1                       # 첫 유효 검출 → 즉시 진행 (FAIL 아님)
    st8b, cmd8b = f8.tick(SlotObs(-1.5, -math.pi / 2 + 0.02, 2.6, 1.38))
    ok8 = ok8 and st8b in (PRE_REV, A_SWING) and cmd8b is not None
    fails += not ok8
    print(f'[8] 기동 arming: 5s 무스캔 → {st8 if not ok8 else WAIT_OBS}(정지 유지), '
          f'첫 검출 → {st8b} {"OK" if ok8 else "FAIL"}')

    print(f'\n결과: {11 - fails}/11 통과 (정적4 + 폐루프3 + 회귀4)')
    return 1 if fails else 0


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        sys.exit(selftest())
    ros_main()
