#!/usr/bin/env python3
"""
미션 ③ 신호등 정지·출발 노드

규정: 빨간불 → 횡단보도 앞 구역 정차, 초록 변경 후 5초 이내 재출발,
      종료라인을 차량 앞부분이 통과하면 성공.

인지 (2중화):
  주: yolov8_node /detections의 traffic_light bbox 내부 HSV 색판정
  백업: 상단 ROI 전체에서 red/green 글로우 마스크 블롭 (YOLO 없이 동작)
       → 실물 사진 2장(trafficlight_1/2.jpg)으로 임계값 실측 완료:
         red 0.92%/green 0.00% vs red 0.00%/green 2.49% — 교차오염 없음
정지 위치: BEV 행별 흰색 채움비로 횡단보도/정지선 밴드 검출(차선 2줄=~6% vs 밴드>35%)

제어: 미션1 pure_pursuit의 'motion_override' mux로 개입
  APPROACH(개입 없음) → SLOW(빨강 원거리, 감속 직진) → STOPPED(정지 유지)
  → GO(초록 디바운스 즉시 해제) → DONE(통과 타이머)

오프라인 테스트:
  python3 traffic_stop_go_node.py --test <이미지> [--src fx1,fy1,...]  # 색+정지선
  python3 traffic_stop_go_node.py --selftest                            # FSM 시나리오
"""
import sys
import time
import numpy as np
import cv2

# ---------------- 파라미터 (📏=실차 캘리브) ----------------
# 신호등 색 마스크 (실물 사진 실측 기반)
RED_H_LO, RED_H_HI = 10, 170          # H<10 or H>170
LIGHT_S_MIN, LIGHT_V_MIN = 120, 150
GRN_H_LO, GRN_H_HI = 40, 95
ROI_TOP_FRAC = 0.55                   # 신호등 탐색: 상단 55% (트러스에 낮게 걸림)
MIN_BLOB_AREA_FRAC = 0.001            # 상단ROI 대비 최소 블롭 (0.1%)
AREA_NEAR_FRAC = 0.015                # 📏 등이 이만큼 크면 '충분히 접근' failsafe

# 정지선/횡단보도 (BEV) — 미션1과 동일 좌표계 📏
SRC_FRAC = [(0.02, 0.98), (0.35, 0.60), (0.65, 0.60), (0.98, 0.98)]
BEV_W, BEV_H = 320, 240
V_MIN_FLOOR, WHITE_S_MAX = 110, 70
BAND_FILL_MIN = 0.35                  # 행 채움비 35%↑ = 정지선/횡단보도 밴드
STOP_AT_ROW_FRAC = 0.72               # 📏 밴드가 BEV 이 비율 아래로 오면 정지

# FSM
GREEN_DEBOUNCE_N = 2                  # 연속 N프레임 초록 → 출발 (5초 여유 대비 ~0.2s)
SPEED_SLOW = 70                       # SLOW 상태 PWM (직진)
T_PASS_S = 4.0                        # GO 후 이 시간 지나면 DONE
# 리뷰#8: 빨강 관측 양방향 디바운스 — 검출 플리커로 SLOW↔APPROACH 널뛰기 방지
RED_SEEN_N = 2                        # 연속 N프레임 빨강 → SLOW 진입
RED_LOST_N = 3                        # SLOW 중 연속 N프레임 비-빨강 → APPROACH 복귀
# 리뷰#7: STOPPED 최후수단 폴백 — 정지 후 신호가 '아예 안 보이는' 상태가 지속되면 출발
#   (Red가 보이는 동안엔 절대 발동하지 않음 — 적신호 출발 벌점 방지.
#    정지 위치에서 등이 카메라 FOV를 벗어나는 장착 리스크에 대한 안전망)
STOPPED_TIMEOUT_S = 45.0
NONE_FB_N = 5                         # 폴백 순간에도 연속 N프레임 미검출이어야 함

APPROACH, SLOW, STOPPED, GO, DONE = 'APPROACH', 'SLOW', 'STOPPED', 'GO', 'DONE'


class TrafficLightCV:
    """상단 ROI에서 red/green 글로우 블롭 검출. returns (color|None, area_frac, bbox|None)"""

    def detect(self, bgr):
        h, w = bgr.shape[:2]
        roi = bgr[:int(h * ROI_TOP_FRAC)]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        bright = (S > LIGHT_S_MIN) & (V > LIGHT_V_MIN)
        masks = {
            'Red': (((H < RED_H_LO) | (H > RED_H_HI)) & bright),
            'Green': ((H >= GRN_H_LO) & (H <= GRN_H_HI) & bright),
        }
        best = (None, 0.0, None)
        for color, m in masks.items():
            m8 = m.astype(np.uint8)
            n, labels, stats, _ = cv2.connectedComponentsWithStats(m8, 8)
            if n < 2:
                continue
            i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            area = stats[i, cv2.CC_STAT_AREA]
            frac = area / float(roi.shape[0] * roi.shape[1])
            if frac >= MIN_BLOB_AREA_FRAC and frac > best[1]:
                x, y, bw, bh = stats[i, :4]
                best = (color, frac, (int(x), int(y), int(bw), int(bh)))
        return best

    @staticmethod
    def color_in_bbox(bgr, x, y, w, h):
        """YOLO bbox가 있을 때: bbox 내부 색비율 판정 (ros2_book 방식)"""
        roi = bgr[max(0, y):y + h, max(0, x):x + w]
        if roi.size == 0:
            return None
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        H, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        bright = (S > LIGHT_S_MIN) & (V > LIGHT_V_MIN)
        r = (((H < RED_H_LO) | (H > RED_H_HI)) & bright).mean()
        g = ((H >= GRN_H_LO) & (H <= GRN_H_HI) & bright).mean()
        if max(r, g) < 0.02:
            return None
        return 'Red' if r >= g else 'Green'


class StopLineCV:
    """BEV 행별 흰색 채움비로 정지선/횡단보도 밴드 검출. returns 밴드 최하단 row frac|None"""

    def __init__(self, src_frac=None):
        self.src_frac = src_frac or SRC_FRAC
        self._M, self._shape = None, None

    def _matrix(self, shape):
        if self._M is None or self._shape != shape[:2]:
            h, w = shape[:2]
            src = np.float32([[fx * w, fy * h] for fx, fy in self.src_frac])
            dst = np.float32([[0, BEV_H], [0, 0], [BEV_W, 0], [BEV_W, BEV_H]])
            self._M = cv2.getPerspectiveTransform(src, dst)
            self._shape = shape[:2]
        return self._M

    def detect(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        M = self._matrix(bgr.shape)
        v = cv2.warpPerspective(hsv[:, :, 2], M, (BEV_W, BEV_H))
        s = cv2.warpPerspective(hsv[:, :, 1], M, (BEV_W, BEV_H))
        thr, _ = cv2.threshold(v, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        mask = (v >= max(float(thr), V_MIN_FLOOR)) & (s <= WHITE_S_MAX)
        fill = mask.mean(axis=1)                      # 행별 채움비
        rows = np.where(fill > BAND_FILL_MIN)[0]
        if len(rows) == 0:
            return None
        return float(rows.max()) / BEV_H              # 최하단(가장 가까운) 밴드 행 비율


class StopGoFSM:
    def __init__(self, now_fn=time.monotonic):
        self.now = now_fn
        self.state = APPROACH
        self._green_cnt = 0
        self._t_go = None
        self._red_seen = 0    # 리뷰#8: 연속 빨강 카운터
        self._red_lost = 0    # 리뷰#8: SLOW 중 연속 비-빨강 카운터
        self._t_stopped = None
        self._none_streak = 0  # 리뷰#7: 연속 미검출 카운터

    def tick(self, color, band_row_frac):
        t = self.now()
        if self.state == DONE:
            return DONE, None

        # 빨강 관측 디바운스 (리뷰#8)
        if color == 'Red':
            self._red_seen += 1
            self._red_lost = 0
        else:
            self._red_seen = 0
            self._red_lost += 1
        self._none_streak = self._none_streak + 1 if color is None else 0

        if self.state == GO:
            if t - self._t_go > T_PASS_S:
                self.state = DONE
                return DONE, None
            return GO, None                            # 차선추종에 맡김

        if self.state == STOPPED:
            if color == 'Green':
                self._green_cnt += 1
                if self._green_cnt >= GREEN_DEBOUNCE_N:
                    self.state = GO
                    self._t_go = t
                    return GO, None
            else:
                self._green_cnt = 0
            # 리뷰#7 최후수단: 신호 미검출 '지속' + 타임아웃 → 출발
            # (Red가 한 번이라도 보이면 _none_streak 리셋 → 절대 적신호 출발 없음)
            if (self._none_streak >= NONE_FB_N
                    and t - self._t_stopped > STOPPED_TIMEOUT_S):
                self.state = GO
                self._t_go = t
                return GO, None
            return STOPPED, (0, 0, 0)

        if self.state == SLOW:
            if self._red_lost > RED_LOST_N:            # 플리커는 흡수, 진짜 소실만 복귀
                self.state = APPROACH
                return APPROACH, None
            near_line = (band_row_frac is not None
                         and band_row_frac > STOP_AT_ROW_FRAC)
            if near_line:
                self.state = STOPPED
                self._t_stopped = t
                return STOPPED, (0, 0, 0)
            return SLOW, (0, SPEED_SLOW, SPEED_SLOW)   # 감속 직진(직선 구간)

        # APPROACH
        if self._red_seen >= RED_SEEN_N:
            self.state = SLOW
            near_line = (band_row_frac is not None
                         and band_row_frac > STOP_AT_ROW_FRAC)
            if near_line:
                self.state = STOPPED
                self._t_stopped = t
                return STOPPED, (0, 0, 0)
            return SLOW, (0, SPEED_SLOW, SPEED_SLOW)
        return APPROACH, None


# ============================ ROS2 래퍼 ============================
def ros_main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    from std_msgs.msg import String
    from interfaces_pkg.msg import DetectionArray, MotionCommand

    class TrafficStopGoNode(Node):
        def __init__(self):
            super().__init__('traffic_stop_go_node')
            qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.bridge = CvBridge()
            self.tl = TrafficLightCV()
            self.sl = StopLineCV()
            self.fsm = StopGoFSM()
            self._yolo_bbox = None
            self._det_time = None       # 리뷰(2차)#2: bbox 신선도
            self.create_subscription(Image, '/cam_front/image_raw',
                                     self.img_cb, qos)
            self.create_subscription(DetectionArray, 'detections',
                                     self.det_cb, qos)
            self.pub_ovr = self.create_publisher(MotionCommand,
                                                 'motion_override', 1)
            # 리뷰(2차)#4: 적신호 정지는 우선 stop 채널 — 통합 주행 시 다른 미션
            # 노드의 주행 override가 정지를 덮지 못하게 (적신호 출발 벌점 방지)
            self.pub_stop = self.create_publisher(MotionCommand,
                                                  'motion_override_stop', 1)
            self.pub_state = self.create_publisher(String, 'traffic_state', 1)

        def det_cb(self, msg):
            self._yolo_bbox = None
            for det in msg.detections:
                if det.class_name == 'traffic_light':
                    b = det.bbox
                    self._yolo_bbox = (int(b.center.position.x - b.size.x / 2),
                                       int(b.center.position.y - b.size.y / 2),
                                       int(b.size.x), int(b.size.y))
                    break
            self._det_time = self.get_clock().now()

        def img_cb(self, msg):
            try:
                bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                # 주: YOLO bbox 내부 판정 / 백업: 블롭 검출
                # 리뷰(2차)#2: YOLO 두절 시 낡은 bbox가 엉뚱한 영역을 판정하지
                # 않도록 신선한(0.5s) bbox만 사용 — 스테일이면 블롭 백업으로
                fresh = (self._det_time is not None and
                         (self.get_clock().now() - self._det_time).nanoseconds
                         * 1e-9 < 0.5)
                color = None
                if fresh and self._yolo_bbox is not None:
                    color = TrafficLightCV.color_in_bbox(bgr, *self._yolo_bbox)
                if color is None:
                    color, frac, _ = self.tl.detect(bgr)
                    # failsafe: 등이 화면에 충분히 크면 접근 근거로도 활용 가능
                band = self.sl.detect(bgr)
                state, ovr = self.fsm.tick(color, band)
                if ovr is not None:
                    m = MotionCommand()
                    m.steering, m.left_speed, m.right_speed = ovr
                    # 완전정지(STOPPED)는 stop 채널(우선), SLOW 감속은 일반
                    if state == STOPPED:
                        self.pub_stop.publish(m)
                    else:
                        self.pub_ovr.publish(m)
                s = String()
                s.data = f'{state}|{color}|{band if band else -1:.2f}'
                self.pub_state.publish(s)
                self.get_logger().info(s.data)
            except Exception as e:      # 리뷰(2차)#5: 콜백 예외 = 노드 사망 방지
                self.get_logger().error(f'img_cb 예외(계속 진행): {e}')

    rclpy.init()
    node = TrafficStopGoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ========================= 오프라인 테스트 =========================
def test_image(img_path, out_path, src=None):
    bgr = cv2.imread(img_path)
    if bgr is None:
        print('이미지 열기 실패:', img_path)
        return 1
    color, frac, bbox = TrafficLightCV().detect(bgr)
    band = StopLineCV(src).detect(bgr)
    print(f'신호등: {color} (블롭 {frac * 100:.2f}%), '
          f'정지선/횡단보도 밴드 row_frac: {band}')
    vis = bgr.copy()
    if bbox:
        x, y, w, h = bbox
        c = (0, 0, 255) if color == 'Red' else (0, 255, 0)
        cv2.rectangle(vis, (x, y), (x + w, y + h), c, 3)
        cv2.putText(vis, f'{color} {frac*100:.1f}%', (x, max(20, y - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, c, 2)
    cv2.imwrite(out_path, vis)
    print('저장:', out_path)
    return 0


def selftest():
    fails = 0
    clock = [0.0]
    fsm = StopGoFSM(now_fn=lambda: clock[0])
    seq = []
    # 시나리오: 초록 원거리(통과유지) → 빨강 원거리 → 빨강+밴드근접 → 2s 정지
    #          → 초록×2 → GO → T_PASS 후 DONE
    script = ([('Green', 0.3)] * 3 + [('Red', 0.4)] * 5 + [('Red', 0.8)] * 20
              + [('Green', 0.8)] * 2 + [(None, None)] * 45)
    for i, (c, b) in enumerate(script):
        clock[0] = i * 0.1
        st, ovr = fsm.tick(c, b)
        seq.append((round(clock[0], 1), st, ovr))

    def state_at(t):
        return next(s for tt, s, _ in seq if abs(tt - t) < 0.01)

    checks = [
        ('초록 원거리서 개입 없음', seq[1][1] == APPROACH and seq[1][2] is None),
        ('빨강 원거리 → SLOW 감속', state_at(0.4) == SLOW
         and seq[4][2] == (0, SPEED_SLOW, SPEED_SLOW)),
        ('빨강+밴드근접 → STOPPED(0,0,0)', state_at(1.0) == STOPPED
         and seq[10][2] == (0, 0, 0)),
        ('초록 2프레임 디바운스 → GO', state_at(2.9) == GO),
        ('GO 중 개입 없음(차선추종 복귀)', seq[30][2] is None),
        ('T_PASS 후 DONE', seq[-1][1] == DONE),
    ]
    for name, ok in checks:
        fails += not ok
        print(f'[{"OK" if ok else "FAIL"}] {name}')

    # [7] 리뷰#8 회귀: SLOW 중 플리커(None 1~2프레임)에도 SLOW 유지
    clock7 = [0.0]
    f7 = StopGoFSM(now_fn=lambda: clock7[0])
    seq7 = [('Red', 0.4), ('Red', 0.4), (None, 0.4), ('Red', 0.4),
            (None, 0.4), (None, 0.4), ('Red', 0.4)]
    states7 = []
    for i, (c, b) in enumerate(seq7):
        clock7[0] = i * 0.1
        st, _ = f7.tick(c, b)
        states7.append(st)
    ok7 = states7[1] == SLOW and all(s == SLOW for s in states7[1:])
    fails += not ok7
    print(f'[{"OK" if ok7 else "FAIL"}] 플리커 내성: {states7} (전부 SLOW 유지)')

    # [8] 리뷰#7 회귀: STOPPED 폴백 — 미검출 지속+타임아웃→GO / Red 지속이면 절대 안 됨
    clock8 = [0.0]
    f8 = StopGoFSM(now_fn=lambda: clock8[0])
    f8.tick('Red', 0.4)
    clock8[0] = 0.1
    f8.tick('Red', 0.8)                    # STOPPED 진입 (t=0.1)
    states8 = []
    for k in range(12):                    # None 지속, 5s 간격 → t≈60s
        clock8[0] = 0.1 + (k + 1) * 5.0
        st, _ = f8.tick(None, 0.8)
        states8.append(st)
    # 폴백 GO가 발동돼야 함 (이후 T_PASS 경과로 DONE 전이는 정상)
    ok8a = GO in states8
    st = states8[-1]
    clock9 = [0.0]
    f9 = StopGoFSM(now_fn=lambda: clock9[0])
    f9.tick('Red', 0.4)
    clock9[0] = 0.1
    f9.tick('Red', 0.8)
    for k in range(12):                    # Red 지속 60s → 폴백 금지
        clock9[0] = 0.1 + (k + 1) * 5.0
        st9, _ = f9.tick('Red', 0.8)
    ok8b = st9 == STOPPED
    fails += not (ok8a and ok8b)
    print(f'[{"OK" if (ok8a and ok8b) else "FAIL"}] STOPPED 폴백: '
          f'미검출 60s→{st} / Red 지속 60s→{st9} (기대 GO/STOPPED)')

    total = len(checks) + 2
    print(f'\n결과: {total - fails}/{total} 통과')
    return 1 if fails else 0


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        sys.exit(selftest())
    if '--test' in sys.argv:
        img = sys.argv[sys.argv.index('--test') + 1]
        out = 'tl_test_out.jpg'
        if '--out' in sys.argv:
            out = sys.argv[sys.argv.index('--out') + 1]
        src = None
        if '--src' in sys.argv:
            vals = [float(v) for v in sys.argv[sys.argv.index('--src') + 1].split(',')]
            src = [(vals[i], vals[i + 1]) for i in range(0, 8, 2)]
        sys.exit(test_image(img, out, src))
    ros_main()
