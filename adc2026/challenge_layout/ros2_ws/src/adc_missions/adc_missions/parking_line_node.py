#!/usr/bin/env python3
"""
미션 ④ 후방 카메라 주차선 검출 노드 (라이다 주차의 **백업/교차검증** 층)

역할: 후방 C920e로 슬롯 흰 경계선을 직접 보고
  - e_y     : 슬롯 중심선의 횡오차 [m] (+ = 슬롯중심이 차 좌측; 라이다 Y_r=좌 규약과 일치)
  - e_theta : 양옆 side라인 기울기 [rad]
  - d_back  : 슬롯 안쪽(back) 가로선까지 거리 [m], 안 보이면 None
그리고 이를 /parking_line_info 로 발행. parking_node가 이것으로:
  (1) **중복 정지 트리거** — 라이다 깊이 OR 카메라 back선 근접 (안전측: 먼저 "충분히 깊다"는
      쪽이 이겨 과입고 방지) (2) 입고 정렬 교차검증/로그.
라이다가 여전히 1차 센서 — 카메라는 옆차가 없거나 라이다 사각인 특정 자세의 백업.

검출: BGR → BEV(후방캠 전용 캘리브) → Otsu 적응 흰마스크(어두운 바닥 vs 흰선, 고대비)
  → 컬럼 히스토그램으로 좌/우 side라인 2개(수직) → 중심·기울기
  → side 사이 코리도에서 가로 fill 높은 행 = back선 → 깊이

BEV 좌표: 열 x=횡(중앙=슬롯중심 기준), 행 y=깊이(하단=차 뒤 근거리, 상단=먼 뒤).

오프라인 테스트:
  python3 parking_line_node.py --selftest              # 합성 슬롯 기하 검증
  python3 parking_line_node.py --test <img> [--src ...] # 실사진 마스크/BEV 시각확인
"""
import sys
import math
import numpy as np
import cv2

# ---------------- BEV / 마스크 (📏 후방캠 장착 후 캘리브) ----------------
BEV_W, BEV_H = 240, 240
# 후방캠 원근 사다리꼴 (입력 비율; 차선과 별개 — 후방캠 틸트 38° 기준 초기값)
SRC_FRAC = [(0.05, 0.98), (0.30, 0.55), (0.70, 0.55), (0.95, 0.98)]
V_MIN_FLOOR, WHITE_S_MAX = 110, 70
REAR_PX_PER_M = 160.0            # BEV 픽셀→미터 (슬롯폭 950mm↔px 실측 교체)

# 슬롯 기하 (BEV px)
SLOT_W_PX = int(0.95 * REAR_PX_PER_M)     # ≈152
SIDE_MARGIN = 22                # side라인 추적 반폭
SIDE_MIN_FILL = 18             # side 컬럼피크 최소(행 수)
BACK_MIN_FRAC = 0.45           # back선: 코리도 폭 대비 가로 fill 비율
GAP_TOL = 0.45                 # 두 side 간격 허용오차 (SLOT_W_PX 대비)


class ParkingLineObs:
    def __init__(self, valid, e_y=0.0, e_theta=0.0, d_back=None, conf=0.0):
        self.valid = valid
        self.e_y, self.e_theta, self.d_back, self.conf = e_y, e_theta, d_back, conf

    def __repr__(self):
        db = 'None' if self.d_back is None else f'{self.d_back:.2f}'
        return (f'ParkingLineObs(valid={self.valid}, e_y={self.e_y:+.3f}, '
                f'e_th={math.degrees(self.e_theta):+.1f}deg, d_back={db}, '
                f'conf={self.conf:.2f})')


class ParkingLineDetectorCV:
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

    def bev_mask(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        M = self._matrix(bgr.shape)
        v = cv2.warpPerspective(hsv[:, :, 2], M, (BEV_W, BEV_H))
        s = cv2.warpPerspective(hsv[:, :, 1], M, (BEV_W, BEV_H))
        thr, _ = cv2.threshold(v, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        mask = ((v >= max(float(thr), V_MIN_FLOOR)) & (s <= WHITE_S_MAX))
        return mask.astype(np.uint8)

    def detect_mask(self, mask):
        """이미 이진화된 BEV 마스크(uint8 0/1)에서 슬롯 기하 추출 — 셀프테스트 공용."""
        conf = float(mask.mean())
        # 1) 좌/우 side라인: 하단 깊이밴드 컬럼합의 좌·우 최대
        band = mask[BEV_H // 3:, :]
        col = band.sum(axis=0)
        mid = BEV_W // 2
        lx = int(np.argmax(col[:mid]))
        rx = int(np.argmax(col[mid:])) + mid
        if col[lx] < SIDE_MIN_FILL or col[rx] < SIDE_MIN_FILL:
            return ParkingLineObs(False, conf=conf)
        gap = rx - lx
        if abs(gap - SLOT_W_PX) > GAP_TOL * SLOT_W_PX:
            return ParkingLineObs(False, conf=conf)

        # 2) 각 side라인 픽셀 x=f(y) 선적합 → 기울기·중심
        angs, x_at_bottom = [], []
        for base in (lx, rx):
            ys, xs = np.nonzero(mask[:, max(0, base - SIDE_MARGIN):
                                     base + SIDE_MARGIN])
            xs = xs + max(0, base - SIDE_MARGIN)
            if len(xs) < 10:
                return ParkingLineObs(False, conf=conf)
            k, b = np.polyfit(ys, xs, 1)           # x = k*y + b (거의 수직→k작음)
            angs.append(math.atan2(k, 1.0))        # 수직 기준 기울기
            x_at_bottom.append(k * (BEV_H - 1) + b)
        e_theta = float(np.mean(angs))
        center_x = float(np.mean(x_at_bottom))
        e_y = (BEV_W / 2 - center_x) / REAR_PX_PER_M   # +: 슬롯중심이 좌측

        # 3) back선: side 코리도 내에서 가로 fill 높은 '최상단(가장 먼)' 행
        x0, x1 = min(lx, rx) + SIDE_MARGIN, max(lx, rx) - SIDE_MARGIN
        d_back = None
        if x1 - x0 > 20:
            corridor = mask[:, x0:x1]
            rowfill = corridor.sum(axis=1) / float(x1 - x0)
            rows = np.where(rowfill > BACK_MIN_FRAC)[0]
            if len(rows) > 0:
                back_row = int(rows.min())         # 가장 먼(작은 y) 가로선
                # 깊이: 하단(BEV_H-1, 차 근접)에서 back선까지 → 미터
                d_back = (BEV_H - 1 - back_row) / REAR_PX_PER_M
        return ParkingLineObs(True, e_y, e_theta, d_back, conf)

    def detect(self, bgr):
        return self.detect_mask(self.bev_mask(bgr))


# ============================ ROS2 래퍼 ============================
def ros_main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import Float32MultiArray
    from cv_bridge import CvBridge

    class ParkingLineNode(Node):
        def __init__(self):
            super().__init__('parking_line_node')
            self.declare_parameter('image_topic', '/cam_rear/image_raw')
            topic = self.get_parameter('image_topic').value
            qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.bridge = CvBridge()
            self.det = ParkingLineDetectorCV()
            self.create_subscription(Image, topic, self.cb, qos)
            # [valid, e_y, e_theta, d_back(-1=None), conf]
            self.pub = self.create_publisher(Float32MultiArray,
                                             'parking_line_info', qos)

        def cb(self, msg: Image):
            try:
                bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                o = self.det.detect(bgr)
                m = Float32MultiArray()
                m.data = [1.0 if o.valid else 0.0, float(o.e_y),
                          float(o.e_theta),
                          -1.0 if o.d_back is None else float(o.d_back),
                          float(o.conf)]
                self.pub.publish(m)
                self.get_logger().info(str(o))
            except Exception as e:   # 리뷰(2차)#5: 콜백 예외 = 노드 사망 방지
                self.get_logger().error(f'parking_line cb 예외(계속 진행): {e}')

    rclpy.init()
    node = ParkingLineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ========================= 오프라인 테스트 =========================
def _synth_slot_mask(e_y_m=0.0, e_theta_deg=0.0, d_back_m=None):
    """합성 BEV 마스크: 슬롯폭 SLOT_W_PX, 중심 오프셋·기울기·back선 깊이 지정."""
    mask = np.zeros((BEV_H, BEV_W), np.uint8)   # (행=H, 열=W) — W≠H여도 유효
    cx = BEV_W / 2 - e_y_m * REAR_PX_PER_M         # e_y>0 → 중심 좌측
    th = math.radians(e_theta_deg)
    half = SLOT_W_PX / 2
    for y in range(BEV_H):
        dx = math.tan(th) * (y - (BEV_H - 1))      # 하단 기준 기울기
        for base in (cx - half + dx, cx + half + dx):
            xi = int(round(base))
            if 2 <= xi < BEV_W - 2:
                mask[y, xi - 1:xi + 2] = 1          # 3px 두께 side라인
    if d_back_m is not None:
        back_row = int((BEV_H - 1) - d_back_m * REAR_PX_PER_M)
        if 2 <= back_row < BEV_H - 2:
            xL = int(cx - half + math.tan(th) * (back_row - (BEV_H - 1)))
            xR = int(cx + half + math.tan(th) * (back_row - (BEV_H - 1)))
            mask[back_row - 1:back_row + 2, xL:xR] = 1
    return mask


def selftest():
    fails = 0
    det = ParkingLineDetectorCV()
    cases = [
        ('정렬',        0.0,   0.0,  0.6),
        ('횡오프셋+0.15', 0.15,  0.0,  0.6),
        ('기울기 10°',   0.0,  10.0,  0.6),
        ('back 미검출',  0.0,   0.0,  None),
    ]
    for name, ey, eth, db in cases:
        m = _synth_slot_mask(ey, eth, db)
        o = det.detect_mask(m)
        ok = o.valid
        if ok:
            ok &= abs(o.e_y - ey) < 0.03
            ok &= abs(o.e_theta - math.radians(eth)) < math.radians(4)
            if db is None:
                ok &= o.d_back is None
            else:
                ok &= o.d_back is not None and abs(o.d_back - db) < 0.05
        fails += not ok
        print(f'[{name}] {o} {"OK" if ok else "FAIL"}')

    # 슬롯 없음(빈 마스크) → invalid
    o = det.detect_mask(np.zeros((BEV_H, BEV_W), np.uint8))
    ok = not o.valid
    fails += not ok
    print(f'[슬롯없음→invalid] valid={o.valid} {"OK" if ok else "FAIL"}')

    print(f'\n결과: {5 - fails}/5 통과')
    return 1 if fails else 0


def test_image(img_path, out_path, src=None):
    bgr = cv2.imread(img_path)
    if bgr is None:
        print('이미지 열기 실패:', img_path); return 1
    det = ParkingLineDetectorCV(src)
    mask = det.bev_mask(bgr)
    o = det.detect_mask(mask)
    print(f'검출: {o}')
    vis = cv2.cvtColor(mask * 255, cv2.COLOR_GRAY2BGR)
    cv2.line(vis, (BEV_W // 2, 0), (BEV_W // 2, BEV_H - 1), (255, 255, 0), 1)
    canvas = np.hstack([cv2.resize(bgr, (BEV_H, BEV_H)), vis])
    cv2.imwrite(out_path, canvas)
    print('저장:', out_path, '(좌: 원본, 우: BEV 흰마스크+중심선)')
    return 0


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        sys.exit(selftest())
    if '--test' in sys.argv:
        img = sys.argv[sys.argv.index('--test') + 1]
        out = 'parkline_test.jpg'
        if '--out' in sys.argv:
            out = sys.argv[sys.argv.index('--out') + 1]
        src = None
        if '--src' in sys.argv:
            vals = [float(v) for v in sys.argv[sys.argv.index('--src') + 1].split(',')]
            src = [(vals[i], vals[i + 1]) for i in range(0, 8, 2)]
        sys.exit(test_image(img, out, src))
    ros_main()
