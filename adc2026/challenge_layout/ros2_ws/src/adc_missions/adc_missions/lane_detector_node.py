#!/usr/bin/env python3
"""
미션 ① 차선검출 노드 — BEV + 슬라이딩윈도우 (LIMO limo_lane_detection 알고리즘의 rclpy 이식)

구조:
  LaneDetectorCV : ROS 의존성 없는 순수 OpenCV 파이프라인 (오프라인 테스트 가능)
  LaneDetectorNode : rclpy 래퍼 (usb_cam 이미지 구독 → LaneInfo 발행)

파이프라인:
  BGR → HSV 흰색 마스크(트랙=검정, 차선=흰색, 고대비) → BEV 원근변환
  → 하단 히스토그램으로 좌/우 차선 베이스 → 슬라이딩윈도우 추적
  → 윈도우별 차선중앙점(mid) 산출 → target_points (BEV 픽셀좌표)

출력 좌표계(BEV 픽셀): lane_pure_pursuit_node와 약속 —
  CAR_CENTER_PX = (BEV_W/2, BEV_H-1),  PX_PER_M = BEV 캘리브레이션으로 결정.

오프라인 테스트 (ROS 불필요, 이 파일 단독):
  python3 lane_detector_node.py --test <이미지> [--out out.jpg]

실차 실행 (Ubuntu 22.04 + ROS2 Humble):
  ros2 run usb_cam usb_cam_node_exe --ros-args -r __ns:=/cam_front ...
  python3 lane_detector_node.py            # /cam_front/image_raw 구독
"""
import sys
import numpy as np
import cv2

# ---------------- 튜닝 파라미터 (📏 실차 캘리브 대상) ----------------
# 흰색 마스크 (HSV): 무채색(S) + 밝기(V)는 BEV 내 Otsu 적응 임계 (검정로드 vs 흰선 이분)
#   고정 임계는 실내조명에서 실패 확인(steering_1.jpg: 차선 V≈160) → 적응형 채택
V_MIN_FLOOR = 110        # Otsu 결과가 이보다 낮아지지 않게 (전부 어두울 때 오검출 방지)
WHITE_S_MAX = 70

# BEV 출력 크기 (작게 → 연산 절약; C920 640x480 입력 기준)
BEV_W, BEV_H = 320, 240

# BEV 원근변환 소스 사다리꼴 (입력 이미지 크기에 대한 비율; 카메라 장착 후 필수 캘리브)
#   순서: 좌하, 좌상, 우상, 우하 (x비율, y비율)
# 📏 2026-07-18 실차 캘리브 (run_20260718_164609 직선 프레임에서 차선 2선 RANSAC 피팅
#   → 차선폭 850mm=150px·수직 강제 호모그래피 역산. 직선/커브 프레임 검증 완료):
#   - 차선이 BEV에서 수직 평행, 주차박스는 직사각형으로 복원됨 (이전: ~30° 전단 → 상시 우향 편향)
#   - 하단 모서리가 이미지 밖(x<0, x>1)인 건 정상 — BEV가 이미지보다 넓은 지면을 커버
#   ⚠️ 카메라 마운트(높이/피치/요)를 움직이면 재캘리브 필수
#   ⚠️ 세로 스케일(전방거리)은 점선 실측 대기 — 점선 1마디+빈틈 길이를 줄자로 재면 확정 가능
SRC_FRAC = [(-0.1582, 0.9792), (0.0908, 0.6188), (0.8977, 0.6188), (1.1582, 0.9792)]

# 슬라이딩윈도우
N_WINDOWS = 9
WIN_MARGIN = 35          # 윈도우 반폭 [px]
MIN_PIX = 25             # 윈도우 내 최소 픽셀 수
# 리뷰(2차)#7: 히스토그램 베이스 임계 — 이전 300은 255스케일 합(≈흰 1.2px)이라
# 사실상 무필터였음. '흰 픽셀 수'로 의미를 고정 (하단 1/3 = 80행 중 최소 개수)
HIST_PEAK_MIN_PX = 10

# 차선 폭 (BEV 픽셀; 850mm ↔ 캘리브로 환산. 한쪽 차선만 보일 때 오프셋용)
LANE_WIDTH_PX = 150

# ---------------- 외부 노이즈 억제 (autovehi RightSolidLineDetector 이식) ----------------
# 참조 저장소(jsahn-cpu/autovehi)는 edge∩white_mask + HoughLinesP 로 '가늘고 긴' 구조만
# 남겨 외부 노이즈(주차박스 채움, 유리벽 반사, 정지선 블록, 바닥 글자)를 애초에 후보에서
# 배제하고, 프레임 간 점프게이트(LANE_MAX_JUMP_PX / LANE_LOST_RESET_COUNT)로 멀리 있는
# 노이즈 피크가 차선을 가로채지 못하게 한다. 여기 BEV+슬라이딩윈도우 파이프라인에는
# 동일 '목적'을 두 축으로 이식한다 (알고리즘 골격은 유지 — 검증된 캘리브 보존):
#   (A) 연결성분 형상필터: 차선은 BEV에서 '가늘고 세로로 긴' 획. 넓거나 꽉 찬 덩어리는 제거.
#       → autovehi의 edge∩white(=획 경계만) + Hough(=선형 구조만)에 대응.
#   (B) 시간축 베이스 점프게이트: 히스토그램 베이스가 직전 프레임 대비 과도하게 튀면
#       직전 근방을 우선 신뢰. → autovehi LANE_MAX_JUMP_PX / LANE_LOST_RESET_COUNT 대응.
# ⚠️ 점선(중앙선)은 프레임마다 같은 x에 다시 나타나므로 점프게이트에 안전(멀리 튀는 것만 배제).
# '블록' 판정 = 꽉 참(fill) + 큰 면적 + 양방향으로 큼(min(w,h)). 차선 획은 채워져 있어도
# 폭이 좁아 min(w,h)가 작다 → 보존. 주차박스 채움·반사패치·바닥 글자만 걸린다.
NOISE_FILL_RATIO = 0.62   # bbox 대비 채움비가 이 이상이면 '획'이 아닌 채워진 영역
NOISE_SOLID_AREA = 700    # AND: 이 면적 이상
NOISE_MIN_BLOB_DIM = 30   # AND: min(w,h)가 이 이상(양방향으로 큰 덩어리) [BEV px]
NOISE_MIN_AREA = 20       # 잔여 스펙클 제거 [px]

BASE_MAX_JUMP_PX = 60     # 직전 베이스 대비 허용 점프(초과 시 직전 근방 우선) [BEV px]
BASE_LOST_RESET = 10      # 이 프레임 수만큼 미검출 지속 시 추적 리셋 (autovehi LOST_RESET_COUNT)

# (C) 좌우 실선 '바깥' 노이즈 전면 배제 — 검출된 두 실선으로 둘러싼 코리도 밖은 전부 버림.
#   → autovehi의 ROI 사다리꼴 + 위치밴드(RIGHT_LINE_MIN/MAX_X_RATIO)에 대응.
#   좌우 베이스 [lx, rx]에 바깥 마진을 더한 세로 밴드만 남기고, 그 밖의 흰 픽셀은
#   히스토그램 베이스 선점(추적 중)·슬라이딩윈도우 대상에서 모두 제외한다.
#   마진 = 실선 두께 + 곡선/점프 여유. 코리도폭 ≈ LANE_WIDTH_PX + 2·마진.
#   코리도는 세로 밴드가 아니라 '위로 갈수록 넓어지는 사다리꼴' — 하단(near-car)은 마진만큼
#   좁게(바깥노이즈 강하게 배제), 상단(far)은 CURVE_PX만큼 더 넓혀 곡선 상단이 안 잘리게 한다.
LANE_CORRIDOR_MARGIN_PX = 25   # 하단 바깥 마진(실선 두께+여유) [BEV px]
LANE_CORRIDOR_CURVE_PX = 65    # 상단 추가 확장(곡률 허용) — 이만큼의 좌우 곡선 이동까지 미클리핑
# 정적 가장자리 무시 — 코트 밖/최외곽 스트립(캘리브상 실선이 놓일 수 없는 영역)은 추적 이전
#   (cold-start)에도 베이스 후보에서 제외. → autovehi 위치밴드 RIGHT_LINE_MIN/MAX_X_RATIO 대응.
#   차선은 BEV 중앙부에 복원되므로 최외곽 EDGE 컬럼엔 실선이 없음(첫 프레임 바깥노이즈 선점 차단).
LANE_EDGE_IGNORE_PX = 40


class LaneDetectorCV:
    """ROS 없이 동작하는 차선검출 코어. detect(bgr) → (target_points, debug_bgr)"""

    def __init__(self, bev_w=BEV_W, bev_h=BEV_H, src_frac=None):
        self.bev_w, self.bev_h = bev_w, bev_h
        self.src_frac = src_frac or SRC_FRAC
        self._M = None
        self._in_shape = None
        # (B) 시간축 추적 상태 — 노드가 self.det 하나를 프레임마다 재사용하므로 유지됨
        #     (오프라인 --test 는 프레임 1장 → prev None → 원 알고리즘과 동일 동작)
        self.prev_lx = None
        self.prev_rx = None
        self.lost_count = 0

    def reset(self):
        self.prev_lx = None
        self.prev_rx = None
        self.lost_count = 0

    def _reject_noise_blobs(self, bev):
        """(A) 연결성분 형상필터 — 차선 '획'만 남기고 넓은/꽉 찬 노이즈 덩어리 제거.

        차선선은 BEV에서 '가는 획'이라 채워져 있어도 폭(min(w,h))이 좁다 → 보존.
        주차박스 채움·반사패치·바닥 글자는 채움비가 높고 양방향으로 커서 걸린다.
        (연결성분 #1처럼 좌우선+곡선이 이어진 얇은 구조는 fill이 낮아 통과)"""
        n, labels, stats, _ = cv2.connectedComponentsWithStats(bev, connectivity=8)
        if n <= 1:
            return bev
        keep = np.zeros(bev.shape, np.uint8)
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if area < NOISE_MIN_AREA:               # 스펙클
                continue
            fill = area / float(max(1, w * h))
            if (area > NOISE_SOLID_AREA and fill > NOISE_FILL_RATIO
                    and min(w, h) > NOISE_MIN_BLOB_DIM):
                continue                            # 꽉 찬 블록(채움/반사/글자)
            keep[labels == i] = 255
        return keep

    def _pick_base(self, hist, lo, hi, prev):
        """(B) 구간 [lo,hi) 에서 차선 베이스 x 선택 + 점프게이트.

        직전 베이스가 있으면 전역 argmax가 직전 대비 과도하게 튈 때(멀리 있는 노이즈
        피크) 직전 근방 밴드를 우선 신뢰한다. returns (x, ok)."""
        gx = int(np.argmax(hist[lo:hi])) + lo
        g_ok = hist[gx] >= HIST_PEAK_MIN_PX
        if prev is None or self.lost_count >= BASE_LOST_RESET:
            return gx, g_ok
        if abs(gx - int(prev)) <= BASE_MAX_JUMP_PX:
            return gx, g_ok
        # 전역 피크가 직전에서 크게 튐 → 직전 근방 밴드 재탐색
        a = max(lo, int(prev) - BASE_MAX_JUMP_PX)
        b = min(hi, int(prev) + BASE_MAX_JUMP_PX)
        if b > a:
            bx = int(np.argmax(hist[a:b])) + a
            if hist[bx] >= HIST_PEAK_MIN_PX:
                return bx, True                      # 근방의 진짜 차선
        return int(prev), False                       # 근방에 없음 → 이 프레임 이 사이드 미검출

    def _perspective(self, shape):
        if self._M is not None and self._in_shape == shape[:2]:
            return self._M
        h, w = shape[:2]
        src = np.float32([[fx * w, fy * h] for fx, fy in self.src_frac])
        dst = np.float32([[0, self.bev_h], [0, 0],
                          [self.bev_w, 0], [self.bev_w, self.bev_h]])
        self._M = cv2.getPerspectiveTransform(src, dst)
        self._in_shape = shape[:2]
        return self._M

    def detect(self, bgr):
        """returns (target_points [(x,y) BEV px, 아래→위 순], debug BEV BGR)"""
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        M = self._perspective(bgr.shape)
        # BEV로 먼저 워핑 후 그 안에서 적응 임계 → 조명 변화에 강건
        v_bev = cv2.warpPerspective(hsv[:, :, 2], M, (self.bev_w, self.bev_h))
        s_bev = cv2.warpPerspective(hsv[:, :, 1], M, (self.bev_w, self.bev_h))
        otsu_thr, _ = cv2.threshold(v_bev, 0, 255,
                                    cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        thr = max(float(otsu_thr), float(V_MIN_FLOOR))
        bev = ((v_bev >= thr) & (s_bev <= WHITE_S_MAX)).astype(np.uint8) * 255
        bev = cv2.morphologyEx(bev, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        # (A) 외부 노이즈(채움/반사/정지선/글자) 형상필터 — autovehi edge∩white+Hough 이식
        bev = self._reject_noise_blobs(bev)

        # 하단 1/3 히스토그램으로 좌/우 베이스 (흰 픽셀 '개수' 단위 — 리뷰(2차)#7)
        # (B) 점프게이트로 멀리 있는 노이즈 피크의 베이스 가로채기 방지 — autovehi 트래킹 이식
        hist = (bev[self.bev_h * 2 // 3:, :] > 0).sum(axis=0)
        mid = self.bev_w // 2
        # (C) 정적 가장자리 무시 — cold-start에도 최외곽(코트 밖) 노이즈는 베이스 후보에서 제외
        if LANE_EDGE_IGNORE_PX > 0:
            hist[:LANE_EDGE_IGNORE_PX] = 0
            hist[self.bev_w - LANE_EDGE_IGNORE_PX:] = 0
        # (C) 추적 중이면 직전 실선 코리도 밖 히스토그램을 눌러, 바깥 노이즈가 베이스를 선점 못 하게
        if (self.prev_lx is not None and self.prev_rx is not None
                and self.lost_count < BASE_LOST_RESET):
            gx0 = max(0, int(self.prev_lx) - LANE_CORRIDOR_MARGIN_PX)
            gx1 = min(self.bev_w, int(self.prev_rx) + LANE_CORRIDOR_MARGIN_PX)
            gated = np.zeros_like(hist)
            gated[gx0:gx1] = hist[gx0:gx1]
            hist = gated
        lx, l_ok = self._pick_base(hist, 0, mid, self.prev_lx)
        rx, r_ok = self._pick_base(hist, mid, self.bev_w, self.prev_rx)
        # 이 프레임의 near-car 베이스를 추적 기준으로 저장(윈도우가 lx/rx를 위로 갱신하기 전)
        if l_ok:
            self.prev_lx = float(lx)
        if r_ok:
            self.prev_rx = float(rx)
        if l_ok or r_ok:
            self.lost_count = 0
        else:
            self.lost_count += 1
            if self.lost_count > BASE_LOST_RESET:
                self.prev_lx = self.prev_rx = None

        # (C) 좌우 실선 바깥 노이즈 완전 배제 — 사다리꼴 코리도 밖 마스크 제거(윈도우 대상에서 삭제).
        #     하단은 좁게(강한 바깥배제), 위로 갈수록 CURVE_PX만큼 넓혀 곡선 상단 미클리핑.
        left_bounds = right_bounds = None
        if l_ok or r_ok:
            base_l = float(lx if l_ok else rx - LANE_WIDTH_PX)
            base_r = float(rx if r_ok else lx + LANE_WIDTH_PX)
            rows = np.arange(self.bev_h)
            # y가 작을수록(위/far) 확장량 ↑ : 마진 → 마진+CURVE_PX 선형
            widen = (LANE_CORRIDOR_MARGIN_PX
                     + LANE_CORRIDOR_CURVE_PX
                     * (self.bev_h - 1 - rows) / max(1, self.bev_h - 1))
            left_bounds = np.clip(base_l - widen, 0, self.bev_w).astype(np.int32)
            right_bounds = np.clip(base_r + widen, 0, self.bev_w).astype(np.int32)
            cols = np.arange(self.bev_w)[None, :]
            keep = (cols >= left_bounds[:, None]) & (cols < right_bounds[:, None])
            bev = bev * keep.astype(np.uint8)

        debug = cv2.cvtColor(bev, cv2.COLOR_GRAY2BGR)
        # 코리도 경계 시각화(주황) — 이 밖(사다리꼴 바깥)은 검출 안 함
        if left_bounds is not None:
            lpts = np.stack([left_bounds, np.arange(self.bev_h)], axis=1)
            rpts = np.stack([right_bounds - 1, np.arange(self.bev_h)], axis=1)
            cv2.polylines(debug, [lpts], False, (0, 140, 255), 1)
            cv2.polylines(debug, [rpts], False, (0, 140, 255), 1)

        win_h = self.bev_h // N_WINDOWS
        nz_y, nz_x = bev.nonzero()
        targets = []

        for i in range(N_WINDOWS):
            y_hi = self.bev_h - i * win_h
            y_lo = y_hi - win_h
            y_c = (y_hi + y_lo) // 2
            l_here = r_here = None

            for side, ok, base in (('L', l_ok, lx), ('R', r_ok, rx)):
                if not ok:
                    continue
                x0, x1 = base - WIN_MARGIN, base + WIN_MARGIN
                sel = (nz_y >= y_lo) & (nz_y < y_hi) & (nz_x >= x0) & (nz_x < x1)
                n = int(sel.sum())
                color = (0, 255, 0) if side == 'L' else (0, 200, 255)
                cv2.rectangle(debug, (x0, y_lo), (x1, y_hi), color, 1)
                if n >= MIN_PIX:
                    cx = int(nz_x[sel].mean())
                    if side == 'L':
                        lx, l_here = cx, cx
                    else:
                        rx, r_here = cx, cx
                # 점선(중앙선)은 빈 구간이 있으므로 미검출 시 베이스 유지(관성)

            if l_here is not None and r_here is not None:
                tx = (l_here + r_here) // 2
            elif l_here is not None:
                tx = l_here + LANE_WIDTH_PX // 2
            elif r_here is not None:
                tx = r_here - LANE_WIDTH_PX // 2
            else:
                continue
            tx = int(np.clip(tx, 0, self.bev_w - 1))
            targets.append((tx, y_c))
            cv2.circle(debug, (tx, y_c), 4, (255, 0, 255), -1)

        cv2.line(debug, (self.bev_w // 2, self.bev_h - 1),
                 (self.bev_w // 2, self.bev_h - 15), (255, 255, 0), 1)
        return targets, debug


# ============================ ROS2 래퍼 ============================
def ros_main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    from interfaces_pkg.msg import LaneInfo, TargetPoint

    class LaneDetectorNode(Node):
        def __init__(self):
            super().__init__('lane_detector_node')
            self.declare_parameter('image_topic', '/cam_front/image_raw')
            self.declare_parameter('publish_debug', True)
            topic = self.get_parameter('image_topic').value
            qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.bridge = CvBridge()
            self.det = LaneDetectorCV()
            self.sub = self.create_subscription(Image, topic, self.cb, qos)
            self.pub = self.create_publisher(LaneInfo, 'yolov8_lane_info', 1)
            self.pub_dbg = self.create_publisher(Image, 'lane_debug_image', 1)

        def cb(self, msg: Image):
            try:
                bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                targets, debug = self.det.detect(bgr)
                out = LaneInfo()
                for (x, y) in targets:
                    tp = TargetPoint()
                    tp.target_x, tp.target_y = int(x), int(y)
                    out.target_points.append(tp)
                self.pub.publish(out)
                if self.get_parameter('publish_debug').value:
                    self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(debug, 'bgr8'))
            except Exception as e:   # 리뷰(2차)#5: 깨진 프레임 1장 = 노드 사망 방지
                self.get_logger().error(f'lane cb 예외(계속 진행): {e}')

    rclpy.init()
    node = LaneDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ========================= 오프라인 테스트 =========================
def test_main(img_path, out_path, src_frac=None):
    bgr = cv2.imread(img_path)
    if bgr is None:
        print(f'이미지를 열 수 없음: {img_path}')
        return 1
    det = LaneDetectorCV(src_frac=src_frac)
    targets, debug = det.detect(bgr)
    print(f'target_points ({len(targets)}개, BEV px, 아래→위): {targets}')

    # 시각화: 원본에 src 사다리꼴 + BEV 디버그를 나란히 저장
    h, w = bgr.shape[:2]
    vis = bgr.copy()
    pts = np.int32([[fx * w, fy * h] for fx, fy in det.src_frac])
    cv2.polylines(vis, [pts], True, (0, 0, 255), 2)
    vis = cv2.resize(vis, (int(w * BEV_H / h), BEV_H))
    canvas = np.hstack([vis, debug])
    cv2.imwrite(out_path, canvas)
    print(f'저장: {out_path}  (좌: 원본+src영역, 우: BEV+윈도우+타겟점)')
    return 0


if __name__ == '__main__':
    if '--test' in sys.argv:
        i = sys.argv.index('--test')
        img = sys.argv[i + 1]
        out = 'lane_test_out.jpg'
        if '--out' in sys.argv:
            out = sys.argv[sys.argv.index('--out') + 1]
        src = None
        if '--src' in sys.argv:  # fx1,fy1,...,fx4,fy4 (좌하,좌상,우상,우하)
            vals = [float(v) for v in sys.argv[sys.argv.index('--src') + 1].split(',')]
            src = [(vals[i], vals[i + 1]) for i in range(0, 8, 2)]
        sys.exit(test_main(img, out, src))
    ros_main()
