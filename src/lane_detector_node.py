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
SRC_FRAC = [(0.02, 0.98), (0.35, 0.60), (0.65, 0.60), (0.98, 0.98)]

# 슬라이딩윈도우
N_WINDOWS = 9
WIN_MARGIN = 35          # 윈도우 반폭 [px]
MIN_PIX = 25             # 윈도우 내 최소 픽셀 수
# 리뷰(2차)#7: 히스토그램 베이스 임계 — 이전 300은 255스케일 합(≈흰 1.2px)이라
# 사실상 무필터였음. '흰 픽셀 수'로 의미를 고정 (하단 1/3 = 80행 중 최소 개수)
HIST_PEAK_MIN_PX = 10

# 차선 폭 (BEV 픽셀; 850mm ↔ 캘리브로 환산. 한쪽 차선만 보일 때 오프셋용)
LANE_WIDTH_PX = 150


class LaneDetectorCV:
    """ROS 없이 동작하는 차선검출 코어. detect(bgr) → (target_points, debug_bgr)"""

    def __init__(self, bev_w=BEV_W, bev_h=BEV_H, src_frac=None):
        self.bev_w, self.bev_h = bev_w, bev_h
        self.src_frac = src_frac or SRC_FRAC
        self._M = None
        self._in_shape = None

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

        debug = cv2.cvtColor(bev, cv2.COLOR_GRAY2BGR)

        # 하단 1/3 히스토그램으로 좌/우 베이스 (흰 픽셀 '개수' 단위 — 리뷰(2차)#7)
        hist = (bev[self.bev_h * 2 // 3:, :] > 0).sum(axis=0)
        mid = self.bev_w // 2
        lx = int(np.argmax(hist[:mid]))
        rx = int(np.argmax(hist[mid:])) + mid
        l_ok = hist[lx] >= HIST_PEAK_MIN_PX
        r_ok = hist[rx] >= HIST_PEAK_MIN_PX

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
