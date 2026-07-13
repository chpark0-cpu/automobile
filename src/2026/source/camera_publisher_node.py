#!/usr/bin/env python3
"""
USB 카메라 퍼블리셔 노드 (실제 하드웨어 — cv2.VideoCapture)

  /dev/videoN ──► sensor_msgs/Image (bgr8, 640x480) ──► <topic>

- 전방/후방 공용: 파라미터로 장치·토픽을 바꿔 인스턴스 2개 실행
    전방: ros2 run ... 또는
      python3 camera_publisher_node.py --ros-args -p device:=/dev/video0 \
              -p topic:=/cam_front/image_raw -p frame_id:=cam_front
    후방:
      python3 camera_publisher_node.py --ros-args -p device:=/dev/video1 \
              -p topic:=/cam_rear/image_raw -p frame_id:=cam_rear
- 소비자: lane_detector(/cam_front, BE), traffic_stop_go(/cam_front, BE),
          parking_line(/cam_rear, BE) — 모두 BEST_EFFORT 구독이므로
          RELIABLE 발행이 양쪽(BE/REL 구독) 모두와 호환
- C920e 두 대 동시 사용 시 USB 대역폭 때문에 MJPG 포맷 강제 (usb_cam의
  mjpeg2rgb와 동일한 이유)
- encoding='bgr8' 명시 발행 — 미션 노드들이 imgmsg_to_cv2(msg,'bgr8')로 읽음

오프라인 테스트: python3 camera_publisher_node.py --selftest
"""
import sys

WIDTH, HEIGHT = 640, 480
FPS = 30.0


def open_args(device):
    """장치 파라미터 해석: '0' 같은 숫자 문자열은 int 인덱스로 (cv2 규약)."""
    d = str(device).strip()
    return int(d) if d.isdigit() else d


def ros_main():
    import cv2
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge

    class CameraPublisherNode(Node):
        def __init__(self):
            super().__init__('camera_publisher_node')
            self.declare_parameter('device', '/dev/video0')
            self.declare_parameter('topic', '/cam_front/image_raw')
            self.declare_parameter('frame_id', 'cam_front')
            self.declare_parameter('width', WIDTH)
            self.declare_parameter('height', HEIGHT)
            self.declare_parameter('fps', FPS)
            self.device = open_args(self.get_parameter('device').value)
            topic = self.get_parameter('topic').value
            self.frame_id = self.get_parameter('frame_id').value
            self.w = int(self.get_parameter('width').value)
            self.h = int(self.get_parameter('height').value)
            fps = float(self.get_parameter('fps').value)

            qos = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                             history=QoSHistoryPolicy.KEEP_LAST, depth=1)
            self.pub = self.create_publisher(Image, topic, qos)
            self.bridge = CvBridge()
            self.cap = None
            self._fail = 0
            self._open()
            self.create_timer(1.0 / fps, self.tick)
            self.get_logger().info(f'{self.device} → {topic} '
                                   f'({self.w}x{self.h} @ {fps}fps)')

        def _open(self):
            if self.cap is not None:
                self.cap.release()
            self.cap = cv2.VideoCapture(self.device)
            # 두 대 동시 스트리밍 대비 MJPG (YUYV는 USB 대역폭 초과)
            self.cap.set(cv2.CAP_PROP_FOURCC,
                         cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.w)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.h)
            if not self.cap.isOpened():
                self.get_logger().error(f'카메라 열기 실패: {self.device} '
                                        '— 프레임 읽기 실패 시 재시도')

        def tick(self):
            ret, frame = self.cap.read()
            if not ret:
                self._fail += 1
                if self._fail % 30 == 1:
                    self.get_logger().warn(
                        f'프레임 읽기 실패 x{self._fail} — 장치 재오픈 시도')
                    self._open()
                return
            self._fail = 0
            if frame.shape[1] != self.w or frame.shape[0] != self.h:
                frame = cv2.resize(frame, (self.w, self.h))
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            self.pub.publish(msg)

        def destroy_node(self):
            try:
                if self.cap is not None:
                    self.cap.release()
            except Exception:
                pass
            super().destroy_node()

    rclpy.init()
    node = CameraPublisherNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # Ctrl+C / launch 종료(SIGTERM) 모두 조용히
    finally:
        node.destroy_node()
        if rclpy.ok():   # SIGTERM 등으로 이미 종료됐으면 이중호출 금지
            rclpy.shutdown()


def selftest():
    fails = 0
    checks = [
        ("숫자 문자열 → int 인덱스", open_args('0') == 0),
        ("장치 경로는 문자열 유지", open_args('/dev/video1') == '/dev/video1'),
        ("공백 허용", open_args(' 2 ') == 2),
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
