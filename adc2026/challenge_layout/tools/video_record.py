#!/usr/bin/env python3
"""영상 전용 레코더 — 카메라 토픽만 구독해 mp4로 저장.

blackbox_record.py에서 CSV/meta 수집을 전부 걷어내고 영상만 남긴 버전.
mission launch와 별도 터미널에서 실행하고 주행이 끝나면 Ctrl-C.

runs/vid_<시각>[_라벨]/ 아래에 저장:
  front.mp4   전방 카메라 원본 (/cam_front/image_raw)
  debug.mp4   lane_detector 디버그 (/lane_debug_image)

사용 (challenge_layout/ 에서):
  source ros2_ws/install/setup.bash
  python3 tools/video_record.py                 # 두 토픽 다 녹화
  python3 tools/video_record.py --front-only    # 전방 카메라만
  python3 tools/video_record.py --label 야간주행
"""
import argparse
import os
import time
from datetime import datetime
from pathlib import Path

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

NOMINAL_FPS = 30.0   # mp4 헤더에 기록할 재생 fps


class VideoSink:
    """mp4 지연 초기화 라이터. mp4v 실패 시 XVID/avi 폴백."""

    def __init__(self, dir_path: Path, name: str):
        self.dir = dir_path
        self.name = name
        self.writer = None
        self.path = None
        self.count = 0
        self.t_first = None
        self.t_last = None

    def write(self, bgr):
        if self.writer is None:
            h, w = bgr.shape[:2]
            path = str(self.dir / f'{self.name}.mp4')
            self.writer = cv2.VideoWriter(
                path, cv2.VideoWriter_fourcc(*'mp4v'), NOMINAL_FPS, (w, h))
            if not self.writer.isOpened():
                path = str(self.dir / f'{self.name}.avi')
                self.writer = cv2.VideoWriter(
                    path, cv2.VideoWriter_fourcc(*'XVID'), NOMINAL_FPS, (w, h))
            self.path = path
            self.t_first = time.time()
        self.writer.write(bgr)
        self.t_last = time.time()
        self.count += 1

    @property
    def actual_fps(self):
        """실제 수신 fps. NOMINAL_FPS와 크게 다르면 재생 속도가 어긋난다."""
        if self.count < 2 or self.t_last <= self.t_first:
            return None
        return (self.count - 1) / (self.t_last - self.t_first)

    def close(self):
        if self.writer is not None:
            self.writer.release()


class VideoRecorder(Node):
    def __init__(self, out_dir: Path, front_only: bool):
        super().__init__('video_recorder')
        self.out = out_dir
        self.bridge = CvBridge()
        self.t0 = time.time()

        # 구독은 BEST_EFFORT — 어떤 발행자 QoS(RELIABLE 포함)와도 호환
        qi = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=1)

        self.sinks = {'front': VideoSink(out_dir, 'front')}
        self.create_subscription(Image, '/cam_front/image_raw',
                                 lambda m: self._img_cb(m, 'front'), qi)
        if not front_only:
            self.sinks['debug'] = VideoSink(out_dir, 'debug')
            self.create_subscription(Image, '/lane_debug_image',
                                     lambda m: self._img_cb(m, 'debug'), qi)

        self.create_timer(5.0, self._status)
        self.get_logger().info(f'영상 녹화 시작 → {out_dir}  (Ctrl-C로 종료)')

    def _img_cb(self, msg, key):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'{key} 프레임 변환 실패(스킵): {e}')
            return
        self.sinks[key].write(bgr)

    def _status(self):
        el = time.time() - self.t0
        parts = ' '.join(f'{k}={s.count}' for k, s in self.sinks.items())
        self.get_logger().info(f'[{el:5.0f}s] {parts}')

    def close(self):
        for key, sink in self.sinks.items():
            sink.close()
            if sink.count == 0:
                self.get_logger().warn(f'{key}: 수신 프레임 0 — 토픽 발행 확인 필요')
                continue
            fps = sink.actual_fps
            fps_txt = f', 실측 {fps:.1f}fps' if fps else ''
            self.get_logger().info(f'{key}: {sink.count}프레임{fps_txt} → {sink.path}')
            if fps and abs(fps - NOMINAL_FPS) > 3.0:
                self.get_logger().warn(
                    f'{key}: 실측 fps가 mp4 헤더값({NOMINAL_FPS:.0f})과 달라 '
                    f'재생 속도가 어긋납니다. 보정: '
                    f'ffmpeg -r {fps:.2f} -i {sink.path} -c copy fixed_{sink.name}.mp4')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', default='', help='런 디렉터리 이름에 붙일 라벨')
    ap.add_argument('--front-only', action='store_true',
                    help='전방 카메라만 녹화 (디버그 영상 제외)')
    ap.add_argument('--out-base', default=str(Path(__file__).resolve().parent.parent / 'runs'))
    args = ap.parse_args()

    ts = datetime.now().strftime('%Y%m%d_%H%M%S')
    name = f'vid_{ts}' + (f'_{args.label}' if args.label else '')
    out_dir = Path(args.out_base) / name
    os.makedirs(out_dir, exist_ok=True)

    rclpy.init()
    node = VideoRecorder(out_dir, args.front_only)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print(f'\n저장 위치: {out_dir}')


if __name__ == '__main__':
    main()
