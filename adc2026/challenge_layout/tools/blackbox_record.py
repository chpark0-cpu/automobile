#!/usr/bin/env python3
"""주행 블랙박스 레코더 — 기존 노드 무수정, 토픽만 구독해 분석용 데이터 일괄 수집.

mission launch와 별도 터미널에서 실행하고 주행이 끝나면 Ctrl-C.
runs/run_<시각>[_라벨]/ 아래에 저장:

  front.mp4  + front_frames.csv   전방 카메라 원본 (프레임별 수신시각)
  debug.mp4  + debug_frames.csv   lane_detector 디버그(BEV+윈도우+타겟점)
  lane.csv                        /yolov8_lane_info 타겟점 전체 (t, n, "x:y|x:y|...")
  control.csv                     /topic_control_signal (t, steer, left, right)
  override.csv                    /motion_override(_stop) 개입 기록
  ultrasonic.csv                  /ultrasonic 6ch [m]
  meta.json                       시작/종료 시각, 수신 카운트

사용:
  source install/setup.bash
  python3 tools/blackbox_record.py [--label 설명라벨]
분석:
  python3 tools/blackbox_analyze.py runs/run_<시각>
"""
import argparse
import csv
import json
import os
import time
from datetime import datetime
from pathlib import Path

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
from interfaces_pkg.msg import LaneInfo, MotionCommand

NOMINAL_FPS = 30.0   # mp4 재생 fps (실수신 시각은 frames.csv가 진실)


class VideoSink:
    """mp4 지연 초기화 라이터 + 프레임별 수신시각 CSV. mp4v 실패 시 XVID/avi 폴백."""

    def __init__(self, dir_path: Path, name: str):
        self.dir = dir_path
        self.name = name
        self.writer = None
        self.count = 0
        self.csv_f = open(dir_path / f'{name}_frames.csv', 'w', newline='')
        self.csv = csv.writer(self.csv_f)
        self.csv.writerow(['frame_idx', 't_wall', 't_stamp'])

    def write(self, bgr, t_wall, t_stamp):
        if self.writer is None:
            h, w = bgr.shape[:2]
            path = str(self.dir / f'{self.name}.mp4')
            self.writer = cv2.VideoWriter(
                path, cv2.VideoWriter_fourcc(*'mp4v'), NOMINAL_FPS, (w, h))
            if not self.writer.isOpened():
                path = str(self.dir / f'{self.name}.avi')
                self.writer = cv2.VideoWriter(
                    path, cv2.VideoWriter_fourcc(*'XVID'), NOMINAL_FPS, (w, h))
        self.writer.write(bgr)
        self.csv.writerow([self.count, f'{t_wall:.4f}', f'{t_stamp:.4f}'])
        self.count += 1
        if self.count % 60 == 0:
            self.csv_f.flush()

    def close(self):
        if self.writer is not None:
            self.writer.release()
        self.csv_f.close()


class BlackboxRecorder(Node):
    def __init__(self, out_dir: Path):
        super().__init__('blackbox_recorder')
        self.out = out_dir
        self.bridge = CvBridge()
        self.t0 = time.time()

        # 구독은 전부 BEST_EFFORT — 어떤 발행자 QoS(RELIABLE 포함)와도 호환
        qi = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        qd = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=10)

        self.front = VideoSink(out_dir, 'front')
        self.debug = VideoSink(out_dir, 'debug')

        self.lane_f = open(out_dir / 'lane.csv', 'w', newline='')
        self.lane_csv = csv.writer(self.lane_f)
        self.lane_csv.writerow(['t_wall', 'n_targets', 'points_x:y'])

        self.ctrl_f = open(out_dir / 'control.csv', 'w', newline='')
        self.ctrl_csv = csv.writer(self.ctrl_f)
        self.ctrl_csv.writerow(['t_wall', 'steering', 'left_speed', 'right_speed'])

        self.ovr_f = open(out_dir / 'override.csv', 'w', newline='')
        self.ovr_csv = csv.writer(self.ovr_f)
        self.ovr_csv.writerow(['t_wall', 'topic', 'steering', 'left_speed', 'right_speed'])

        self.ultra_f = open(out_dir / 'ultrasonic.csv', 'w', newline='')
        self.ultra_csv = csv.writer(self.ultra_f)
        self.ultra_csv.writerow(['t_wall', 'd0', 'd1', 'd2', 'd3', 'd4', 'd5'])

        self.counts = {'front': 0, 'debug': 0, 'lane': 0, 'control': 0,
                       'override': 0, 'ultrasonic': 0}

        self.create_subscription(Image, '/cam_front/image_raw',
                                 lambda m: self._img_cb(m, self.front, 'front'), qi)
        self.create_subscription(Image, '/lane_debug_image',
                                 lambda m: self._img_cb(m, self.debug, 'debug'), qi)
        self.create_subscription(LaneInfo, '/yolov8_lane_info', self._lane_cb, qd)
        self.create_subscription(MotionCommand, '/topic_control_signal',
                                 self._ctrl_cb, qd)
        self.create_subscription(MotionCommand, '/motion_override',
                                 lambda m: self._ovr_cb(m, 'motion_override'), qd)
        self.create_subscription(MotionCommand, '/motion_override_stop',
                                 lambda m: self._ovr_cb(m, 'motion_override_stop'), qd)
        self.create_subscription(Float32MultiArray, '/ultrasonic', self._ultra_cb, qd)

        self.create_timer(5.0, self._status)
        self.get_logger().info(f'블랙박스 녹화 시작 → {out_dir}  (Ctrl-C로 종료)')

    def _img_cb(self, msg, sink, key):
        t_wall = time.time()
        t_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'{key} 프레임 변환 실패(스킵): {e}')
            return
        sink.write(bgr, t_wall, t_stamp)
        self.counts[key] += 1

    def _lane_cb(self, msg):
        pts = '|'.join(f'{p.target_x}:{p.target_y}' for p in msg.target_points)
        self.lane_csv.writerow([f'{time.time():.4f}', len(msg.target_points), pts])
        self.counts['lane'] += 1
        if self.counts['lane'] % 60 == 0:
            self.lane_f.flush()

    def _ctrl_cb(self, msg):
        self.ctrl_csv.writerow([f'{time.time():.4f}', msg.steering,
                                msg.left_speed, msg.right_speed])
        self.counts['control'] += 1
        if self.counts['control'] % 60 == 0:
            self.ctrl_f.flush()

    def _ovr_cb(self, msg, topic):
        self.ovr_csv.writerow([f'{time.time():.4f}', topic, msg.steering,
                               msg.left_speed, msg.right_speed])
        self.counts['override'] += 1
        self.ovr_f.flush()

    def _ultra_cb(self, msg):
        d = list(msg.data) + [float('nan')] * (6 - len(msg.data))
        self.ultra_csv.writerow([f'{time.time():.4f}'] + [f'{v:.3f}' for v in d[:6]])
        self.counts['ultrasonic'] += 1
        if self.counts['ultrasonic'] % 20 == 0:
            self.ultra_f.flush()

    def _status(self):
        el = time.time() - self.t0
        c = self.counts
        self.get_logger().info(
            f'[{el:5.0f}s] front={c["front"]} debug={c["debug"]} lane={c["lane"]} '
            f'ctrl={c["control"]} ovr={c["override"]} ultra={c["ultrasonic"]}')

    def close(self):
        self.front.close()
        self.debug.close()
        for f in (self.lane_f, self.ctrl_f, self.ovr_f, self.ultra_f):
            f.close()
        meta = {'t_start': self.t0, 't_end': time.time(),
                'start_iso': datetime.fromtimestamp(self.t0).isoformat(),
                'counts': self.counts, 'nominal_fps': NOMINAL_FPS}
        (self.out / 'meta.json').write_text(json.dumps(meta, indent=2))
        self.get_logger().info(f'저장 완료: {self.out}  수신={self.counts}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', default='', help='런 디렉터리 이름에 붙일 라벨')
    ap.add_argument('--out-base', default=str(Path(__file__).resolve().parent.parent / 'runs'))
    args = ap.parse_args()

    ts = datetime.now().strftime('%Y%m%d_%H%M%S')
    name = f'run_{ts}' + (f'_{args.label}' if args.label else '')
    out_dir = Path(args.out_base) / name
    os.makedirs(out_dir, exist_ok=True)

    rclpy.init()
    node = BlackboxRecorder(out_dir)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print(f'\n분석: python3 tools/blackbox_analyze.py {out_dir}')


if __name__ == '__main__':
    main()
