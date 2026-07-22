#!/usr/bin/env python3
"""주행 후 rosbag2 로그에서 조향/속도/차선 타겟점을 CSV로 뽑아 분석용으로 저장.

사용: python3 bag_to_csv.py <bag_dir> [out.csv]
"""
import sys
import csv

from rosidl_runtime_py.utilities import get_message
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message


def main(bag_dir, out_csv='bag_analysis.csv'):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag_dir, storage_id='sqlite3'),
                ConverterOptions('cdr', 'cdr'))

    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = ['/topic_control_signal', '/motion_override',
              '/motion_override_stop', '/yolov8_lane_info', '/traffic_state']
    wanted = [t for t in wanted if t in topic_types]
    if not wanted:
        print('관심 토픽이 이 bag에 없음:', list(topic_types))
        return 1

    rows = []
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic not in wanted:
            continue
        msg = deserialize_message(data, get_message(topic_types[topic]))
        row = {'t_s': t_ns * 1e-9, 'topic': topic}
        if hasattr(msg, 'steering'):
            row.update(steering=msg.steering, left_speed=msg.left_speed,
                       right_speed=msg.right_speed)
        elif hasattr(msg, 'target_points'):
            row['n_targets'] = len(msg.target_points)
        elif hasattr(msg, 'data'):
            row['data'] = msg.data
        rows.append(row)

    if not rows:
        print('레코드 없음 (해당 토픽에 메시지가 안 왔음)')
        return 1

    fields = sorted({k for r in rows for k in r})
    with open(out_csv, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    print(f'{len(rows)}개 레코드 → {out_csv}')
    return 0


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    sys.exit(main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else 'bag_analysis.csv'))
