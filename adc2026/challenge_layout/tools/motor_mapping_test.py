#!/usr/bin/env python3
"""모터 매핑 검증 — 조향 좌우 → 왼바퀴 전후진 → 오른바퀴 전후진 순서로 구동.

전제: 아두이노에 arduino_pin_test 스케치가 올라가 있어야 함 (주행 스케치 아님!).
      바퀴는 반드시 지면에서 띄운 상태로.

사용: python3 motor_mapping_test.py
      각 단계에서 Enter = 구동(1.2초 후 자동정지) / s = 건너뜀 / q = 종료
"""
import glob


import sys
import time

import serial

STEPS = [
    ('a', '[1/6] 조향 → 우측 끝까지'),
    ('b', '[2/6] 조향 → 좌측 끝까지'),
    ('c', '[3/6] 왼쪽 바퀴 → 전진'),
    ('d', '[4/6] 왼쪽 바퀴 → 후진'),
    ('e', '[5/6] 오른쪽 바퀴 → 전진'),
    ('f', '[6/6] 오른쪽 바퀴 → 후진'),
]


def find_port():
    ports = sorted(glob.glob('/dev/ttyACM*'))
    if not ports:
        print('아두이노 포트(/dev/ttyACM*)가 없음 — USB 연결 확인')
        sys.exit(1)
    return ports[0]


def main():
    port = find_port()
    print(f'포트: {port} — 보드 리셋 대기 중...')
    ser = serial.Serial(port, 115200, timeout=0.3)
    time.sleep(2.5)

    # 올라가 있는 스케치 확인: U라인이 오면 주행 스케치(integrated)임 → 중단
    probe = ser.read(200)
    if b'U ' in probe or probe.startswith(b'U'):
        print('!! 지금 보드에 주행 스케치(arduino_integrated)가 올라가 있음.')
        print('   먼저 arduino_pin_test 를 업로드하세요 (README/실행법 참조).')
        ser.close()
        sys.exit(1)

    print('준비 완료. 각 단계: Enter=구동(1.2초) / s=건너뜀 / q=종료\n')
    for cmd, label in STEPS:
        ans = input(f'{label}  — Enter로 구동: ').strip().lower()
        if ans == 'q':
            break
        if ans == 's':
            print('   건너뜀\n')
            continue
        try:
            ser.write(cmd.encode())
            ser.flush()
            time.sleep(1.6)  # 1.2초 구동 + 자동정지 여유
            print('   구동 완료 (자동정지됨)\n')
        except (serial.SerialException, OSError):
            # 모터 서지로 USB가 리셋되면 포트가 바뀔 수 있음 — 재접속 시도
            print('   !! 포트 끊김 (모터 전류 서지로 USB 리셋 추정) — 재접속 중...')
            try:
                ser.close()
            except Exception:
                pass
            time.sleep(3)
            port = find_port()
            ser = serial.Serial(port, 115200, timeout=0.3)
            time.sleep(2.5)
            print(f'   재접속됨: {port} (보드 리부팅으로 모터는 이미 정지 상태)\n')

    try:
        ser.write(b'0')
        ser.flush()
    except Exception:
        pass
    ser.close()
    print('테스트 종료 — 전체 정지 명령 전송함.')
    print('⚠️ 주행 전 반드시 arduino_integrated 를 재업로드하세요!')


if __name__ == '__main__':
    main()
