#!/usr/bin/env python3
"""
조향 POT 캘리브레이션 도구 — 좌/우 끝 ADC 실측 → adc_left / adc_right 산출

아두이노가 "P <adc>\n"(0~1023)을 보내는 포트에 붙어 대화식으로 진행한다.
좌(LEFT) 끝·우(RIGHT) 끝에서 각각 여러 샘플을 모아 중앙값을 취하고,
steering_pot_publisher_node.py에 넣을 파라미터와 실행 명령을 출력한다.

  좌끝 ADC → adc_left  (+20°, angle_left_deg)
  우끝 ADC → adc_right (-20°, angle_right_deg)
  ※ 부호 규약: 펌웨어에서 +step = 좌(steerLeft). 좌우가 반대로 나오면 두 값을 바꾼다.

⚠ 실행 전 같은 포트를 쓰는 노드(steering_pot_publisher_node 등)를 반드시 종료할 것.
  한 시리얼 포트를 두 프로세스가 열면 바이트를 서로 뺏어가 캘리가 깨진다.

실행:
  python3 calibrate_steering_pot.py --auto           # 자동: 펌웨어가 조향모터를 좌/우 하드스톱까지 구동
  python3 calibrate_steering_pot.py                  # 수동: 사람이 손으로 좌/우 끝까지 돌리고 Enter
  python3 calibrate_steering_pot.py --auto /dev/ttyACM1
오프라인 로직 점검: python3 calibrate_steering_pot.py --selftest  (하드웨어 불필요)

--auto는 펌웨어의 "CAL" 명령을 보냄 → 아두이노가 조향모터를 좌→우 하드스톱까지
구동하며(구동바퀴는 0으로 정지) 끝값을 측정, "CL <adc>"/"CR <adc>"로 회신한다.
※ 자동 실행 전 앞바퀴가 좌우로 움직일 공간을 확보할 것(모터가 하드스톱까지 구동됨).
"""
import sys
import time

BAUD = 115200
DEFAULT_PORT = '/dev/ttyACM0'
SAMPLES = 40          # 각 끝에서 모을 P 샘플 수 (20Hz면 ≈2초)
COLLECT_TIMEOUT_S = 8.0   # 한 끝에서 SAMPLES 못 채워도 이 시간이면 종료
MIN_SPAN = 100        # 좌우 ADC 차가 이보다 작으면 경고(피드백으로 쓰기 부족)


def parse_pot_line(line):
    """'P <adc>' → int(0~1023) | None. (노드와 동일 규약)"""
    parts = line.strip().split()
    if len(parts) != 2 or parts[0] != 'P':
        return None
    try:
        adc = int(parts[1])
    except ValueError:
        return None
    return adc if 0 <= adc <= 1023 else None


def median_int(vals):
    s = sorted(vals)
    n = len(s)
    mid = n // 2
    if n % 2:
        return s[mid]
    return (s[mid - 1] + s[mid]) // 2


def collect(ser, n, timeout_s=COLLECT_TIMEOUT_S):
    """P 라인을 최대 n개(또는 timeout까지) 모아 리스트로 반환."""
    vals = []
    ser.reset_input_buffer()
    t_end = time.time() + timeout_s
    while len(vals) < n and time.time() < t_end:
        adc = parse_pot_line(ser.readline().decode(errors='ignore'))
        if adc is not None:
            vals.append(adc)
    return vals


def summarize(vals):
    """(중앙값, 최소, 최대) — 튐값에 강하도록 중앙값 사용."""
    return median_int(vals), min(vals), max(vals)


def parse_cal_line(line):
    """'CL <adc>' / 'CR <adc>' → ('CL'|'CR', adc) | None. (자동 캘리 회신)"""
    parts = line.strip().split()
    if len(parts) != 2 or parts[0] not in ('CL', 'CR'):
        return None
    try:
        adc = int(parts[1])
    except ValueError:
        return None
    if not 0 <= adc <= 1023:
        return None
    return parts[0], adc


def run_auto(port):
    """펌웨어 CAL 명령으로 좌/우 하드스톱 ADC 자동 측정."""
    import serial
    try:
        ser = serial.Serial(port, BAUD, timeout=0.3)
    except serial.SerialException as e:
        print(f'포트 열기 실패({port}): {e}')
        print('→ 포트 이름 확인(ls /dev/ttyACM*) / 같은 포트 쓰는 노드 종료 여부 확인')
        return 1

    print(f'포트 {port} @ {BAUD} 연결. P 라인 대기 중...')
    if not collect(ser, 5, timeout_s=4.0):
        print('P 라인이 안 들어옵니다. 펌웨어(P 송신)·포트·배선 확인.')
        ser.close()
        return 1
    print('P 라인 수신 확인 ✓')
    print('CAL 전송 → 조향모터가 좌→우 하드스톱까지 자동 구동됩니다(구동바퀴 정지).')

    ser.reset_input_buffer()
    ser.write(b'CAL\n')
    adc_left = adc_right = None
    t_end = time.time() + 15.0   # CAL 블로킹 ~4s + 여유
    while time.time() < t_end and (adc_left is None or adc_right is None):
        parsed = parse_cal_line(ser.readline().decode(errors='ignore'))
        if parsed is None:
            continue
        tag, adc = parsed
        if tag == 'CL':
            adc_left = adc
        else:
            adc_right = adc
    ser.close()

    if adc_left is None or adc_right is None:
        print(f'CAL 응답 미수신 (CL={adc_left}, CR={adc_right}).')
        print('→ 펌웨어 CAL 지원/업로드 여부, 조향모터 구동 여부 확인.')
        return 1
    print(f'  좌 하드스톱 CL={adc_left} / 우 하드스톱 CR={adc_right}')
    print_result(port, adc_left, adc_right)
    return 0


def run_calibration(port):
    import serial
    try:
        ser = serial.Serial(port, BAUD, timeout=0.3)
    except serial.SerialException as e:
        print(f'포트 열기 실패({port}): {e}')
        print('→ 포트 이름 확인(ls /dev/ttyACM*) / 같은 포트 쓰는 노드 종료 여부 확인')
        return 1

    print(f'포트 {port} @ {BAUD} 연결. P 라인 대기 중...')
    if not collect(ser, 5, timeout_s=4.0):
        print('P 라인이 안 들어옵니다. 펌웨어(P 송신)·포트·배선 확인.')
        ser.close()
        return 1
    print('P 라인 수신 확인 ✓')

    input('\n[1/2] 조향(POT)을 *좌(LEFT) 끝*까지 돌린 뒤, 유지한 채로 Enter...')
    left = collect(ser, SAMPLES)
    if not left:
        print('좌끝 샘플 수집 실패 — P 라인 두절.')
        ser.close()
        return 1
    l_med, l_lo, l_hi = summarize(left)
    print(f'  좌끝 ADC 중앙값 {l_med} (관측범위 {l_lo}~{l_hi}, n={len(left)})')

    input('\n[2/2] 이제 *우(RIGHT) 끝*까지 돌린 뒤, 유지한 채로 Enter...')
    right = collect(ser, SAMPLES)
    if not right:
        print('우끝 샘플 수집 실패 — P 라인 두절.')
        ser.close()
        return 1
    r_med, r_lo, r_hi = summarize(right)
    print(f'  우끝 ADC 중앙값 {r_med} (관측범위 {r_lo}~{r_hi}, n={len(right)})')
    ser.close()

    print_result(port, l_med, r_med)
    return 0


def print_result(port, adc_left, adc_right):
    span = abs(adc_left - adc_right)
    bar = '=' * 48
    print('\n' + bar)
    print(f'  adc_left  (+20°, 좌끝) = {adc_left}')
    print(f'  adc_right (-20°, 우끝) = {adc_right}')
    print(f'  span = {span} ADC counts')
    print(bar)

    if adc_left == adc_right:
        print('⚠ 좌우 값이 같습니다 — POT이 안 움직이거나 배선(와이퍼/기준전압) 문제.')
    elif span < MIN_SPAN:
        print(f'⚠ span이 {span}로 너무 작습니다(<{MIN_SPAN} 권장).')
        print('  POT 축 결합(조향 회전이 POT에 제대로 전달되는지)·기준전압(5V/GND) 점검 필요.')
        print('  이대로면 각도 해상도가 부족해 폐루프 피드백으로 쓰기 어렵습니다.')
    else:
        print('span 양호 ✓')

    print('\n▶ 이 값으로 노드 실행:')
    print('  python3 steering_pot_publisher_node.py --ros-args \\')
    print(f'    -p port:={port} '
          f'-p adc_left:={adc_left} -p adc_right:={adc_right}')
    print('\n(좌/우가 반대로 나오면 adc_left ↔ adc_right 두 값을 바꿔 넣으세요.)')


def selftest():
    fails = 0
    checks = [
        ('P라인 파싱', parse_pot_line('P 407') == 407),
        ('범위 밖 거부', parse_pot_line('P 2000') is None),
        ('U라인 무시', parse_pot_line('U 1 2 3 4 5 6') is None),
        ('CL라인 파싱', parse_cal_line('CL 455') == ('CL', 455)),
        ('CR라인 파싱', parse_cal_line('CR 350') == ('CR', 350)),
        ('CAL 잡라인 거부', parse_cal_line('CX 1') is None
         and parse_cal_line('CL x') is None),
        ('중앙값(홀수)', median_int([10, 30, 20]) == 20),
        ('중앙값(짝수)', median_int([10, 20, 30, 40]) == 25),
        ('summarize', summarize([5, 9, 7]) == (7, 5, 9)),
    ]
    for name, ok in checks:
        fails += not ok
        print(f'[{"OK" if ok else "FAIL"}] {name}')
    print(f'\n결과: {len(checks) - fails}/{len(checks)} 통과')
    print('\n--- 결과 출력 예시(span 작을 때 경고) ---')
    print_result('/dev/ttyACM0', 41, 22)
    return 1 if fails else 0


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        sys.exit(selftest())
    port = next((a for a in sys.argv[1:] if not a.startswith('-')),
                DEFAULT_PORT)
    auto = '--auto' in sys.argv
    try:
        sys.exit(run_auto(port) if auto else run_calibration(port))
    except KeyboardInterrupt:
        print('\n중단됨.')
        sys.exit(130)
