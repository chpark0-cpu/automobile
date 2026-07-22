#!/usr/bin/env python3
"""블랙박스 런 분석기 — blackbox_record.py가 남긴 런 디렉터리를 요약한다.

사용: python3 tools/blackbox_analyze.py runs/run_<시각>

출력 (런 디렉터리 안에 저장):
  report.txt      조향 분포/포화율/부호반전율, 차선 소실률, 타겟 편향 요약 (stdout에도 출력)
  timeline.png    시간축: 조향명령 · 타겟 x(최근접/평균) · 타겟 개수(소실 음영)
  events/*.jpg    이상 구간(조향 포화 지속, 차선 소실, 조향 발작)별 전방+디버그 프레임 스냅샷
"""
import csv
import json
import math
import sys
from bisect import bisect_left
from pathlib import Path

import numpy as np
import cv2

BEV_CX = 160            # BEV 중앙 x (차량 중심 기준선)
SAT_MIN_S = 0.5         # 포화 이벤트 최소 지속
LOST_MIN_S = 0.3        # 소실 이벤트 최소 지속
FLIP_WIN_S = 1.0        # 발작 판정 윈도우
FLIP_MIN = 4            # 윈도우 내 부호반전 최소 횟수
MAX_EVENTS = 12


def load_csv(path):
    if not path.exists():
        return []
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def episodes(times, flags, min_dur, merge_gap=0.25):
    """flags가 True인 구간을 (t0, t1)로 병합 추출."""
    eps = []
    start = None
    last_t = None
    for t, f in zip(times, flags):
        if f:
            if start is None:
                start = t
            elif last_t is not None and t - last_t > merge_gap:
                if last_t - start >= min_dur:
                    eps.append((start, last_t))
                start = t
            last_t = t
        else:
            if start is not None and last_t is not None:
                if last_t - start >= min_dur:
                    eps.append((start, last_t))
                start = last_t = None
    if start is not None and last_t is not None and last_t - start >= min_dur:
        eps.append((start, last_t))
    return eps


class FrameStore:
    """frames.csv의 수신시각으로 mp4에서 특정 시각의 프레임을 꺼낸다."""

    def __init__(self, run: Path, name: str):
        self.times = []
        rows = load_csv(run / f'{name}_frames.csv')
        self.times = [float(r['t_wall']) for r in rows]
        self.cap = None
        for ext in ('.mp4', '.avi'):
            p = run / f'{name}{ext}'
            if p.exists():
                self.cap = cv2.VideoCapture(str(p))
                break

    def at(self, t):
        if self.cap is None or not self.times:
            return None
        i = min(max(bisect_left(self.times, t), 0), len(self.times) - 1)
        self.cap.set(cv2.CAP_PROP_POS_FRAMES, i)
        ok, frame = self.cap.read()
        return frame if ok else None


def main(run_dir):
    run = Path(run_dir)
    if not run.exists():
        print(f'런 디렉터리 없음: {run}')
        return 1
    rep = []

    def log(s=''):
        rep.append(s)
        print(s)

    meta = {}
    if (run / 'meta.json').exists():
        meta = json.loads((run / 'meta.json').read_text())
    ctrl = load_csv(run / 'control.csv')
    lane = load_csv(run / 'lane.csv')
    ultra = load_csv(run / 'ultrasonic.csv')

    log(f'===== 블랙박스 분석: {run.name} =====')
    if meta:
        dur = meta['t_end'] - meta['t_start']
        log(f'녹화 {meta.get("start_iso","?")} / {dur:.1f}s, 수신 {meta.get("counts")}')

    # ---------------- 조향 ----------------
    sat_eps, flip_eps = [], []
    ct, cs = [], []
    if ctrl:
        ct = [float(r['t_wall']) for r in ctrl]
        cs = [int(r['steering']) for r in ctrl]
        spd = [int(r['left_speed']) for r in ctrl]
        n = len(cs)
        dur = ct[-1] - ct[0] if n > 1 else 0
        sat = sum(1 for s in cs if abs(s) == 7)
        right = sum(1 for s in cs if s < 0)
        left = sum(1 for s in cs if s > 0)
        flips = [i for i in range(1, n)
                 if cs[i] * cs[i - 1] < 0]
        log('\n--- 조향 (/topic_control_signal) ---')
        log(f'발행 {n}회 / {dur:.1f}s ({n/dur:.1f}Hz)' if dur else f'발행 {n}회')
        log(f'포화(|7|): {sat} ({100*sat/n:.0f}%)   우(-): {right} ({100*right/n:.0f}%)'
            f'   좌(+): {left} ({100*left/n:.0f}%)   중립0: {n-right-left}')
        hist = {}
        for s in cs:
            hist[s] = hist.get(s, 0) + 1
        log('분포: ' + '  '.join(f'{k}:{v}' for k, v in sorted(hist.items())))
        log(f'부호반전 {len(flips)}회 ({len(flips)/dur:.1f}/s)' if dur else '')
        log(f'속도: min {min(spd)} / max {max(spd)} / 평균 {sum(spd)/n:.0f}')
        if dur:
            sat_eps = episodes(ct, [abs(s) == 7 for s in cs], SAT_MIN_S)
            # 발작: 슬라이딩 윈도우 내 부호반전 밀집
            ft = [ct[i] for i in flips]
            storm_flags = []
            for t in ct:
                lo = bisect_left(ft, t - FLIP_WIN_S)
                hi = bisect_left(ft, t)
                storm_flags.append(hi - lo >= FLIP_MIN)
            flip_eps = episodes(ct, storm_flags, 0.0)
    else:
        log('\ncontrol.csv 없음/비어있음')

    # ---------------- 차선 ----------------
    lost_eps = []
    lt, ln, near_x, mean_x = [], [], [], []
    if lane:
        for r in lane:
            lt.append(float(r['t_wall']))
            k = int(r['n_targets'])
            ln.append(k)
            xs, ys = [], []
            if r['points_x:y']:
                for p in r['points_x:y'].split('|'):
                    x, y = p.split(':')
                    xs.append(int(x)); ys.append(int(y))
            if xs:
                near_x.append(xs[int(np.argmax(ys))])   # 최하단=최근접 점
                mean_x.append(sum(xs) / len(xs))
            else:
                near_x.append(math.nan)
                mean_x.append(math.nan)
        n = len(ln)
        dur = lt[-1] - lt[0] if n > 1 else 0
        lost = sum(1 for k in ln if k < 2)   # pure_pursuit 소실 판정과 동일
        v = [x for x in mean_x if not math.isnan(x)]
        log('\n--- 차선 (/yolov8_lane_info) ---')
        log(f'프레임 {n} / {dur:.1f}s ({n/dur:.1f}Hz)' if dur else f'프레임 {n}')
        log(f'소실(n<2): {lost} ({100*lost/n:.0f}%)')
        if v:
            log(f'타겟 평균 x: {np.mean(v):.0f} (BEV중앙 {BEV_CX} 대비 '
                f'{np.mean(v)-BEV_CX:+.0f}px → {"우측" if np.mean(v)>BEV_CX else "좌측"} 편향)')
            nv = [x for x in near_x if not math.isnan(x)]
            log(f'최근접점 x: 평균 {np.mean(nv):.0f} / 중앙값 {np.median(nv):.0f}')
        if dur:
            lost_eps = episodes(lt, [k < 2 for k in ln], LOST_MIN_S)
    else:
        log('\nlane.csv 없음/비어있음')

    # ---------------- 초음파 ----------------
    if ultra:
        arr = np.array([[float(r[f'd{i}']) for i in range(6)] for r in ultra])
        with np.errstate(all='ignore'):
            mins = np.nanmin(np.where(arr < 0, np.nan, arr), axis=0)
        log('\n--- 초음파 (유효 최솟값 [m]) ---')
        log('  ' + '  '.join(f'ch{i}:{mins[i]:.2f}' if not math.isnan(mins[i])
                             else f'ch{i}:-' for i in range(6)))

    # ---------------- 이벤트 목록 ----------------
    events = ([('SAT', t0, t1) for t0, t1 in sat_eps]
              + [('LOST', t0, t1) for t0, t1 in lost_eps]
              + [('FLIP', t0, t1) for t0, t1 in flip_eps])
    events.sort(key=lambda e: e[1])
    log('\n--- 이벤트 (SAT=포화지속, LOST=차선소실, FLIP=조향발작) ---')
    t_base = meta.get('t_start', (ct or lt or [0])[0])
    if not events:
        log('  없음')
    for kind, t0, t1 in events[:MAX_EVENTS]:
        log(f'  [{kind:4s}] +{t0-t_base:6.1f}s ~ +{t1-t_base:6.1f}s ({t1-t0:.1f}s)')

    # ---------------- 스냅샷 ----------------
    front = FrameStore(run, 'front')
    debug = FrameStore(run, 'debug')
    ev_dir = run / 'events'
    ev_dir.mkdir(exist_ok=True)
    saved = 0
    for i, (kind, t0, t1) in enumerate(events[:MAX_EVENTS]):
        tm = (t0 + t1) / 2
        fr = front.at(tm)
        db = debug.at(tm)
        if fr is None and db is None:
            continue
        parts = []
        if fr is not None:
            parts.append(fr)
        if db is not None:
            h = parts[0].shape[0] if parts else db.shape[0]
            db = cv2.resize(db, (int(db.shape[1] * h / db.shape[0]), h))
            parts.append(db)
        canvas = np.hstack(parts)
        # 해당 시각의 조향/타겟수 주석
        s_now = cs[min(bisect_left(ct, tm), len(cs) - 1)] if cs else '?'
        n_now = ln[min(bisect_left(lt, tm), len(ln) - 1)] if ln else '?'
        cv2.putText(canvas, f'{kind} +{tm-t_base:.1f}s steer={s_now} n={n_now}',
                    (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        out = ev_dir / f'ev{i:02d}_{kind}_{tm-t_base:.1f}s.jpg'
        cv2.imwrite(str(out), canvas)
        saved += 1
    log(f'\n이벤트 스냅샷 {saved}장 → {ev_dir}')

    # ---------------- 타임라인 플롯 ----------------
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(3, 1, sharex=True, figsize=(14, 9))
        if ct:
            rel = [t - t_base for t in ct]
            axes[0].step(rel, cs, where='post', lw=0.8)
            axes[0].set_ylabel('steer cmd')
            axes[0].set_ylim(-8, 8)
            axes[0].axhline(0, color='gray', lw=0.5)
            for t0, t1 in sat_eps:
                axes[0].axvspan(t0 - t_base, t1 - t_base, color='red', alpha=0.15)
        if lt:
            rel = [t - t_base for t in lt]
            axes[1].plot(rel, near_x, '.', ms=2, label='nearest x')
            axes[1].plot(rel, mean_x, '-', lw=0.7, alpha=0.7, label='mean x')
            axes[1].axhline(BEV_CX, color='gray', lw=0.8, ls='--', label='BEV center')
            axes[1].set_ylabel('target x [px]')
            axes[1].legend(loc='upper right', fontsize=8)
            axes[2].plot(rel, ln, lw=0.8)
            axes[2].axhline(2, color='red', lw=0.6, ls='--')
            axes[2].set_ylabel('n targets')
            for t0, t1 in lost_eps:
                axes[2].axvspan(t0 - t_base, t1 - t_base, color='orange', alpha=0.25)
        axes[2].set_xlabel('t [s]')
        fig.suptitle(run.name)
        fig.tight_layout()
        fig.savefig(run / 'timeline.png', dpi=110)
        log(f'타임라인 → {run / "timeline.png"}')
    except Exception as e:
        log(f'타임라인 플롯 실패(무시 가능): {e}')

    (run / 'report.txt').write_text('\n'.join(rep) + '\n')
    print(f'\n리포트 저장: {run / "report.txt"}')
    return 0


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    sys.exit(main(sys.argv[1]))
