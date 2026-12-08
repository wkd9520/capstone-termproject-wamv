#!/usr/bin/env python3
"""vlm_eval.py — 가산 F2 비교표: 같은 화면을 OpenCV 판정과 VLM 에 넣어 정답 (vlm_capture.py 기하) 과 대조 (WSL).

  python3 tools/ai/vlm_eval.py DATASET [--backends opencv,ollama:qwen2.5vl:7b] [--out results/vlm_eval]
  표식 (dock · neg 의 표식) : 정답 표식마다 같은 색 + 모양이 방위 ±TOL 안에 나왔나 → 찾음 · 색 · 모양 · 방위 차이 · 거짓 양성
  부표 (search · neg)       : 가장 큰 덩어리의 색 (search_color 규칙) — 정답 = 화각 안 가장 가까운 부표 색 (없으면 '없음')
  → OUT/<backend>.jsonl (화면마다 원 출력) · OUT/summary.md
"""
import argparse
import base64
import json
import math
import os
import re
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, 'ros', 'tp_perception'))
from placard_judge import find_placards, make_parser  # noqa: E402
import search_color as sc  # noqa: E402

TOL = 4.0                      # 방위 허용 [deg]
OLLAMA = 'http://127.0.0.1:11434'
HFOV = 80.0
PL_PROMPT = ('사진은 무인수상정 전방 카메라다. 도크 뒤쪽 흰 표지판에 그려진 색 도형을 모두 찾아라. '
             '색은 빨강·초록·파랑·노랑·주황 중 하나, 모양은 삼각형·원형·네모 중 하나다. '
             '부표(물 위 공)·벽·하늘은 빼라. 각 도형의 bbox_2d 는 [x1, y1, x2, y2] 픽셀 좌표.')
BY_PROMPT = ('사진은 무인수상정 전방 카메라다. 물 위에 뜬 부표(공 또는 원통)를 모두 찾아라. '
             '색은 빨강·초록·노랑·주황 중 하나. 표지판 도형·벽·하늘은 빼라. bbox_2d 는 [x1, y1, x2, y2] 픽셀 좌표.')
def schema(need_shape):
    req = ['color', 'shape', 'bbox_2d'] if need_shape else ['color', 'bbox_2d']
    return {'type': 'object', 'properties': {'items': {'type': 'array', 'items': {
        'type': 'object', 'properties': {'color': {'type': 'string'}, 'shape': {'type': 'string'},
                                         'bbox_2d': {'type': 'array', 'items': {'type': 'number'}}},
        'required': req}}}, 'required': ['items']}


VW, VH = 1288, 728             # 모델에 보내는 크기 — 28 의 배수 (Qwen2.5-VL 이 다시 키우지 않게). bbox 는 이 화면 기준
SIZES = {'big': (1288, 728), 'small': (644, 364)}   # --size small: 원본 (640 × 360) 에 가까움, 토큰 1/4 → 빠름


def bearing(u, w):
    fx = (w / 2) / math.tan(math.radians(HFOV / 2))
    return math.degrees(math.atan2(u - w / 2, fx))


#  ── OpenCV (지금 노드와 같은 함수 · 같은 기본값)
PA = make_parser(need_target=False).parse_args([])


def cv_placards(bgr):
    w = bgr.shape[1]
    return [dict(color=b['색'], shape=b['모양'], bearing=bearing(b['u'], w)) for b in find_placards(bgr, PA)]


def cv_buoy(bgr):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    found = {}
    for code, (name, ranges) in sc.COLORS.items():
        b = sc.largest_blob(hsv, ranges, 150.0)
        if b is not None:
            found[code] = (b, name)
    if not found:
        return dict(color='없음', bearing=None, area=0)
    code = max(found, key=lambda k: found[k][0][0])
    (a, u, _), name = found[code]
    return dict(color=norm_color(name), bearing=bearing(u, bgr.shape[1]), area=a)   # search_color 는 영어 이름 (red …) — 2026-12-07 고침


#  ── VLM (Ollama)
def vlm_items(bgr, model, prompt, need_shape=False):
    import requests
    ok, png = cv2.imencode('.png', cv2.resize(bgr, (VW, VH), interpolation=cv2.INTER_CUBIC))
    r = requests.post(OLLAMA + '/api/chat', timeout=120, json={
        'model': model, 'stream': False, 'format': schema(need_shape), 'keep_alive': '10m',
        'options': {'temperature': 0, 'seed': 0, 'num_predict': 600},
        'messages': [{'role': 'user', 'content': prompt, 'images': [base64.b64encode(png.tobytes()).decode()]}]})
    r.raise_for_status()
    raw = r.json()['message']['content']
    try:
        return json.loads(raw).get('items', []), raw
    except json.JSONDecodeError:             # 반복 · 잘림 — 판정 실패로 셈 (빈 목록)
        return [], raw


def norm_color(c):
    c = (c or '').strip()
    for k, ws in {'빨강': ('빨', 'red'), '초록': ('초', '녹', 'green'), '파랑': ('파', 'blue'),
                  '노랑': ('노', 'yellow'), '주황': ('주황', 'orange')}.items():
        if any(x in c.lower() for x in ws):
            return k
    return c


def norm_shape(s):
    s = (s or '').strip().lower()
    if any(x in s for x in ('삼각', '세모', 'tri')):
        return '삼각형'
    if any(x in s for x in ('원', '동그라미', 'circ')):
        return '원형'
    if any(x in s for x in ('네모', '사각', 'squ', 'rect')):
        return '네모'
    return s


def vlm_placards(bgr, model):
    items, raw = vlm_items(bgr, model, PL_PROMPT, need_shape=True)
    out = []
    for it in items:
        bb = it.get('bbox_2d') or []
        if len(bb) == 4 and 0 <= bb[0] <= VW and 0 <= bb[2] <= VW:
            out.append(dict(color=norm_color(it.get('color')), shape=norm_shape(it.get('shape')),
                            bearing=bearing((bb[0] + bb[2]) / 2, VW)))
    return out, raw


def vlm_buoy(bgr, model):
    items, raw = vlm_items(bgr, model, BY_PROMPT)
    w = VW
    best = None
    for it in items:
        bb = it.get('bbox_2d') or []
        if len(bb) == 4:
            a = abs((bb[2] - bb[0]) * (bb[3] - bb[1]))
            if best is None or a > best[0]:
                best = (a, norm_color(it.get('color')), bearing((bb[0] + bb[2]) / 2, w))
    if best is None:
        return dict(color='없음', bearing=None, area=0), raw
    return dict(color=best[1], bearing=best[2], area=best[0]), raw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('data')
    ap.add_argument('--backends', default='opencv')
    ap.add_argument('--out', default='results/vlm_eval')
    ap.add_argument('--size', default='big', choices=sorted(SIZES))
    ap.add_argument('--tag', default='')
    a = ap.parse_args()
    global VW, VH
    VW, VH = SIZES[a.size]
    os.makedirs(a.out, exist_ok=True)
    recs = [json.loads(l) for l in open(os.path.join(a.data, 'meta.jsonl'), encoding='utf-8')]
    lines = ['| 백엔드 | 표식 찾음 | 색 맞음 | 모양 맞음 | 방위 차이 평균 | 거짓 양성 | 부표 색 맞음 | 한 장 시간 |',
             '|---|---|---|---|---|---|---|---|']
    for be in a.backends.split(','):
        nm = be.replace(':', '_') + ('' if be == 'opencv' else f'_{a.size}') + a.tag
        log = open(os.path.join(a.out, nm + '.jsonl'), 'w', encoding='utf-8')
        n_gt = hit = col_ok = shp_ok = fp = 0
        berr, secs = [], []
        by_n = by_ok = 0
        for r in recs:
            bgr = cv2.imread(os.path.join(a.data, 'img', r['file']))
            gt_pl = [o for o in r['objects'] if o['kind'] == 'placard']
            gt_by = sorted([o for o in r['objects'] if o['kind'] == 'buoy'], key=lambda o: o['dist'])
            row = dict(file=r['file'], cat=r['cat'])
            t0 = time.time()
            if r['cat'] in ('dock', 'neg'):
                pr, raw = (cv_placards(bgr), None) if be == 'opencv' else vlm_placards(bgr, be.split(':', 1)[1])
                row['placards'] = pr; row['raw_pl'] = raw
                used = set()
                for g in gt_pl:
                    n_gt += 1
                    near = [(abs(p['bearing'] - g['bearing']), i) for i, p in enumerate(pr) if i not in used
                            and abs(p['bearing'] - g['bearing']) <= TOL]
                    if near:
                        _, i = min(near); used.add(i); p = pr[i]
                        col_ok += p['color'] == g['color']; shp_ok += p['shape'] == g['shape']
                        if p['color'] == g['color'] and p['shape'] == g['shape']:
                            hit += 1; berr.append(abs(p['bearing'] - g['bearing']))
                fp += len([i for i in range(len(pr)) if i not in used])
            if r['cat'] in ('search', 'neg'):
                pb, raw = (cv_buoy(bgr), None) if be == 'opencv' else vlm_buoy(bgr, be.split(':', 1)[1])
                want = gt_by[0]['color'] if gt_by else '없음'
                row['buoy'] = pb; row['raw_by'] = raw; row['buoy_gt'] = want
                by_n += 1; by_ok += pb['color'] == want
            secs.append(time.time() - t0)
            log.write(json.dumps(row, ensure_ascii=False) + '\n')
        log.close()
        pct = lambda x, n: f'{x}/{n} ({100 * x / n:.0f} %)' if n else '-'
        lines.append(f"| {be if be == 'opencv' else f'{be} ({VW}×{VH}){a.tag}'} | {pct(hit, n_gt)} | {pct(col_ok, n_gt)} | {pct(shp_ok, n_gt)} | "
                     f"{(np.mean(berr) if berr else float('nan')):.2f}° | {fp} | {pct(by_ok, by_n)} | {np.mean(secs):.2f} s |")
        print(lines[-1], flush=True)
    open(os.path.join(a.out, f'summary_{a.size}{a.tag}.md'), 'w', encoding='utf-8').write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
