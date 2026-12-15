#!/usr/bin/env python3
"""vlm_eval.py — 가산 F2 비교표: 같은 화면을 OpenCV 판정과 VLM 에 넣어 정답 (vlm_capture.py 기하) 과 대조 (WSL).

  python3 tools/ai/vlm_eval.py DATASET [--backends opencv,gemini:gemini-2.5-flash] [--gap 4] [--out results/vlm_eval]
  (2026-12-15 VLM 을 로컬 Ollama 에서 Gemini API 로 — 원 화면 그대로 보냄. 80 장이면 API 85 번: 무료 한도를 보고 --gap)
  표식 (dock · neg 의 표식) : 정답 표식마다 같은 색 + 모양이 방위 ±TOL 안에 나왔나 → 찾음 · 색 · 모양 · 방위 차이 · 거짓 양성
  부표 (search · neg)       : 가장 큰 덩어리의 색 (search_color 규칙) — 정답 = 화각 안 가장 가까운 부표 색 (없으면 '없음')
  → OUT/<backend>.jsonl (화면마다 원 출력) · OUT/summary.md
"""
import argparse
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
sys.path.insert(0, HERE)
import gemini  # noqa: E402
from placard_judge import find_placards, make_parser  # noqa: E402
import search_color as sc  # noqa: E402

TOL = 4.0                      # 방위 허용 [deg]
HFOV = 80.0
#  Gemini 는 상자를 [ymin, xmin, ymax, xmax] (0 ~ 1000) 로 낸다 — vlm_judge.py PROMPT 와 같은 꼴
PL_PROMPT = ('사진은 무인수상정 전방 카메라다. 도크 뒤쪽 흰 표지판에 그려진 색 도형을 모두 찾아라. '
             '색은 빨강·초록·파랑·노랑·주황 중 하나, 모양은 삼각형·원형·네모 중 하나다. '
             '부표(물 위 공)·벽·하늘은 빼라. 각 도형의 box_2d 는 [ymin, xmin, ymax, xmax] 이고 0~1000 으로 정규화한 값.')
BY_PROMPT = ('사진은 무인수상정 전방 카메라다. 물 위에 뜬 부표(공 또는 원통)를 모두 찾아라. '
             '색은 빨강·초록·노랑·주황 중 하나. 표지판 도형·벽·하늘은 빼라. '
             'box_2d 는 [ymin, xmin, ymax, xmax] 이고 0~1000 으로 정규화한 값.')


def schema(need_shape):
    req = ['color', 'shape', 'box_2d'] if need_shape else ['color', 'box_2d']
    return {'type': 'OBJECT', 'properties': {'items': {'type': 'ARRAY', 'items': {
        'type': 'OBJECT', 'properties': {'color': {'type': 'STRING'}, 'shape': {'type': 'STRING'},
                                         'box_2d': {'type': 'ARRAY', 'items': {'type': 'NUMBER'}}},
        'required': req}}}, 'required': ['items']}


GAP = 0.0                      # API 호출 사이 쉬는 시간 [s] (--gap, 무료 등급 분당 한도)
SLEPT = [0.0]                  # 쉰 시간 합 — 한 장 시간에서 뺀다 (2026-12-15 첫 판은 쉰 시간까지 셈: 8.15 s)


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


#  ── VLM (Gemini API, 2026-12-15 — 전에는 로컬 Ollama qwen2.5vl)
def vlm_items(bgr, model, prompt, need_shape=False):
    """원 화면 (JPEG) 을 보내 상자 목록을 받는다 → (items, raw). 429 (무료 한도) 면 60 s 쉬고 3 번까지 다시.
    다른 실패 (깨진 JSON · 빈 답) 는 판정 실패로 셈 (빈 목록) — 노드에서는 그때 OpenCV 로 넘어감"""
    ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
    for k in range(4):
        if GAP:
            time.sleep(GAP); SLEPT[0] += GAP
        try:
            o, raw, meta = gemini.generate_json(model, [gemini.image_part(jpg.tobytes()), gemini.text_part(prompt)],
                                                schema=schema(need_shape), timeout=60)
            return o.get('items', []), raw
        except gemini.GeminiError as e:
            if '429' in str(e) and k < 3:
                print(f'  429 — 60 s 쉼 ({k + 1}/3)', flush=True)
                time.sleep(60); SLEPT[0] += 60
                continue
            return [], f'ERROR {e}'
    return [], 'ERROR 429'


def boxes(items, w, h):
    """[ymin, xmin, ymax, xmax] (0~1000) → (가운데 u 픽셀, 넓이 픽셀², item). 틀린 상자는 버림"""
    out = []
    for it in items:
        bb = it.get('box_2d') or []
        if len(bb) == 4 and all(0 <= v <= 1000 for v in bb) and bb[2] > bb[0] and bb[3] > bb[1]:
            out.append(((bb[1] + bb[3]) / 2 * w / 1000, (bb[3] - bb[1]) * w / 1000 * (bb[2] - bb[0]) * h / 1000, it))
    return out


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
    h, w = bgr.shape[:2]
    return [dict(color=norm_color(it.get('color')), shape=norm_shape(it.get('shape')), bearing=bearing(u, w))
            for u, _, it in boxes(items, w, h)], raw


def vlm_buoy(bgr, model):
    items, raw = vlm_items(bgr, model, BY_PROMPT)
    h, w = bgr.shape[:2]
    bs = boxes(items, w, h)
    if not bs:
        return dict(color='없음', bearing=None, area=0), raw
    u, a, it = max(bs, key=lambda b: b[1])
    return dict(color=norm_color(it.get('color')), bearing=bearing(u, w), area=a), raw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('data')
    ap.add_argument('--backends', default='opencv')
    ap.add_argument('--out', default='results/vlm_eval')
    ap.add_argument('--tag', default='')
    ap.add_argument('--gap', type=float, default=0.0, help='API 호출 사이 쉬는 시간 [s] (분당 한도)')
    a = ap.parse_args()
    global GAP
    GAP = a.gap
    os.makedirs(a.out, exist_ok=True)
    recs = [json.loads(l) for l in open(os.path.join(a.data, 'meta.jsonl'), encoding='utf-8')]
    lines = ['| 백엔드 | 표식 찾음 | 색 맞음 | 모양 맞음 | 방위 차이 평균 | 거짓 양성 | 부표 색 맞음 | 한 장 시간 |',
             '|---|---|---|---|---|---|---|---|']
    for be in a.backends.split(','):
        nm = be.replace(':', '_') + a.tag
        log = open(os.path.join(a.out, nm + '.jsonl'), 'w', encoding='utf-8')
        n_gt = hit = col_ok = shp_ok = fp = 0
        berr, secs = [], []
        by_n = by_ok = 0
        for r in recs:
            bgr = cv2.imread(os.path.join(a.data, 'img', r['file']))
            gt_pl = [o for o in r['objects'] if o['kind'] == 'placard']
            gt_by = sorted([o for o in r['objects'] if o['kind'] == 'buoy'], key=lambda o: o['dist'])
            row = dict(file=r['file'], cat=r['cat'])
            t0 = time.time(); s0 = SLEPT[0]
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
            secs.append(time.time() - t0 - (SLEPT[0] - s0))
            log.write(json.dumps(row, ensure_ascii=False) + '\n')
        log.close()
        pct = lambda x, n: f'{x}/{n} ({100 * x / n:.0f} %)' if n else '-'
        lines.append(f"| {be}{a.tag} | {pct(hit, n_gt)} | {pct(col_ok, n_gt)} | {pct(shp_ok, n_gt)} | "
                     f"{(np.mean(berr) if berr else float('nan')):.2f}° | {fp} | {pct(by_ok, by_n)} | {np.mean(secs):.2f} s |")
        print(lines[-1], flush=True)
    open(os.path.join(a.out, f'summary{a.tag}.md'), 'w', encoding='utf-8').write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
