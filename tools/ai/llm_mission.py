#!/usr/bin/env python3
"""llm_mission.py — 가산 F1: 자연어 임무 지시 → 설정값 (도킹 표식 · 탐색 방향 · 시작 구간).

  python3 llm_mission.py "도킹은 빨간 삼각형 베이에 해" [--backend ollama:qwen2.5:7b | rule] [--prompt v2] [--log results/llm_mission.jsonl]
  python3 llm_mission.py --file in.txt --out out.json ...   (MATLAB tp_llm.m 이 부름 — system() 이 한글 인자를 못 넘겨 파일로 주고받음)
  → JSON: {"dock_color","dock_shape","search_dir","start_seg","warnings","source","sec"} (--out 이면 + "record" = 로그 한 줄)
     null 인 칸은 "지시에 없음" — 받는 쪽 (tp_params) 이 설정 블록 값을 그대로 둔다.

프롬프트 v1 (2026-12-05) · v2 (2026-12-07, 색 꾸밈말 동의어 표 — v1 이 "파란 동그라미" · "노란 네모" 의 색을 놓침.
  고치기 전에 따로 둔 시험 10 개 llm_testset_holdout.json 을 먼저 적어 둠). 재현: temperature 0 · seed 0

두 백엔드
  rule    — 키워드 · 정규식 규칙 파서 (비교 기준선, LLM 없이)
  ollama  — 로컬 Ollama (http://127.0.0.1:11434) 에 JSON 스키마로 강제한 출력
어느 쪽이든 마지막에 같은 검사기 (validate) 를 지난다 — 값 범위 · 규정 (탐색 방향) 대조.
"""
import argparse
import json
import re
import sys
import time

COLORS = ['빨강', '초록', '파랑', '노랑', '주황']           # placard_judge.py · tp_params dock_colors 순서
SHAPES = ['삼각형', '원형', '네모']
RULE_DIR = {'빨강': 1, '초록': 1, '노랑': -1}               # 규정 5.2(6) 빨강 · 초록 우현, 노랑 좌현
OLLAMA = 'http://127.0.0.1:11434'

SYSTEM_V1 = """너는 무인수상정 KABOAT 종합임무의 임무 지시 해석기다. 사람이 쓴 지시문에서 아래 값만 뽑아 JSON 으로 낸다.
- dock_color: 도킹할 베이 표식의 색. 빨강 · 초록 · 파랑 · 노랑 · 주황 중 하나. 지시에 없거나 이 다섯이 아니면 null
- dock_shape: 표식 모양. 삼각형 · 원형 · 네모 중 하나 (세모=삼각형, 동그라미/원=원형, 사각형/네모=네모). 없거나 다른 모양이면 null
- 색과 모양 중 하나만 있으면 둘 다 null 로 두고 warnings 에 적는다
- 지시가 앞말을 고치면 ("A 말고 B", "바꿔서 B") 마지막에 정한 것을 쓴다. 부정된 것 ("A 도 B 도 아닌 C") 은 쓰지 않는다
- search_dir: 탐색 부표 선회 방향. "규정대로" 또는 방향을 말하면 {"빨강":1,"초록":1,"노랑":-1} (1=우현/시계, -1=좌현/반시계). 탐색 말이 없으면 null
  규정과 다른 방향을 시키면 규정값을 쓰고 warnings 에 "규정과 다른 탐색 방향 요청" 을 적는다
- start_seg: "처음부터/출발선" = 1, "장애물부터" = 2, 말이 없으면 null
- warnings: 해석하며 버린 것 · 모호한 것 (한국어 짧게). 없으면 []
JSON 만 낸다."""

#  v2 — v1 + 색 · 모양 동의어 표 (꾸밈말 · 영어)
SYSTEM_V2 = SYSTEM_V1.replace('JSON 만 낸다.', """색 · 모양 동의어 (꾸밈말 · 영어도 같음):
  빨강 = 빨간 · 빨간색 · 붉은 · red / 초록 = 초록색 · 녹색 · 푸른 잎색 · green / 파랑 = 파란 · 파란색 · 푸른 · blue
  노랑 = 노란 · 노란색 · yellow / 주황 = 주황색 · 오렌지 · orange
  삼각형 = 세모 · 삼각 · triangle / 원형 = 원 · 동그라미 · 둥근 · circle / 네모 = 사각형 · 사각 · 정사각형 · square
JSON 만 낸다.""")
#  v3 (2026-12-08 사용자) — 지시한 선회 방향을 그대로 냄 (규정과 달라도 지시 우선 · 경고만) · 색이나 모양 하나만 있어도 있는 것은 냄
#  (받는 쪽 tp_llm.m 이 이 월드에서 하나로 정해지면 나머지를 채움). v1 · v2 는 기록 재현을 위해 그대로 둠
SYSTEM_V3 = SYSTEM_V1.replace(
    '- 색과 모양 중 하나만 있으면 둘 다 null 로 두고 warnings 에 적는다',
    '- 색과 모양 중 하나만 있으면 있는 것만 넣고 다른 것은 null 로 두고 warnings 에 적는다'
).replace(
    '- search_dir: 탐색 부표 선회 방향. "규정대로" 또는 방향을 말하면 {"빨강":1,"초록":1,"노랑":-1} (1=우현/시계, -1=좌현/반시계). 탐색 말이 없으면 null\n'
    '  규정과 다른 방향을 시키면 규정값을 쓰고 warnings 에 "규정과 다른 탐색 방향 요청" 을 적는다',
    '- search_dir: 탐색 부표 (빨강 · 초록 · 노랑) 선회 방향. 1=우현/시계, -1=좌현/반시계. 규정은 {"빨강":1,"초록":1,"노랑":-1}\n'
    '  "규정대로" 면 규정값. 지시가 방향을 말하면 **지시대로** 낸다 ("전부/모두 반시계" 면 셋 다 -1, 한 색만 말하면 그 색만 지시대로 · 나머지는 규정값)\n'
    '  규정과 다른 방향이면 warnings 에 "규정과 다른 탐색 방향" 을 적는다. 탐색 말이 없으면 null')
assert SYSTEM_V3 != SYSTEM_V1 and '지시대로' in SYSTEM_V3
SYSTEMS = {'v1': SYSTEM_V1, 'v2': SYSTEM_V2, 'v3': SYSTEM_V3}

SCHEMA = {"type": "object",
          "properties": {"dock_color": {"type": ["string", "null"], "enum": COLORS + [None]},
                         "dock_shape": {"type": ["string", "null"], "enum": SHAPES + [None]},
                         "search_dir": {"type": ["object", "null"],
                                        "properties": {k: {"type": "integer"} for k in RULE_DIR}},
                         "start_seg": {"type": ["integer", "null"]},
                         "warnings": {"type": "array", "items": {"type": "string"}}},
          "required": ["dock_color", "dock_shape", "search_dir", "start_seg", "warnings"]}

#  ── 규칙 파서 (기준선)
C_WORDS = {'빨강': r'빨강|빨간|붉은|\bred\b', '초록': r'초록|녹색|\bgreen\b', '파랑': r'파랑|파란|\bblue\b',
           '노랑': r'노랑|노란|\byellow\b', '주황': r'주황|\borange\b'}
S_WORDS = {'삼각형': r'삼각|세모|triangle', '원형': r'원형|동그라미|\b원\b|원 모양|circle', '네모': r'네모|사각|square'}


def rule_parse(text):
    t = text.lower()
    out = {'dock_color': None, 'dock_shape': None, 'search_dir': None, 'start_seg': None, 'warnings': []}
    first = lambda words: min(((m.start(), k) for k, p in words.items() for m in [re.search(p, t)] if m), default=(None, None))[1]
    out['dock_color'], out['dock_shape'] = first(C_WORDS), first(S_WORDS)
    if '탐색' in t or 'search' in t:
        out['search_dir'] = dict(RULE_DIR)
    if re.search(r'장애물부터|장애물 구간부터|obstacle', t):
        out['start_seg'] = 2
    elif re.search(r'처음부터|출발선|beginning', t):
        out['start_seg'] = 1
    return out


#  ── LLM (Ollama)
def ollama_parse(text, model, system, timeout=90, keep='5m'):
    import urllib.request
    body = json.dumps({'model': model, 'stream': False, 'format': SCHEMA, 'keep_alive': keep,
                       'options': {'temperature': 0, 'seed': 0},
                       'messages': [{'role': 'system', 'content': system}, {'role': 'user', 'content': text}]}).encode()
    req = urllib.request.Request(OLLAMA + '/api/chat', data=body, headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        raw = json.loads(r.read().decode('utf-8'))['message']['content']
    return json.loads(raw), raw


#  ── 검사 (두 백엔드 공통)
def text_check(o, text):
    """v3 검사 — LLM 출력을 지시문 원문과 대조 (7b 가 틀린 두 경우, 2026-12-08 시험):
    ① "도킹은 세모, 노랑만 시계" → 도킹 색 노랑 (선회 말의 색을 붙임) : 도킹 색 · 모양은 도킹을 말한 마디에 그 낱말이 있어야 씀
    ② "선회는 전부 반시계" → 빨강만 시계로 남김 : 선회 마디에 '전부 · 모두 · 다' + 방향이면 셋 다 그 방향"""
    o = dict(o)
    w = list(o.get('warnings') or [])
    t = text.lower()
    parts = [p for p in re.split(r'[,.;!\n]|그리고|하고', t) if p.strip()]
    dock = ' '.join(p for p in parts if re.search(r'도킹|베이|접안|dock', p))
    if dock:
        if o.get('dock_color') in C_WORDS and not re.search(C_WORDS[o['dock_color']], dock):
            w.append(f"도킹 말에 없는 색 ({o['dock_color']}) — 버림")
            o['dock_color'] = None
        if o.get('dock_shape') in S_WORDS and not re.search(S_WORDS[o['dock_shape']], dock):
            w.append(f"도킹 말에 없는 모양 ({o['dock_shape']}) — 버림")
            o['dock_shape'] = None
    turn = ' '.join(p for p in parts if re.search(r'선회|탐색|돌|회전|시계|좌현|우현', p))
    if turn and re.search(r'전부|모두|전체|셋 ?다|(^|\s)다(\s|$)', turn):
        d = -1 if re.search(r'반시계|좌현', turn) else (1 if re.search(r'시계|우현', turn) else 0)
        if d:
            all_d = {k: d for k in RULE_DIR}
            if o.get('search_dir') != all_d:
                w.append('“전부” 지시 — 셋 다 ' + ('반시계' if d < 0 else '시계') + ' 로 맞춤')
            o['search_dir'] = all_d
    o['warnings'] = w
    return o


def validate(o, obey=False):
    """obey=False (프롬프트 v1 · v2, 평가 기록): 탐색 방향은 규정값으로 덮고, 색 · 모양은 둘 다 있어야 씀.
    obey=True (v3, 2026-12-08 사용자): 지시한 선회 방향을 그대로 씀 (규정과 다르면 경고) · 색이나 모양 하나만 있어도 냄."""
    w = list(o.get('warnings') or [])
    c, s = o.get('dock_color'), o.get('dock_shape')
    if c not in COLORS:
        c = None
    if s not in SHAPES:
        s = None
    if (c is None) != (s is None):
        if obey:
            w.append('도킹 표식이 ' + ('색만' if s is None else '모양만') + ' 있음 — 이 월드에서 하나로 정해지면 그것을 씀 (tp_llm)')
        else:
            w.append('도킹 표식은 색과 모양이 둘 다 있어야 함 — 설정 블록 값 유지')
            c = s = None
    sd = o.get('search_dir')
    if isinstance(sd, dict) and sd:
        if obey:
            sd = {k: (1 if sd.get(k, v) >= 0 else -1) for k, v in RULE_DIR.items()}
            if sd != RULE_DIR:
                w.append('규정과 다른 탐색 방향 — 지시대로 돎 (채점: 그 색 방향 1 점 · B2 4 점 잃음)')
        else:
            if any(sd.get(k) != v for k, v in RULE_DIR.items() if k in sd):
                w.append('규정과 다른 탐색 방향 요청 — 규정값 사용')
            sd = dict(RULE_DIR)
    else:
        sd = None
    st = o.get('start_seg')
    st = st if st in (1, 2) else None
    return {'dock_color': c, 'dock_shape': s, 'search_dir': sd, 'start_seg': st, 'warnings': w}


def interpret(text, backend='rule', log=None, prompt='v1', keep='5m'):
    t0 = time.time()
    raw, err = None, None
    try:
        if backend == 'rule':
            o = rule_parse(text)
        else:
            o, raw = ollama_parse(text, backend.split(':', 1)[1], SYSTEMS[prompt], keep=keep)
    except Exception as e:                     # LLM 이 안 되면 아무것도 바꾸지 않는다 (안전)
        o, err = {'dock_color': None, 'dock_shape': None, 'search_dir': None, 'start_seg': None,
                  'warnings': [f'LLM 실패 — 설정 블록 값 유지 ({e.__class__.__name__})']}, str(e)
    obey = backend != 'rule' and prompt == 'v3' and err is None   # 실패면 원문 대조도 안 함 — 아무것도 안 바꿈 (2026-12-08 고침)
    v = validate(text_check(o, text) if obey else o, obey=obey)
    #  MATLAB jsondecode 는 한글 키를 못 살려서 (x__) 방향을 [빨강 초록 노랑] 배열로도 냄
    v['search_dir_v'] = [v['search_dir'][k] for k in RULE_DIR] if v['search_dir'] else None
    v['source'] = backend if backend == 'rule' else f'{backend} (프롬프트 {prompt})'
    v['sec'] = round(time.time() - t0, 3)
    rec = {'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'backend': backend, 'prompt_ver': prompt if backend != 'rule' else None,
           'prompt': text, 'system': SYSTEMS[prompt] if backend != 'rule' else None, 'raw': raw, 'error': err,
           'parsed': o, 'final': dict(v)}
    if log:
        with open(log, 'a', encoding='utf-8') as f:
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
    v['record'] = rec
    return v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('text', nargs='?')
    ap.add_argument('--file', help='지시문을 이 UTF-8 파일에서 읽음')
    ap.add_argument('--out', help='결과 JSON 을 이 파일에 (UTF-8)')
    ap.add_argument('--backend', default='rule')
    ap.add_argument('--prompt', default='v1', choices=sorted(SYSTEMS))
    ap.add_argument('--log', default=None)
    ap.add_argument('--keep', default='5m', help="모델을 GPU 에 남겨 둘 시간. 주행 전 한 번 부를 땐 0 (tp_llm.m) — 주행 중 GPU 를 가제보만 쓰게")
    a = ap.parse_args()
    text = open(a.file, encoding='utf-8').read().strip() if a.file else (a.text or '')
    v = interpret(text, a.backend, a.log, a.prompt, a.keep)
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            json.dump(v, f, ensure_ascii=False)
    v.pop('record', None)
    print(json.dumps(v, ensure_ascii=False))


if __name__ == '__main__':
    main()
