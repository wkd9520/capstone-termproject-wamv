#!/usr/bin/env python3
"""llm_eval.py — F1 비교표: 시험 지시문을 백엔드마다 해석해 정답과 대조.

  python3 tools/ai/llm_eval.py [--backends rule,gemini:gemini-2.5-flash-lite] [--prompt v1|v2|v3] [--set main|holdout]
                               [--repeat 3] [--gap 4] [--out results/f1_eval]
  (2026-12-15 LLM 을 로컬 Ollama 에서 Gemini API 로. --gap: API 호출 사이 쉬는 [s] — 무료 등급 분당 한도.
   API 실패 (429 등) 는 '설정 블록 값 유지' 로 해석되어 틀림으로 셈 — 표의 'API 실패' 칸에 따로 적음)
  → OUT/<set>_<backend>_<prompt>_r<k>.jsonl (프롬프트–출력 로그, 판마다) · OUT/summary_<set>_<prompt>.md (비교표)

  LLM 은 temperature 0 · seed 0 이어도 GPU 에서는 판마다 조금 달라질 수 있다 (2026-12-07: 같은 설정 28 · 28 · 27 / 30).
  그래서 --repeat 판을 돌려 평균 (최소 ~ 최대) 로 쓴다. 규칙 파서는 늘 같으므로 한 판.
  틀림은 둘로 나눈다 — 안전 (null → 설정 블록 값 유지) · 위험 (엉뚱한 표식을 목표로 냄)
"""
import argparse
import json
import os
import sys
import time
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from llm_mission import RULE_DIR, interpret  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def score(case, v):
    e = case['expect']
    dock = [v['dock_color'], v['dock_shape']] if v['dock_color'] else None
    sd = 'rule' if v['search_dir'] == RULE_DIR else None
    ok = {'dock': dock == e['dock'], 'search_dir': sd == e['search_dir'], 'start_seg': v['start_seg'] == e['start_seg']}
    if e.get('warn'):
        ok['warn'] = bool(v['warnings'])
    return ok


def wrong_target(case, v):
    """위험한 틀림 — 엉뚱한 표식을 목표로 냄 (null = 설정 블록 값 유지는 안전한 틀림)"""
    return v['dock_color'] is not None and [v['dock_color'], v['dock_shape']] != case['expect']['dock']


def one_pass(cases, be, prompt, log, gap=0.0):
    if os.path.exists(log):
        os.remove(log)
    n = Counter()
    secs, miss = [], []
    for c in cases:
        if gap and be != 'rule':
            time.sleep(gap)
        v = interpret(c['text'], be, log, prompt)
        n['api_err'] += bool(v['record']['error'])
        ok = score(c, v)
        secs.append(v['sec'])
        for k in ('dock', 'search_dir', 'start_seg'):
            n[k] += ok[k]
        if 'warn' in ok:
            n['warn_n'] += 1
            n['warn'] += ok['warn']
        n['wrong'] += wrong_target(c, v)
        if all(ok.values()):
            n['all'] += 1
        else:
            miss.append(c['id'])
    return n, sum(secs) / len(cases), miss


def mm(xs):
    if min(xs) == max(xs):
        return f'{xs[0]}'
    return f'{sum(xs) / len(xs):.1f} ({min(xs)} ~ {max(xs)})'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--backends', default='rule')
    ap.add_argument('--out', default='results/f1_eval')
    ap.add_argument('--prompt', default='v1')
    ap.add_argument('--set', default='main', choices=['main', 'holdout'])
    ap.add_argument('--repeat', type=int, default=3)
    ap.add_argument('--gap', type=float, default=0.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    fn = 'llm_testset.json' if a.set == 'main' else 'llm_testset_holdout.json'
    cases = json.load(open(os.path.join(HERE, fn), encoding='utf-8'))['cases']
    N = len(cases)
    rows = []
    for be in a.backends.split(','):
        tag = be.replace(':', '_').replace('/', '_') + ('' if be == 'rule' else '_' + a.prompt)
        R = 1 if be == 'rule' else a.repeat
        runs = [one_pass(cases, be, a.prompt, os.path.join(a.out, f'{a.set}_{tag}_r{k + 1}.jsonl'), a.gap) for k in range(R)]
        name = be if be == 'rule' else f'{be} 프롬프트 {a.prompt}'
        rows.append((name, R, runs))
        for n, s, miss in runs:
            print(name, dict(n), 'miss', miss, flush=True)
    summ = os.path.join(a.out, f'summary_{a.set}_{a.prompt}.md')
    with open(summ, 'w', encoding='utf-8') as f:
        f.write(f'시험 세트 {a.set} ({N} 문장) — LLM 은 {a.repeat} 판 평균 (최소 ~ 최대), 규칙 파서는 1 판\n\n')
        f.write('| 백엔드 | 판 | 도킹 표식 | 탐색 방향 | 시작 구간 | 경고 (해야 할 때) | **완전 일치** | 엉뚱한 표식을 목표로 (위험) '
                '| 평균 시간 [s] | API 실패 | 틀린 번호 (판 수) |\n|---|---|---|---|---|---|---|---|---|---|---|\n')
        for name, R, runs in rows:
            col = lambda k: mm([r[0][k] for r in runs])
            cnt = Counter(i for r in runs for i in r[2])
            miss = ', '.join(f'{i}' + (f' ({c})' if R > 1 else '') for i, c in sorted(cnt.items())) or '-'
            f.write(f"| {name} | {R} | {col('dock')}/{N} | {col('search_dir')}/{N} | {col('start_seg')}/{N} | "
                    f"{col('warn')}/{runs[0][0]['warn_n']} | **{col('all')}/{N}** | {col('wrong')} | "
                    f"{sum(r[1] for r in runs) / R:.2f} | {col('api_err')} | {miss} |\n")
    print(open(summ, encoding='utf-8').read())


if __name__ == '__main__':
    main()
