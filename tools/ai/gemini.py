#!/usr/bin/env python3
"""gemini.py — 가산 F1 (LLM) · F2 (VLM) 이 같이 쓰는 Gemini API 호출 (REST, 파이썬 기본 urllib 만 — 설치할 것 없음).

  키: 환경변수 GEMINI_API_KEY, 없으면 파일 (GEMINI_API_KEY=... 한 줄) 을 이 차례로 찾는다
        $GEMINI_ENV → ~/tp_tools/gemini.env (ai_up.sh 가 복사) → 이 파일 옆 gemini.env (tools/ai/gemini.env, .gitignore)
      키는 화면 · 로그에 찍지 않는다. 저장소 · 채팅에 넣지 않는다.
  모델: GEMINI_MODEL (F1 LLM) · GEMINI_VLM_MODEL (F2 VLM) — 없으면 아래 기본값 (무료 등급에서 쓸 수 있는 Flash 계열)

  python3 gemini.py --check          키가 있는지 · 모델에 닿는지 (짧은 요청 한 번) — ai_up.sh 가 부름
  python3 gemini.py --models         이 키로 쓸 수 있는 generateContent 모델 이름

  실패 (키 없음 · 인터넷 끊김 · 429 무료 한도 · 늦음 · 깨진 답) 는 GeminiError 로 올린다 — 받는 쪽이 기존 방식으로 돈다
  (llm_mission.py → 설정 블록 값, vlm_judge.py → OpenCV)
"""
import argparse
import base64
import json
import os
import sys
import time
import urllib.error
import urllib.request

API = 'https://generativelanguage.googleapis.com/v1beta'
#  2026-12-15 키로 확인: 2.5 계열은 새 사용자에게 안 열림 (404). 3.5-flash-lite — 도크 사진 표식 셋 다 맞음 2.2 s,
#  3.5-flash 3.1 s (같음) · 3.8-flash 는 30 ~ 60 s 넘게 안 옴. 무료 한도가 넉넉한 Flash-Lite 를 둘 다 기본으로
DEFAULT_MODEL = 'gemini-3.5-flash-lite'        # F1 LLM — 짧은 JSON 해석
DEFAULT_VLM_MODEL = 'gemini-3.5-flash-lite'    # F2 VLM — 사진 속 표식 상자
NO_THINK_OFF = set()                           # 생각 끄기 (thinkingBudget 0) 를 400 으로 거절한 모델 — 다음부터는 안 붙임


class GeminiError(Exception):
    pass


def llm_model():
    return os.environ.get('GEMINI_MODEL') or env_file().get('GEMINI_MODEL') or DEFAULT_MODEL


def vlm_model():
    return os.environ.get('GEMINI_VLM_MODEL') or env_file().get('GEMINI_VLM_MODEL') or DEFAULT_VLM_MODEL


def env_file():
    """KEY=VALUE 줄들 (# 주석) — 처음 찾은 파일 하나"""
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (os.environ.get('GEMINI_ENV'), os.path.expanduser('~/tp_tools/gemini.env'), os.path.join(here, 'gemini.env')):
        if p and os.path.isfile(p):
            d = {}
            for line in open(p, encoding='utf-8'):
                line = line.strip()
                if line and not line.startswith('#') and '=' in line:
                    k, v = line.split('=', 1)
                    d[k.strip()] = v.strip().strip('"\'')
            return d
    return {}


def api_key():
    k = os.environ.get('GEMINI_API_KEY') or env_file().get('GEMINI_API_KEY')
    if not k:
        raise GeminiError('키 없음 (GEMINI_API_KEY · tools/ai/gemini.env)')
    return k


def text_part(s):
    return {'text': s}


def image_part(data, mime='image/jpeg'):
    return {'inline_data': {'mime_type': mime, 'data': base64.b64encode(data).decode()}}


def generate(model, parts, system=None, schema=None, timeout=30.0, temperature=0.0, seed=0, max_tokens=None,
             think=False, retries=2):
    """parts 를 보내고 답 글을 돌려준다 → (text, meta). schema 를 주면 JSON 으로 강제 (responseSchema).
    think=False: 생각 (thinking) 을 끔 — 짧은 해석 · 판정에는 필요 없고 늦어진다. 끄기를 거절 (400) 하는 모델이면
    (3.5-flash-lite: 'invalid argument') 그 설정을 빼고 다시 보내고, 그 모델은 다음부터 안 붙인다.
    retries: 일시 오류 (503 과부하 · 500) 면 1.5 s 쉬고 이만큼 다시 (2026-12-15 첫 시험에서 503 한 번). 429 (한도) 는 안 다시.
    meta = {model, sec, tokens_in, tokens_out}"""
    for k in range(retries + 1):
        try:
            return _generate_once(model, parts, system, schema, timeout, temperature, seed, max_tokens, think)
        except GeminiError as e:
            if k < retries and ('HTTP 503' in str(e) or 'HTTP 500' in str(e)):
                time.sleep(1.5)
                continue
            raise


def _generate_once(model, parts, system, schema, timeout, temperature, seed, max_tokens, think):
    off = not think and model not in NO_THINK_OFF
    try:
        return _generate(model, parts, system, schema, timeout, temperature, seed, max_tokens, not off)
    except GeminiError as e:
        if off and '(400)' in str(e):
            NO_THINK_OFF.add(model)
            return _generate(model, parts, system, schema, timeout, temperature, seed, max_tokens, True)
        raise


def _generate(model, parts, system, schema, timeout, temperature, seed, max_tokens, think):
    gc = {'temperature': temperature, 'seed': seed}
    if not think:
        gc['thinkingConfig'] = {'thinkingBudget': 0}
    if max_tokens:
        gc['maxOutputTokens'] = max_tokens
    if schema is not None:
        gc['responseMimeType'] = 'application/json'
        gc['responseSchema'] = schema
    body = {'contents': [{'role': 'user', 'parts': parts}], 'generationConfig': gc}
    if system:
        body['systemInstruction'] = {'parts': [{'text': system}]}
    req = urllib.request.Request(f'{API}/models/{model}:generateContent', data=json.dumps(body).encode('utf-8'),
                                 headers={'Content-Type': 'application/json', 'x-goog-api-key': api_key()})
    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            J = json.loads(r.read().decode('utf-8'))
    except urllib.error.HTTPError as e:
        msg = e.read().decode('utf-8', 'replace')[:300]
        what = {429: '무료 한도 초과 (429)', 400: '요청 오류 (400)', 403: '키 거부 (403)', 404: '모델 없음 (404)'}.get(e.code, f'HTTP {e.code}')
        raise GeminiError(f'{what}: {msg}') from None
    except (urllib.error.URLError, TimeoutError, OSError) as e:
        raise GeminiError(f'연결 실패 · 늦음 ({e.__class__.__name__})') from None
    try:
        c = J['candidates'][0]
        text = ''.join(p.get('text', '') for p in c['content']['parts'] if not p.get('thought'))
    except (KeyError, IndexError):
        raise GeminiError('빈 답 (' + str(J.get('promptFeedback') or J.get('candidates', [{}])[0].get('finishReason')) + ')') from None
    u = J.get('usageMetadata', {})
    return text, {'model': model, 'sec': round(time.time() - t0, 3),
                  'tokens_in': u.get('promptTokenCount'), 'tokens_out': u.get('candidatesTokenCount')}


def generate_json(model, parts, system=None, schema=None, **kw):
    text, meta = generate(model, parts, system=system, schema=schema, **kw)
    try:
        return json.loads(text), text, meta
    except ValueError:                 # JSONDecodeError · 너무 긴 정수 (4300 자리 넘음) 모두
        raise GeminiError('깨진 JSON 답') from None


def list_models():
    req = urllib.request.Request(f'{API}/models?pageSize=200', headers={'x-goog-api-key': api_key()})
    try:
        with urllib.request.urlopen(req, timeout=15) as r:
            J = json.loads(r.read().decode('utf-8'))
    except urllib.error.HTTPError as e:
        raise GeminiError(f'HTTP {e.code}') from None
    except (urllib.error.URLError, TimeoutError, OSError) as e:
        raise GeminiError(f'연결 실패 ({e.__class__.__name__})') from None
    return [m['name'].split('/', 1)[1] for m in J.get('models', [])
            if 'generateContent' in m.get('supportedGenerationMethods', [])]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true')
    ap.add_argument('--models', action='store_true')
    a = ap.parse_args()
    try:
        if a.models:
            print('\n'.join(list_models()))
            return 0
        api_key()
        ok = []
        for m in dict.fromkeys([llm_model(), vlm_model()]):
            text, meta = generate(m, [text_part('OK 라고만 답해.')], timeout=20)
            ok.append(f'{m} {meta["sec"]:.1f} s')
        print('Gemini 닿음 — ' + ' · '.join(ok))
        return 0
    except GeminiError as e:
        print(f'Gemini 안 됨 — {e}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
