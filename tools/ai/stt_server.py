"""stt_server.py — 가산 F3 음성 명령: 로컬 음성 인식 서버 (faster-whisper). VOICE=1 bash run_all.sh 일 때 stt_up.sh 가 띄운다.

  POST /stt   본문 = wav (16 kHz mono 16-bit) → JSON {text, logp, nospeech, dur, sec, model}
                text      알아들은 글 (한국어)
                logp      구간 평균 로그확률의 최솟값 (클수록 확실, 0 이 최대) — tp_voice_intent.m 이 확신 판정에 씀
                nospeech  말이 아닐 확률의 최댓값 (클수록 잡음)
                dur · sec 음성 길이 · 인식에 걸린 시간 [s]
  GET  /health  → {"ok": true, "model": ...}

  모델은 처음 한 번만 올려 두고 계속 쓴다 (small · CPU int8: 혼자 돌 때 한 마디 약 0.8 s). 가제보가 GPU 를 쓰므로 기본은 CPU.
  인식만 한다 — 무엇을 할지 (시작 · 중단 · 비상정지 · 임무 지시) 는 Simulink 쪽 tp_voice.m 이 정한다.
  인터넷을 쓰지 않는다 (모델은 setup_stt.sh 가 미리 받음).

  python stt_server.py [--port 8765] [--model small] [--device cpu]
"""
import argparse
import io
import json
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from faster_whisper import WhisperModel

#  이 임무에서 나오는 낱말을 미리 알려 준다 — 짧은 명령 · 색 · 모양 인식이 나아진다
#  2026-12-15 TTS 30 문장 평가: "스톱" 이 "시작" 으로 들림 (힌트에 없던 낱말 → 힌트 앞의 낱말로 끌림), "재개" 는 "3개" ·
#  힌트를 그대로 읊음. 멈춤 낱말 (스톱 · 멈춰 · 정지 · 그만) 과 재개를 힌트에 넣고 멈춤 쪽을 앞에 둠
HINT = ('비상정지, 정지, 멈춰, 스톱, 중단, 그만. 시작, 출발, 계속, 재개. 도킹은 빨간 세모, 초록 원, 파란 네모 베이. '
        '탐색, 선회는 시계방향, 반시계방향, 규정대로. 장애물부터 시작.')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--model', default='small')
    ap.add_argument('--device', default='cpu')
    a = ap.parse_args()
    t = time.time()
    model = WhisperModel(a.model, device=a.device, compute_type='int8' if a.device == 'cpu' else 'float16')
    print(f'[stt] 모델 {a.model} ({a.device}) 올림 {time.time() - t:.1f} s — 포트 {a.port}', flush=True)

    class H(BaseHTTPRequestHandler):
        def reply(self, obj, code=200):
            b = json.dumps(obj, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            self.reply({'ok': True, 'model': a.model, 'device': a.device})

        def do_POST(self):
            n = int(self.headers.get('Content-Length', 0))
            wav = self.rfile.read(n)
            t0 = time.time()
            try:
                segs, info = model.transcribe(io.BytesIO(wav), language='ko', beam_size=5,
                                              initial_prompt=HINT, vad_filter=False)
                segs = list(segs)
                r = {'text': ' '.join(s.text.strip() for s in segs).strip(),
                     'logp': round(min((s.avg_logprob for s in segs), default=-9.0), 3),
                     'nospeech': round(max((s.no_speech_prob for s in segs), default=1.0), 3),
                     'dur': round(info.duration, 2), 'sec': round(time.time() - t0, 2), 'model': a.model}
            except Exception as e:  # 깨진 wav 등 — 빈 글로 돌려줘 tp_voice 가 '못 알아들음' 으로 처리
                r = {'text': '', 'logp': -9.0, 'nospeech': 1.0, 'dur': 0, 'sec': round(time.time() - t0, 2),
                     'model': a.model, 'error': str(e)}
            print(f"[stt] {r['sec']:.2f} s  logp {r['logp']}  nospeech {r['nospeech']}  | {r['text']}", flush=True)
            self.reply(r)

        def log_message(self, *args):
            pass

    ThreadingHTTPServer(('0.0.0.0', a.port), H).serve_forever()


if __name__ == '__main__':
    main()
