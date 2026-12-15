function [intent, why] = tp_voice_intent(text, logp, nospeech)
% TP_VOICE_INTENT  가산 F3 — 알아들은 글을 명령 하나로 판정한다 (낱말 규칙, LLM 안 거침 — 비상정지가 늦으면 안 됨).
%
%   [intent, why] = tp_voice_intent(text, logp, nospeech)
%     text      음성 인식 글 (stt_server.py)
%     logp      구간 평균 로그확률의 최솟값 (0 이 최대, 낮을수록 불확실)
%     nospeech  말이 아닐 확률 (클수록 잡음)
%   intent
%     'estop'    비상정지 → 일시정지 + 추력 0      ("비상" · "정지" · "멈춰" · "스톱" · "세워")
%     'stop'     중단     → 정지 (판 끝, 추력 0)  ("중단" · "그만" · "종료" · "끝내")
%     'start'    시작     → 실행 (일시정지 중이면 이어가기)  ("시작" · "출발" · "계속" · "재개")
%     'mission'  임무 지시 → 설정 블록 LLM 칸 (출발 전만)     (도킹 · 베이 · 선회 · 탐색 · 색 · 모양 · 장애물 …)
%     'reject'   못 알아들음 · 확신 낮음 · 규칙에 없음 → 아무것도 안 함 (현재 상태 유지)
%
%   인식 실패 시 안전 동작 (요구조건 F3, 2026-12-12 사용자 결정)
%     확신이 낮으면 버린다 — 단 멈추라는 말 (estop · stop) 로 보이면 확신이 낮아도 멈춘다 (안전 쪽 편향)
%     멈춤 낱말이 임무 낱말보다 먼저 — "도킹 멈춰" 는 비상정지
LOGP_MIN = -1.0;        % 이보다 낮으면 불확실 (위스퍼 avg_logprob)
NOSP_MAX = 0.6;         % 이보다 크면 말이 아님
t = regexprep(char(text), '[\s\.\,\!\?~·]', '');     % 띄어쓰기 · 문장부호를 지우고 본다 ("비상 정지." → "비상정지")
if isempty(t)
    intent = 'reject';  why = '들린 말 없음';
    return
end
sure = logp > LOGP_MIN && nospeech < NOSP_MAX;
has = @(words) ~isempty(regexp(t, words, 'once'));
if has('비상')
    intent = 'estop';  why = '"비상"';
elseif has('중단|그만|종료|끝내|끝')
    intent = 'stop';   why = '"중단 · 그만 · 종료"';
elseif has('정지|멈춰|멈춤|멈추|스톱|stop|세워')
    intent = 'estop';  why = '"정지 · 멈춰"';
elseif ~sure
    intent = 'reject'; why = sprintf('확신 낮음 (logp %.2f, 잡음 %.2f)', logp, nospeech);
    return
elseif has('도킹|베이|선회|탐색|세모|삼각|네모|사각|동그라미|원형|원|빨간|빨강|초록|녹색|파란|파랑|노란|노랑|장애물|시계|규정')
    intent = 'mission'; why = '임무 낱말';
elseif has('시작|출발|계속|재개|가자')
    intent = 'start';  why = '"시작 · 출발 · 계속"';
else
    intent = 'reject'; why = '명령 낱말 없음';
end
if ~sure && any(strcmp(intent, {'estop', 'stop'}))
    why = [why sprintf(' — 확신 낮지만 멈춤 쪽 (logp %.2f, 잡음 %.2f)', logp, nospeech)];
end
end
