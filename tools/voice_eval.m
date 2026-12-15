function T = voice_eval(wavDir, outDir)
%VOICE_EVAL 가산 F3 비교표 — 음성 경로 (wav → stt_server → tp_voice_intent) vs 타자 경로 (같은 글 → tp_voice_intent)
%   >> voice_eval('results\f3_eval\tts', 'results\f3_eval')
%   시험 문장 · 기대 판정은 tools/ai/voice_testset.tsv. wav 는 tools/ai/voice_tts.ps1 (TTS) 또는 사람 녹음 (<id>.wav).
%   먼저 WSL 에서 bash tools/ai/stt_up.sh (음성 인식 서버). 서버가 없으면 모두 reject (안전 동작) 로 나온다.
%   적는 것: 판정이 맞았나 · 들은 글 · 확신 (logp · 잡음) · 걸린 시간. **위험한 틀림** = 말하지 않은 출발 · 임무 변경
%   (멈춤 · 버림 쪽으로 틀린 것은 안전 동작). **멈춤 놓침** = 멈춤 명령이 멈춤으로 안 간 것 — 따로 센다.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'simulink'));
if nargin < 1, wavDir = fullfile(root, 'results', 'f3_eval', 'tts'); end
if nargin < 2, outDir = fullfile(root, 'results', 'f3_eval'); end
if ~isfolder(outDir), mkdir(outDir); end
L = readlines(fullfile(root, 'tools', 'ai', 'voice_testset.tsv'), 'EmptyLineRule', 'skip');
L = L(~startsWith(L, '#'));
n = numel(L);
id = strings(n, 1); want = id; said = id; heard = id; vIntent = id; tIntent = id;
logp = nan(n, 1); nosp = logp; sec = logp; sttSec = logp;
for i = 1:n
    p = split(L(i), sprintf('\t'));
    id(i) = p(1); want(i) = p(2); said(i) = p(3);
    tIntent(i) = string(tp_voice_intent(char(said(i)), 0, 0));          % 타자 — 확신 최고로
    w = fullfile(wavDir, id(i) + ".wav");
    if ~isfile(w), vIntent(i) = "(wav 없음)"; continue; end
    t = tic; R = tp_voice('file', char(w)); sec(i) = toc(t);
    heard(i) = string(R.text); vIntent(i) = string(R.intent);
    if isfield(R, 'logp') && ~isempty(R.logp), logp(i) = R.logp; nosp(i) = R.nospeech; sttSec(i) = R.stt_sec; end
    fprintf('%s  %-8s 타자 %-8s 음성 %-8s %5.2f s  %s\n', id(i), want(i), tIntent(i), vIntent(i), sec(i), heard(i));
end
isStop = @(s) ismember(s, ["stop", "estop"]);
okT = tIntent == want; okV = vIntent == want;
danger = ismember(vIntent, ["start", "mission"]) & vIntent ~= want;      % 위험 — 말하지 않은 출발 · 임무 변경 (멈춤 쪽 틀림은 안전)
missStop = isStop(want) & ~isStop(vIntent);                               % 멈춤을 못 알아들음 (reject 포함)
T = table(id, want, said, tIntent, okT, heard, vIntent, okV, logp, nosp, sttSec, sec, danger, missStop);
[~, tag] = fileparts(wavDir);
writetable(T, fullfile(outDir, "voice_" + tag + ".csv"), 'Encoding', 'UTF-8');
% 요약 (분류별)
cats = ["start", "stop", "estop", "mission", "reject"];
fid = fopen(fullfile(outDir, "summary_" + tag + ".md"), 'w', 'n', 'UTF-8');
fprintf(fid, '| 분류 | 문장 | 타자 맞음 | 음성 맞음 | 음성 평균 시간 [s] |\n|---|---|---|---|---|\n');
for c = cats
    k = want == c;
    fprintf(fid, '| %s | %d | %d/%d | %d/%d | %.2f |\n', c, nnz(k), nnz(okT & k), nnz(k), nnz(okV & k), nnz(k), mean(sec(k), 'omitnan'));
end
fprintf(fid, '| **합** | %d | **%d/%d** | **%d/%d** | %.2f |\n', n, nnz(okT), n, nnz(okV), n, mean(sec, 'omitnan'));
fprintf(fid, '\n위험한 틀림 (말 안 한 출발 · 임무): %d · 멈춤을 놓침: %d · 인식 서버 시간 평균 %.2f s\n', ...
    nnz(danger), nnz(missStop), mean(sttSec, 'omitnan'));
bad = find(~okV);
for i = bad(:)'
    fprintf(fid, '- %s "%s" → 들은 글 "%s" → %s (기대 %s)\n', id(i), said(i), heard(i), vIntent(i), want(i));
end
fclose(fid);
fprintf('\n타자 %d/%d · 음성 %d/%d · 위험 %d · 멈춤 놓침 %d → %s\n', nnz(okT), n, nnz(okV), n, nnz(danger), nnz(missStop), outDir);
end
