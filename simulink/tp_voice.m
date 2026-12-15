function varargout = tp_voice(cmd, varargin)
% TP_VOICE  가산 F3 음성 명령 — 'TP 음성' 창 (누르고 말하기). 타자 · 버튼 대신 말로:
%
%   >> tp_voice              창을 연다 (모델 TP_vrx). VOICE=1 bash run_all.sh 로 음성 인식 서버를 띄워 둘 것
%   >> tp_voice('open', mdl) 다른 모델로
%   >> R = tp_voice('file', wav)   wav 하나를 인식 · 판정만 (동작 안 함) — 비교표 평가용
%   >> R = tp_voice('say', wav [, mdl [, play]])   녹음 대신 wav (TTS) 를 넣고 버튼과 똑같이 인식 → 판정 → 동작 → 로그
%                                  — 가제보 시험용 (사람 목소리 대신 가짜 목소리). play = true 면 스피커로도 틂
%
%   말          판정 (tp_voice_intent)   하는 일 (Simulink 버튼과 같은 길)
%   "시작"      start                    실행 (재생 버튼) · 비상정지 (일시정지) 중이면 아무것도 안 함 — "중단" 뒤 처음부터
%   "중단"      stop                     정지 (정지 버튼) → StopFcn tp_stop 이 추력 0
%   "비상정지"  estop                    일시정지 → PauseFcn tp_zero_thrust 가 추력 0 을 일시정지 내내 (배가 이전 명령으로 안 감)
%   임무 지시   mission                  설정 블록 'LLM 임무 지시' 칸에 넣고 켬 → 실행 때 F1 LLM 이 해석 (출발 전만)
%   그 밖       reject                   아무것도 안 함 — "다시 말해 주세요" (확신 낮아도 멈춤 말이면 멈춤)
%
%   음성 인식: WSL tools/ai/stt_server.py (faster-whisper, 로컬) — 주소 TP_STT_URL (기본 http://127.0.0.1:8765)
%   로그: results/f3_runs/voice.jsonl (시각 · 상태 · 글 · 확신 · 판정 · 동작 · 지연) + wav/ (들은 소리)
if nargin < 1, cmd = 'open'; end
switch cmd
    case 'open'
        mdl = 'TP_vrx';
        if ~isempty(varargin), mdl = char(varargin{1}); end
        openWindow(mdl);
    case 'file'
        varargout{1} = recognizeFile(char(varargin{1}));
    case 'say'
        mdl = 'TP_vrx';  play = false;
        if numel(varargin) >= 2 && ~isempty(varargin{2}), mdl = char(varargin{2}); end
        if numel(varargin) >= 3, play = logical(varargin{3}); end
        varargout{1} = sayFile(char(varargin{1}), mdl, play);
    otherwise
        error('tp:voice', '모르는 명령: %s', cmd);
end
end

% ---------------------------------------------------------------- 창
function openWindow(mdl)
old = findall(groot, 'Type', 'figure', 'Name', 'TP 음성');
if ~isempty(old), figure(old(1)); return, end
f = uifigure('Name', 'TP 음성', 'Position', [60 80 460 420]);
g = uigridlayout(f, [7 1], 'RowHeight', {28, 90, 26, 26, 26, 26, '1x'}, 'Padding', 10, 'RowSpacing', 6);
S.mdl = mdl;  S.rec = [];
S.lb_state = uilabel(g, 'Text', '', 'FontWeight', 'bold');
S.btn = uibutton(g, 'state', 'Text', '🎤  누르고 말하기  (다 말하면 한 번 더)', 'FontSize', 18, ...
                 'BackgroundColor', [0.85 0.92 1.0]);
S.lb_text   = uilabel(g, 'Text', '들은 말: —', 'FontSize', 14);
S.lb_conf   = uilabel(g, 'Text', '확신: —');
S.lb_intent = uilabel(g, 'Text', '판정: —', 'FontWeight', 'bold');
S.lb_act    = uilabel(g, 'Text', '동작: —');
S.hist      = uitextarea(g, 'Editable', 'off', 'FontSize', 11, 'Value', {''});
S.tmr = timer('Name', 'tp_voice_rec', 'StartDelay', 10, 'TimerFcn', @(~, ~) autoStop(f));   % 10 s 넘게 누르면 끊음
S.st = timer('Name', 'tp_voice_state', 'Period', 1, 'ExecutionMode', 'fixedSpacing', ...
             'TimerFcn', @(~, ~) showState(f));
f.UserData = S;
S.btn.ValueChangedFcn = @(b, ~) onButton(f, b.Value);
f.CloseRequestFcn = @(~, ~) closeWindow(f);
start(S.st);
showState(f);
end

function closeWindow(f)
S = f.UserData;
try, stop(S.tmr); delete(S.tmr); catch, end
try, stop(S.st);  delete(S.st);  catch, end
try, if ~isempty(S.rec), stop(S.rec); end, catch, end
delete(f);
end

function showState(f)
if ~isvalid(f), return, end
S = f.UserData;
if bdIsLoaded(S.mdl)
    st = get_param(S.mdl, 'SimulationStatus');
else
    st = '모델 안 열림';
end
ok = sttHealth();
S.lb_state.Text = sprintf('모델 %s — %s   ·   음성 인식 서버 %s', S.mdl, korStatus(st), tern(ok, '켜짐', '없음 (VOICE=1 bash run_all.sh)'));
S.lb_state.FontColor = tern(ok, [0 0.4 0], [0.75 0 0]);
end

function onButton(f, on)
S = f.UserData;
if on                                   % 녹음 시작
    S.rec = audiorecorder(16000, 16, 1);
    record(S.rec);
    S.btn.Text = '🔴  듣는 중 …  (다 말하면 누르기)';
    S.btn.BackgroundColor = [1 0.85 0.85];
    f.UserData = S;
    stop(S.tmr);  start(S.tmr);
    return
end
stop(S.tmr);                            % 녹음 끝 → 인식 → 판정 → 동작
t_rel = tic;
stop(S.rec);
y = getaudiodata(S.rec, 'int16');
S.btn.Text = '⏳  알아듣는 중 …';  S.btn.BackgroundColor = [1 0.95 0.8];  drawnow;
R = recognizeAudio(y);
R.status = statusOf(S.mdl);
[R.action, R.action_ok] = act(S.mdl, R);
R.latency = toc(t_rel);                 % 버튼 뗀 뒤 → 명령 내릴 때까지
logRecord(R, y);
S.lb_text.Text   = ['들은 말: ' tern(isempty(R.text), '(없음)', R.text)];
S.lb_conf.Text   = sprintf('확신: logp %.2f · 잡음 %.2f · 인식 %.2f s · 전체 %.2f s', R.logp, R.nospeech, R.stt_sec, R.latency);
S.lb_intent.Text = sprintf('판정: %s  (%s)', korIntent(R.intent), R.why);
S.lb_act.Text    = ['동작: ' R.action];
S.lb_intent.FontColor = tern(strcmp(R.intent, 'reject'), [0.75 0 0], [0 0 0.6]);
S.hist.Value = [{sprintf('%s  %s → %s · %s', char(datetime('now', 'Format', 'HH:mm:ss')), R.text, korIntent(R.intent), R.action)}; S.hist.Value(:)];
S.btn.Text = '🎤  누르고 말하기  (다 말하면 한 번 더)';  S.btn.BackgroundColor = [0.85 0.92 1.0];
f.UserData = S;
showState(f);
end

function autoStop(f)
if isvalid(f) && f.UserData.btn.Value
    f.UserData.btn.Value = false;
    onButton(f, false);
end
end

% ---------------------------------------------------------------- 인식 · 판정
function R = sayFile(wav, mdl, play)
%  버튼을 뗀 뒤 (onButton 의 녹음 끝 이후) 와 같은 길 — 녹음된 소리 대신 wav
[y, fs] = audioread(wav, 'native');
if fs ~= 16000 || size(y, 2) > 1
    y = int16(resample(double(y(:, 1)), 16000, fs));
end
if play, sound(double(y) / 32768, 16000); end
t_rel = tic;
R = recognizeAudio(y);
R.status = statusOf(mdl);
[R.action, R.action_ok] = act(mdl, R);
R.latency = toc(t_rel);
R.source = wav;
logRecord(R, y);
fprintf('[음성] %s  들은 말 "%s" → %s (%s) → %s  [%s, %.2f s]\n', char(datetime('now', 'Format', 'HH:mm:ss')), ...
        R.text, korIntent(R.intent), R.why, R.action, korStatus(R.status), R.latency);
end

function R = recognizeFile(wav)
[y, fs] = audioread(wav, 'native');
if fs ~= 16000 || size(y, 2) > 1
    y = int16(resample(double(y(:, 1)), 16000, fs));
end
R = recognizeAudio(y);
end

function R = recognizeAudio(y)
R = struct('text', '', 'logp', -9, 'nospeech', 1, 'dur', numel(y) / 16000, 'stt_sec', 0, 'stt_error', '');
tmp = [tempname '.wav'];
audiowrite(tmp, y, 16000);
fid = fopen(tmp, 'r');  b = fread(fid, inf, '*uint8');  fclose(fid);  delete(tmp);
try
    %  webwrite 는 숫자 배열을 octet-stream 으로 못 보낸다 (2026-12-13 확인) → matlab.net.http 로 wav 바이트를 그대로
    req = matlab.net.http.RequestMessage('POST', ...
          matlab.net.http.HeaderField('Content-Type', 'application/octet-stream'), ...
          matlab.net.http.MessageBody(b));
    rsp = req.send(matlab.net.URI([sttUrl() '/stt']), ...
          matlab.net.http.HTTPOptions('ConnectTimeout', 5, 'ResponseTimeout', 20));
    J = rsp.Body.Data;
    if ischar(J) || isstring(J), J = jsondecode(char(J)); end
    R.text = strtrim(char(J.text));  R.logp = J.logp;  R.nospeech = J.nospeech;  R.stt_sec = J.sec;
catch e
    R.stt_error = e.message;          % 서버 없음 · 늦음 → 빈 글 → reject (아무것도 안 함)
end
[R.intent, R.why] = tp_voice_intent(R.text, R.logp, R.nospeech);
if ~isempty(R.stt_error), R.why = ['음성 인식 서버 오류 — ' R.why]; end
end

% ---------------------------------------------------------------- 동작 (Simulink 버튼과 같은 길)
function [a, ok] = act(mdl, R)
ok = false;
st = R.status;
switch R.intent
    case 'start'
        if ~bdIsLoaded(mdl), open_system(mdl); st = 'stopped'; end
        switch st
            case 'stopped', set_param(mdl, 'SimulationCommand', 'start');     a = '실행 (재생 버튼)';  ok = true;
            case 'paused'
                %  비상정지 = 그 판 끝 — 말로는 이어가지 않는다 (2026-12-15 사용자 결정). 가제보 두 판에서 게이트 한가운데
                %  비상정지 → "계속" 이 부표에 닿음 (약 1 s) · 0.11 m 까지 붙음. 주행 중 사람 개입은 어차피 그 판 실격.
                %  "스톱" 이 "시작" 으로 잘못 들려도 배가 다시 가지 않는다. 다시 하려면 "중단" → 처음부터 "시작"
                a = '비상정지 중 — 이어가지 않음. "중단" 으로 끝낸 뒤 처음부터 "시작" (그대로 멈춤)';
            otherwise,      a = sprintf('이미 %s — 그대로', korStatus(st));
        end
    case 'stop'
        if any(strcmp(st, {'running', 'paused', 'initializing'}))
            set_param(mdl, 'SimulationCommand', 'stop');  a = '정지 (정지 버튼) → 추력 0';  ok = true;
        else
            a = '실행 중이 아님 — 그대로';
        end
    case 'estop'
        if strcmp(st, 'running')
            set_param(mdl, 'SimulationCommand', 'pause');  a = '비상정지 — 일시정지 → 추력 0';  ok = true;
        elseif strcmp(st, 'paused')
            a = '이미 일시정지 — 그대로';
        else
            a = '실행 중이 아님 — 그대로';
        end
    case 'mission'
        if ~bdIsLoaded(mdl), open_system(mdl); st = 'stopped'; end
        if strcmp(st, 'stopped')
            set_param([mdl '/설정'], 'llm_on', 'on', 'llm_text', R.text);
            a = '설정 블록 LLM 칸에 넣음 — "시작" 하면 LLM 이 해석';  ok = true;
        else
            a = '주행 중에는 임무를 안 바꿈 (출발 전만) — 그대로';
        end
    otherwise
        a = '아무것도 안 함 — 다시 말해 주세요';
end
end

% ---------------------------------------------------------------- 로그
function logRecord(R, y)
d = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results', 'f3_runs');
if ~isfolder(fullfile(d, 'wav')), mkdir(fullfile(d, 'wav')); end
now_ = datetime('now');
stamp = char(now_, 'yyyyMMdd_HHmmss_SSS');
audiowrite(fullfile(d, 'wav', [stamp '.wav']), y, 16000);
L = struct('time', char(now_, 'yyyy-MM-dd HH:mm:ss.SSS'), 'wav', ['wav/' stamp '.wav'], 'status', R.status, ...
           'text', R.text, 'logp', R.logp, 'nospeech', R.nospeech, 'dur', R.dur, 'stt_sec', R.stt_sec, ...
           'intent', R.intent, 'why', R.why, 'action', R.action, 'action_ok', R.action_ok, ...
           'latency', R.latency, 'stt_error', R.stt_error);
fid = fopen(fullfile(d, 'voice.jsonl'), 'a', 'n', 'UTF-8');
fprintf(fid, '%s\n', jsonencode(L));
fclose(fid);
end

% ---------------------------------------------------------------- 도움
function u = sttUrl()
u = getenv('TP_STT_URL');
if isempty(u), u = 'http://127.0.0.1:8765'; end
end

function ok = sttHealth()
try
    J = webread([sttUrl() '/health'], weboptions('Timeout', 1));
    ok = isfield(J, 'ok') && J.ok;
catch
    ok = false;
end
end

function st = statusOf(mdl)
if bdIsLoaded(mdl), st = get_param(mdl, 'SimulationStatus'); else, st = 'stopped'; end
end

function s = korStatus(st)
switch st
    case 'stopped', s = '멈춤';
    case 'running', s = '실행 중';
    case 'paused',  s = '일시정지';
    case {'initializing', 'updating', 'compiled'}, s = '준비 중';
    otherwise, s = st;
end
end

function s = korIntent(i)
k = {'start', '시작'; 'stop', '중단'; 'estop', '비상정지'; 'mission', '임무 지시'; 'reject', '못 알아들음'};
s = k{strcmp(k(:, 1), i), 2};
end

function v = tern(c, a, b)
if c, v = a; else, v = b; end
end
