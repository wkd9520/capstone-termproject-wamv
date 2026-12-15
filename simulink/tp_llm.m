function [u, R] = tp_llm(u, text, bay_mark, model)
% TP_LLM  가산 F1 — 출발 전 자연어 임무 지시를 LLM (Gemini API) 으로 해석해 설정값에 얹는다.
%
%   [u, R] = tp_llm(u, text, bay_mark, model)      tp_params 가 llm_on 일 때 부른다 (주행 중에는 안 부름)
%     u        설정 구조체 (tp_user) — 지시에 있는 칸만 바뀐다
%     text     지시문 (설정 블록 'LLM 임무 지시문'), 예: '도킹은 빨간 세모 베이에. 탐색은 규정대로'
%     bay_mark 해양누리 도크의 베이별 표식 {색, 모양} (서 → 동)
%     model    Gemini 모델 이름 (tp_params llm_model) — '' 이면 tools/ai/gemini.py 기본 (GEMINI_MODEL)
%
%   바뀌는 것 (→ 어디로)
%     dock_color · dock_shape  → /tp/dock/target (표식 판정 노드가 찾을 표식) · DockSel 의 목표 베이
%     dock_bay                 → 그 표식이 이 월드의 어느 베이인지 (WP1 서는 쪽 · 베이 확정 전 기본값)
%     start_seg                → Stateflow 시작 구간 (1 출발선 · 2 장애물부터)
%     search_dir [빨강 초록 노랑] → SearchDir · LoiterPick · TurnCount 의 선회 방향 (+1 시계 · −1 반시계)
%       2026-12-08 사용자: 지시한 방향을 규정 5.2(6) 보다 우선 (프롬프트 v3). 다르면 경고 — 채점 방향 점수를 잃음
%     색이나 모양 하나만 지시하면, 이 월드에 그런 표식이 하나뿐일 때 나머지를 채움 ("도킹은 초록" → 초록 원형)
%   안전: LLM 이 없거나 · 늦거나 · 깨진 답이면 아무것도 안 바꾼다 (설정 블록 값 그대로) + 경고
%   로그: results/f1_runs/llm_mission.jsonl — 시각 · 지시문 · 시스템 프롬프트 · LLM 원출력 · 검사 뒤 값 · 실제로 쓴 값
%   2026-12-15 사용자: 로컬 Ollama (qwen2.5:7b) → Gemini API. 키 · 인터넷이 없거나 무료 한도를 넘으면 설정 블록 값 그대로
%   MATLAB system() 은 한글 인자를 못 넘기므로 지시문 · 결과를 임시 파일 (UTF-8) 로 주고받는다
R = struct('ok', false, 'applied', struct());
text = strtrim(char(text));
if isempty(text)
    warning('tp:llm', 'LLM 임무 지시가 켜졌지만 지시문이 비었다 — 설정 블록 값 그대로');
    return
end
tmp = tempname;  fin = [tmp '_llm_in.txt'];  fout = [tmp '_llm_out.json'];
fid = fopen(fin, 'w');  fwrite(fid, unicode2native(text, 'UTF-8'));  fclose(fid);
be = 'gemini';
if ~isempty(model), be = ['gemini:' char(model)]; end
cmd = sprintf('python3 ~/tp_tools/llm_mission.py --file %s --out %s --backend %s --prompt v3', ...
              wslpath(fin), wslpath(fout), be);
[st, o] = tp_wsl(cmd);
if st ~= 0 || ~isfile(fout)
    warning('tp:llm', ['LLM 해석을 못 했다 — 설정 블록 값 그대로.\n' ...
            '  AI=1 bash run_all.sh 로 띄웠는가 (~/tp_tools/llm_mission.py · Gemini 키 tools/ai/gemini.env)\n%s'], o);
    return
end
fid = fopen(fout, 'r');  raw = native2unicode(fread(fid, inf, '*uint8').', 'UTF-8');  fclose(fid);
delete(fin);  delete(fout);
J = jsondecode(raw);
R.ok = isempty(J.record.error);
A = struct();
c = J.dock_color;  s = J.dock_shape;
if xor(isempty(c), isempty(s))          % 색이나 모양 하나만 — 이 월드에 그런 표식이 하나뿐이면 나머지를 채움 (2026-12-08)
    if isempty(s), k = find(strcmp(bay_mark(:, 1), c)); else, k = find(strcmp(bay_mark(:, 2), s)); end
    if isscalar(k)
        c = bay_mark{k, 1};  s = bay_mark{k, 2};
    else
        warning('tp:llm', '도킹 표식이 %s 만 있고 이 월드에서 하나로 안 정해짐 — 설정 블록 값 그대로', [char(c) char(s)]);
        c = [];  s = [];
    end
end
if ~isempty(c) && ~isempty(s)
    A.dock_color = c;  A.dock_shape = s;
    k = find(strcmp(bay_mark(:, 1), c) & strcmp(bay_mark(:, 2), s), 1);
    if ~isempty(k)
        A.dock_bay = k;
    end
end
if isfield(J, 'search_dir_v') && ~isempty(J.search_dir_v)   % 지시한 선회 방향 [빨강 초록 노랑] — 규정과 달라도 지시 우선 (2026-12-08 사용자)
    A.search_dir = reshape(double(J.search_dir_v), 1, 3);
end
if ~isempty(J.start_seg)
    A.start_seg = J.start_seg;
end
for f = fieldnames(A).'
    u.(f{1}) = A.(f{1});
end
R.applied = A;
R.warnings = J.warnings;

%  화면
fprintf('\n[LLM 임무 지시 — 가산 F1]  %s  (%.2f s)\n  지시: %s\n', J.source, J.sec, text);
if isempty(fieldnames(A))
    fprintf('  → 바꾼 것 없음 (설정 블록 값 그대로)\n');
else
    s = '';
    if isfield(A, 'dock_color')
        s = sprintf('%s도킹 표식 %s %s', s, A.dock_color, A.dock_shape);
        if isfield(A, 'dock_bay'), s = sprintf('%s (베이 %d) ', s, A.dock_bay); else, s = [s ' (이 월드에 없는 표식 — 카메라가 찾음) ']; end
    end
    if isfield(A, 'search_dir')
        dn = {'반시계', '', '시계'};
        s = sprintf('%s선회 빨강 %s · 초록 %s · 노랑 %s ', s, dn{A.search_dir(1)+2}, dn{A.search_dir(2)+2}, dn{A.search_dir(3)+2});
        if ~isequal(A.search_dir, [1 1 -1])
            s = sprintf('%s(규정과 다름 — 지시 우선, 채점 방향 점수 잃음) ', s);
        end
    end
    if isfield(A, 'start_seg'), s = sprintf('%s시작 구간 %d', s, A.start_seg); end
    fprintf('  → %s\n', s);
end
for k = 1:numel(J.warnings)
    fprintf('  경고: %s\n', J.warnings{k});
end

%  로그 (F1 필수 — 프롬프트–출력)
rec = J.record;  rec.applied = A;
d = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results', 'f1_runs');
if ~isfolder(d), mkdir(d); end
fid = fopen(fullfile(d, 'llm_mission.jsonl'), 'a');
fwrite(fid, unicode2native([jsonencode(rec) newline], 'UTF-8'));
fclose(fid);
end

function p = wslpath(w)
%  C:\Users\...\x → /mnt/c/Users/.../x  (tempname 은 ASCII 경로)
p = ['/mnt/' lower(w(1)) strrep(w(3:end), '\', '/')];
end
