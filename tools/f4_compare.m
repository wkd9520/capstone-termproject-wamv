% F4_COMPARE  가산 F4 — RL 대 고전 제어 비교 한 판 (tools/f4_compare.sh 가 판마다 가제보를 새로 띄워 부른다)
%
%   RL    게이트 = GateNavigation.onnx · 도킹 = UGVDocking.onnx (지령만 냄, PID · 배분은 Simulink) — 최종 설정
%   고전  게이트 = LOS 경로 추종 · 도킹 = 위치 P 제어 (설정 블록 'RL 게이트' · 'RL 도킹' 끔) — 나머지는 같음
%   출발선 → 게이트 6 쌍 → WP1 위치유지 → 도킹 → 탈출 (F4_T 초)
%
%   환경변수  F4_CFG = RL | CL,  F4_N = 판 번호,  F4_T = 시간 [s] (기본 180)
%   결과      docs/f4/compare_runs.csv 에 한 줄 더함 (접촉 = 이 가제보 세션의 contacts.csv 전체, 판마다 새 세션)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
run(fullfile(root, 'setup.m'));
cfgName = getenv('F4_CFG');  n = str2double(getenv('F4_N'));  T = str2double(getenv('F4_T'));
if isempty(cfgName), cfgName = 'RL'; end
if isnan(n), n = 1; end
if isnan(T), T = 180; end
use = double(strcmpi(cfgName, 'RL')) * [1 1];
ovr = struct('rl_use', use, 'gcs_on', 0, 'vrx_teleport', 1, 'start_seg', 1);
S = tp_run('vrx', T, ovr, sprintf('f4_%s%d', lower(cfgName), n));

%  접촉 — 이 세션의 기록 전부 (새 가제보라 이 판 것만), 상대별
[~, o] = tp_wsl('python3 ~/tp_tools/contacts_since.py 0');
tk = regexp(o, 'LINES (\d+)', 'tokens', 'once');
ncon = str2double(tk{1}) - 1;                         % 머리줄 빼고
objs = strtrim(regexprep(o, 'LINES \d+', ''));  objs = strjoin(strsplit(objs, newline), '; ');

Z = load([S.files '.mat']);  D = Z.D;  col = Z.col;  G = @(k) D(:, strcmp(col, k));
md = G('mode');
jg = md == 1;  jd = md == 4;
fld = @(f) ternary(isfield(S, f), @() S.(f), @() NaN);
r = table(string(cfgName), n, S.k_sync, S.gate_n, S.mode_t(2), S.clear.g1, mean(abs(S.gate_off)), ...
          100 * mean(G('rl_ok') > 0.5 & jg) / max(mean(jg), eps), ...
          rad2deg(sqrt(sum(G('r').^2 .* jg) / max(sum(jg), 1))), ...
          double(S.bay_ok && S.dock_in), fld('dock_time'), fld('dock_margin'), ...
          100 * mean(G('rl_ok') > 0.5 & jd) / max(mean(jd), eps), ncon, string(objs), ...
          'VariableNames', {'cfg', 'run', 'k', 'gate_n', 'gate_T', 'gate_clear', 'gate_off', 'gate_rl', ...
                            'gate_yawrate', 'dock_ok', 'dock_T', 'dock_margin', 'dock_rl', 'contacts', 'contact_objs'});
out = fullfile(root, 'docs', 'f4', 'compare_runs.csv');
if isfile(out)
    writetable([readtable(out, 'TextType', 'string', 'Delimiter', ','); r], out);
else
    writetable(r, out);
end
fprintf('F4 %s %d → k %.3f · 게이트 %d/6 %.1f s 여유 %.2f m · 도킹 %d %.1f s 여유 %.2f m · 접촉 %d (%s)\n', ...
        cfgName, n, r.k, r.gate_n, r.gate_T, r.gate_clear, r.dock_ok, r.dock_T, r.dock_margin, ncon, objs);

function v = ternary(c, a, b)
if c, v = a(); else, v = b(); end
end
