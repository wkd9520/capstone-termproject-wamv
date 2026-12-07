% 게이트 옆미끄러짐 잡기 (gate_sway) 켬 · 끔 번갈아 — 순수 RL 게이트, 판마다 70 s (2026-11-30)
%   Gazebo · MATLAB 한 번, 판 사이 출발선 순간이동 (gate_teleport 와 같은 꼴)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('sway_seq', 'var'), sway_seq = [1 0 1 0 1 0]; end
R = cell(numel(sway_seq), 1);  V = zeros(numel(sway_seq), 4);  CT = strings(numel(sway_seq), 1);
cline = 0;
for n = 1:numel(sway_seq)
    if n > 1
        [~, o] = tp_wsl('env MARK=/tmp/tp_teleport_marks.txt bash ~/tp_tools/teleport_start.sh');
        fprintf('\n===== 판 %d (옆미끄러짐 잡기 %d) — %s', n, sway_seq(n), o);
    else
        fprintf('\n===== 판 1 (옆미끄러짐 잡기 %d)\n', sway_seq(n));
    end
    [~, o] = tp_wsl('python3 ~/tp_tools/contacts_since.py 0');
    tk = regexp(o, 'LINES (\d+)', 'tokens', 'once');
    if ~isempty(tk), cline = str2double(tk{1}); end   % 이 판 시작 전 줄 수 (순간이동 중 닿은 것은 빼고 센다)
    ovr = struct('rl_mode', 2, 'rl_use', [1 1], 'gate_sway', sway_seq(n), 'vrx_teleport', 0);
    S = tp_run('vrx', 70, ovr, sprintf('gsway%d_%d', sway_seq(n), n));
    R{n} = S;
    Z = load([S.files '.mat']);  D = Z.D;  col = Z.col;  G = @(c) D(:, strcmp(col, c));
    md = G('mode');  t = G('t');  v = G('v');  u = G('u');  FB = G('FB');
    j = md == 1 & t > 3 & abs(v) < 5;
    b = rad2deg(atan2(v(j), max(u(j), 0.2)));
    V(n, :) = [mean(abs(v(j))), prctile(abs(b), 90), max(abs(FB(j))), t(find(md == 1, 1, 'last'))];
    [~, o] = tp_wsl(sprintf('python3 ~/tp_tools/contacts_since.py %d', cline));
    L_ = strtrim(splitlines(string(o)));  L_ = L_(L_ ~= "" & ~startsWith(L_, "LINES"));
    if isempty(L_), CT(n) = "접촉 없음"; else, CT(n) = strjoin(L_, ", "); end
    fprintf('  이 판 접촉: %s\n', CT(n));
end
fprintf('\n===== 요약 (게이트 구간)\n');
for n = 1:numel(sway_seq)
    S = R{n};
    fprintf('  판 %d  잡기 %d  게이트 %d/6 %s  |v| %.3f m/s  미끄럼각 p90 %.1f°  |FB| 최대 %.0f N  게이트 끝 %.1f s  k %.3f  접촉 %s\n', ...
            n, sway_seq(n), sum(S.gate_ok), mat2str(round(S.gate_off, 2)), V(n, 1), V(n, 2), V(n, 3), V(n, 4), S.k_sync, CT(n));
end
