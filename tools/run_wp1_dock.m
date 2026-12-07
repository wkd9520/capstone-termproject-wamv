% WP1 에서 바로 RL 도킹 — 가제보 베이 1 · 2 · 3 한 판씩 (2026-11-30)
%   Gazebo · MATLAB 은 한 번만 띄우고 판 사이에 출발선으로 순간이동. 140 s (DockExit 까지)
%   도킹을 보려는 시험이라 게이트는 설정 블록의 "RL 게이트" 를 끈 값 (LOS) 으로 돈다 — 게이트 설계는 그대로 (순수 RL)
%   wp1_bays (없으면 [1 2 3]), wp1_gate_rl (없으면 0)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('wp1_bays', 'var'), wp1_bays = [1 2 3]; end
if ~exist('wp1_gate_rl', 'var'), wp1_gate_rl = 0; end
R = cell(numel(wp1_bays), 1);
for n = 1:numel(wp1_bays)
    if n > 1
        [~, o] = tp_wsl('env MARK=/tmp/tp_teleport_marks.txt bash ~/tp_tools/teleport_start.sh');
        fprintf('\n===== 판 %d (베이 %d) — %s', n, wp1_bays(n), o);
    else
        fprintf('\n===== 판 1 (베이 %d)\n', wp1_bays(n));
    end
    ovr = struct('rl_mode', 2, 'rl_use', [wp1_gate_rl 1], 'rl_dock_from', 2, 'dock_bay', wp1_bays(n), 'vrx_teleport', 0);
    R{n} = tp_run('vrx', 140, ovr, sprintf('wp1dock_b%d', wp1_bays(n)));
end
fprintf('\n===== 요약\n');
for n = 1:numel(wp1_bays)
    S = R{n};
    if ~isfield(S, 'rl_dock_used'), S.rl_dock_used = NaN; end   % Dock 에 못 들어간 판 (tp_eval 이 안 채움)
    if ~isfield(S, 'rl_guard'), S.rl_guard = NaN; end
    if ~isfield(S, 'dock_time'), S.dock_time = NaN; end          % 베이에 못 들어간 판
    fprintf('  판 %d  베이 %d  확정 %d  도킹 %d (%.1f s, 여유 %.2f m)  RL 도킹 %.0f %%  감시 %d  k %.3f\n', n, wp1_bays(n), ...
            S.bay_sel, S.dock_in, S.dock_time, S.dock_margin, S.rl_dock_used, S.rl_guard, S.k_sync);
end
