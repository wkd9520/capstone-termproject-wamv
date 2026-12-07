% P6 — 가제보 한 판 (기본 장애물부터 start_seg 2). tools/p6_seg.sh 가 p6_T · p6_ovr 를 깔고 부른다
%   처음부터 전 구간: p6_ovr = struct('start_seg', 1)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('p6_T', 'var'), p6_T = 200; end
if ~exist('p6_ovr', 'var'), p6_ovr = struct(); end
ovr = p6_ovr;  ovr.vrx_teleport = 1;
if ~isfield(ovr, 'start_seg'), ovr.start_seg = 2; end
S = tp_run('vrx', p6_T, ovr, sprintf('seg%d', ovr.start_seg));
names = evalin('base', 'mode_name');
fprintf('\n===== %s (가제보) =====\n  모드 처음 시각:', evalin('base', sprintf('seg_txt{%d}', ovr.start_seg)));
for k = find(~isnan(S.mode_t)), fprintf(' %s %.1f', names{k}, S.mode_t(k)); end
fprintf('\n  WP2 위치유지 %.1f s · 종료 게이트 %.1f s · 경계 %d · 장애물 여유 %.2f m · 회피기 %.0f %% · 끝남 %d · k %.3f\n', ...
        S.hold_t(2), S.t_exit, S.boundary_ok, S.obs_clear, S.oa_used, S.finished, S.k_sync);
if ovr.start_seg == 1
    fprintf('  게이트 %d/6 · WP1 %.1f s · 도킹 %d (베이 %d 확정, 여유 %.2f m) · 탐색 %s · 부표 여유 게이트 %.2f / WP %.2f / 탐색 %.2f / 진입·종료 %.2f m\n', ...
            S.gate_n, S.hold_t(1), S.dock_in, S.bay_sel, S.dock_margin, mat2str(S.search_ok), ...
            S.clear.g1, S.clear.g2, S.clear.g3, S.clear.g4);
end
