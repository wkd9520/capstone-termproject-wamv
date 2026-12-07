% P6 2단계 — 오프라인 확인: 시작 구간 2 (장애물부터, 지금은 지그재그 LOS) · 시작 구간 1 (회귀)
%   p6_build = 1 이면 먼저 모델을 새로 만든다 (build_tp_lecture)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('p6_build', 'var'), p6_build = 1; end
if p6_build
    tp_params;
    build_tp_lecture;
    root = fileparts(fileparts(mfilename('fullpath')));  cd(root);   % tp_params 가 base 변수를 지운다
end
S2 = tp_run('offline', 220, struct('start_seg', 2), 'seg2');
names = evalin('base', 'mode_name');
fprintf('\n===== 장애물부터 (오프라인) =====\n  모드 처음 시각:');
for k = find(~isnan(S2.mode_t)), fprintf(' %s %.1f', names{k}, S2.mode_t(k)); end
fprintf('\n  WP2 위치유지 %.1f s · 종료 게이트 %.1f s · 경계 %d · 장애물 여유 %.2f m · 끝남 %d\n', ...
        S2.hold_t(2), S2.t_exit, S2.boundary_ok, S2.obs_clear, S2.finished);
S1 = tp_run('offline', 500, struct(), 'seg1');
fprintf('\n===== 처음부터 (회귀) =====\n  게이트 %s  탐색 %s  도킹 %d  WP1 %.1f  WP2 %.1f  종료 %.1f  끝남 %d  장애물 여유 %.2f\n', ...
        mat2str(S1.gate_ok), mat2str(S1.search_ok), S1.dock_in, S1.hold_t(1), S1.hold_t(2), S1.t_exit, S1.finished, S1.obs_clear);
