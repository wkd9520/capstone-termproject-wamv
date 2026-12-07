% 2026-12-02 사용자 고칠 점 셋 — 오프라인 확인 (선회 속력 turn_u · 도킹 탈출 뒤 제자리 좌현 선회 · 장애물 속력 avoid_u)
%   fx_build = 1 이면 먼저 모델을 새로 만든다. fx_ovr 로 설정을 덮는다 (예: struct('turn_u', 1.8))
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('fx_build', 'var'), fx_build = 1; end
if ~exist('fx_ovr', 'var'), fx_ovr = struct(); end
if fx_build
    tp_params;
    build_tp_lecture;
    root = fileparts(fileparts(mfilename('fullpath')));  cd(root);   % tp_params 가 base 변수를 지운다
end
S = tp_run('offline', 500, fx_ovr, 'fix1202');
names = evalin('base', 'mode_name');
fprintf('\n===== 처음부터 (오프라인) =====\n  모드 처음 시각:');
for k = find(~isnan(S.mode_t)), fprintf(' %s %.1f', names{k}, S.mode_t(k)); end
fprintf('\n  게이트 %s · 탐색 %s · 도킹 %d · WP1 %.1f · WP2 %.1f · 종료 %.1f · 끝남 %d · 장애물 여유 %.2f\n', ...
        mat2str(S.gate_ok), mat2str(S.search_ok), S.dock_in, S.hold_t(1), S.hold_t(2), S.t_exit, S.finished, S.obs_clear);
fprintf('  부표 여유 게이트 %.2f / WP %.2f / 탐색 %.2f / 진입·종료 %.2f m\n', S.clear.g1, S.clear.g2, S.clear.g3, S.clear.g4);
