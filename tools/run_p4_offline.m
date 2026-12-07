% P4 오프라인 — 모델 다시 만들고, 지정 베이 2 (가운데) · 3 (동쪽) 으로 위치제어 도킹 기준선 확인 (RL 없음)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
tp_params;
build_tp_lecture;
root = fileparts(fileparts(which("tp_params"))); cd(root);   % 빌더가 작업공간을 비우므로 다시 구함
S2 = tp_run('offline', 500);
S3 = tp_run('offline', 500, struct('dock_bay', 3, 'dock_color', '빨강', 'dock_shape', '삼각형'), 'bay3');
fprintf('\n===== P4 오프라인 =====\n');
fprintf('  베이 2  선택 %d %d  게이트 %s  탐색 %s\n', S2.bay_sel, S2.bay_ok, mat2str(S2.gate_ok), mat2str(S2.search_ok));
fprintf('  베이 3  선택 %d %d  게이트 %s  탐색 %s\n', S3.bay_sel, S3.bay_ok, mat2str(S3.gate_ok), mat2str(S3.search_ok));
