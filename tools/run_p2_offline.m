% P2 오프라인 확인 — 모델을 새로 만들고 (1) 정상 (2) 표 값을 일부러 반대로 둔 채 돌린다.
%   (2) 에서도 3 색이 규정 방향으로 돌면 선회 방향을 표가 아니라 카메라(SimCam) 판정이 정한 것이다.
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
tp_params;
build_tp_lecture;
cd(root);
S1 = tp_run('offline', 500);
S2 = tp_run('offline', 500, struct('search_dir', [-1 -1 1]), 'wrongtable');
fprintf('\n===== P2 오프라인 요약 =====\n');
fprintf('  정상        탐색 %s  카메라 색 %s  바퀴 %s\n', mat2str(S1.search_ok), mat2str(S1.cam_ok), mat2str(round(S1.search_turns, 2)));
fprintf('  표 반대     탐색 %s  카메라 색 %s  바퀴 %s\n', mat2str(S2.search_ok), mat2str(S2.cam_ok), mat2str(round(S2.search_turns, 2)));
