% P3 — 모델을 새로 만들고 오프라인 회귀 확인 (RL 없음 → P2 와 같은 결과여야 함)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
tp_params;
build_tp_lecture;
cd(root);
S = tp_run('offline', 500);
fprintf('\n===== P3 오프라인 회귀 =====\n  게이트 %s  탐색 %s  RL 사용 %.0f %%\n', ...
        mat2str(S.gate_ok), mat2str(S.search_ok), S.rl_used);
