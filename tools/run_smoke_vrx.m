% 진단용 — TP_vrx 를 10 s 만 돌려 구독 블록 · 버스 오류가 나는지 본다 (RL 끔)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
S = tp_run('vrx', 10, struct('rl_mode', 0), 'smoke');
