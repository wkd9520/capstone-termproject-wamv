% P3 VRX — 게이트 구간만 (T 초). rl_mode 는 바깥에서 rl_mode_run 으로 지정 (없으면 1 = 개루프)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('rl_mode_run', 'var'), rl_mode_run = 1; end
if ~exist('T_run', 'var'), T_run = 70; end
S = tp_run('vrx', T_run, struct('rl_mode', rl_mode_run), sprintf('rl%d', rl_mode_run));
