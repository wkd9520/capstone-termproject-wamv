% P4 VRX — 게이트(RL) → WP1 → 도킹(RL) → 탈출까지. 지정 표식은 바깥 dock_run = {베이, 색, 모양} (없으면 동쪽 빨강 삼각형)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('dock_run', 'var'), dock_run = {3, '빨강', '삼각형'}; end
if ~exist('T_run', 'var'), T_run = 150; end
if ~exist('rl_use_run', 'var'), rl_use_run = [1 1]; end
S = tp_run('vrx', T_run, struct('rl_mode', 2, 'rl_use', rl_use_run, 'dock_bay', dock_run{1}, 'dock_color', dock_run{2}, ...
           'dock_shape', dock_run{3}), sprintf('dock%d', dock_run{1}));
