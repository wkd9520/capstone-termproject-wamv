% 연결부 조정 — 도킹만 RL (게이트는 LOS 로 빨리 지나감), dock_run = {베이, 색, 모양}, rl_lead_run (없으면 0)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('dock_run', 'var'), dock_run = {3, '빨강', '삼각형'}; end
if ~exist('rl_lead_run', 'var'), rl_lead_run = 0; end
S = tp_run('vrx', 200, struct('rl_mode', 2, 'rl_use', [0 1], 'rl_lead', rl_lead_run, 'dock_bay', dock_run{1}, ...
           'dock_color', dock_run{2}, 'dock_shape', dock_run{3}), sprintf('dock%d', dock_run{1}));
