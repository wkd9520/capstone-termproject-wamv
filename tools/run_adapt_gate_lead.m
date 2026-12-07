% 연결부 조정 — 게이트 순수 RL + RateToPsi 앞당김 (rl_lead_run 초, 바깥에서 지정 · 없으면 0.9)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('rl_lead_run', 'var'), rl_lead_run = 0.9; end
S = tp_run('vrx', 70, struct('rl_mode', 2, 'rl_lead', rl_lead_run), sprintf('lead%g', rl_lead_run));
