% 저장된 주행(.mat)을 지금의 tp_eval 로 다시 판정한다
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);  addpath(fullfile(root,'simulink'));  tp_params;
f = fullfile(root, 'results', 'TP_vrx_20261126_212855.mat');
L = load(f);
S = tp_eval(struct('tp_log', L.D), 'TP_vrx_reeval');
