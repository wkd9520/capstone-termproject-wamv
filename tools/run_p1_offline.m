root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root,'simulink'), fullfile(root,'simulink','base'));
tp_params;
build_tp_lecture;
cd(root);
S = tp_run('offline');
