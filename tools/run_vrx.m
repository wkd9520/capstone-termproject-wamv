root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root,'simulink'), fullfile(root,'simulink','base'));
S = tp_run('vrx', 700);
