% 게이트 순수 RL 여러 판 — Gazebo · MATLAB 은 한 번만 띄우고, 판 사이에 배를 출발선으로 순간이동
%   n_run_gate (없으면 3), 게이트만이라 70 s. 순간이동은 시험 편의 — 채점 주행은 출발선에서 한 번에 간다
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('n_run_gate', 'var'), n_run_gate = 3; end
R = cell(n_run_gate, 1);
for n = 1:n_run_gate
    if n > 1
        [~, o] = tp_wsl('env MARK=/tmp/tp_teleport_marks.txt bash ~/tp_tools/teleport_start.sh');
        fprintf('\n===== 판 %d — %s', n, o);
    else
        fprintf('\n===== 판 1\n');
    end
    R{n} = tp_run('vrx', 70, struct('rl_mode', 2, 'vrx_teleport', 0), sprintf('gate%d', n));   % 순간이동은 위에서 (시각 기록)
end
fprintf('\n===== 요약\n');
for n = 1:n_run_gate
    fprintf('  판 %d  게이트 %s\n', n, mat2str(R{n}.gate_ok));
end
