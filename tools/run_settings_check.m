% 설정 블록 확인 — 모델 다시 만들고 (1) tp_run 기본 (블록 베이 2) (2) 재생 버튼처럼 (블록에서 베이 3 · 300 s) 돌린다
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
tp_params;  do_build = ~exist('skip_build', 'var');
if do_build, build_tp_lecture; end
root = fileparts(fileparts(which("tp_params"))); cd(root);   % 빌더가 작업공간을 비우므로 다시 구함

%  (1) tp_run — 블록 기본값 (베이 2)
S2 = tp_run('offline', 500);
root = fileparts(fileparts(which("tp_params")));

%  (2) 재생 버튼과 같은 길 — SimulationCommand start → InitFcn (설정 블록 읽음) → StopFcn (타이머가 판정)
m = 'TP_offline';
open_system(fullfile(root, 'simulink', [m '.slx']));
set_param([m '/설정'], 'dock_bay', '3 동쪽 — 빨강 삼각형', 'T_end', '500');
set_param(m, 'EnablePacing', 'off');
evalin('base', 'clear S');
set_param(m, 'SimulationCommand', 'start');
w = tic;
while ~strcmp(get_param(m, 'SimulationStatus'), 'stopped') && toc(w) < 900
    pause(1);
end
for k = 1:40      % 타이머가 out 을 보고 판정할 때까지
    if evalin('base', 'exist(''S'',''var'')') == 1, break, end
    pause(0.5);
end
P = evalin('base', 'S');
fprintf('\n===== 설정 블록 확인 =====\n');
fprintf('  tp_run 기본      베이 선택 %d (맞음 %d)  게이트 %s  탐색 %s\n', S2.bay_sel, S2.bay_ok, mat2str(S2.gate_ok), mat2str(S2.search_ok));
fprintf('  재생 · 블록 베이 3  dock_bay %d %s %s  target %d  T_end %g  베이 선택 %d (맞음 %d)  게이트 %s  탐색 %s\n', ...
    evalin('base', 'dock_bay'), evalin('base', 'dock_color'), evalin('base', 'dock_shape'), ...
    evalin('base', 'dock_target'), evalin('base', 'T_end'), P.bay_sel, P.bay_ok, mat2str(P.gate_ok), mat2str(P.search_ok));
close_system(m, 0);
