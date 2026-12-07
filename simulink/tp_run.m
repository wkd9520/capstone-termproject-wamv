function S = tp_run(which, T, ovr, tag)
% TP_RUN  한 번 돌리고 판정까지 — 오프라인 또는 가제보.
%
%   >> S = tp_run('offline')        % 가제보 없이 (빨리 돈다, 페이싱 끔)
%   >> S = tp_run('vrx')            % 가제보를 새로 띄우고 배를 푼 뒤
%   >> S = tp_run('offline', 600)   % 정지 시간 지정
%   >> S = tp_run('offline', 60, struct('uref_tab', ...))   % 값 덮어쓰기 (튜닝용)
%
%   값의 차례: tp_params 기본값 → 모델 '설정' 블록 → ovr
%   재생 버튼으로 돌려도 된다 (InitFcn 이 같은 차례로 깔고, 끝나면 StopFcn 이 판정)
%
%   결과는 프로젝트 results/ 에 <모델>[_tag]_<시각>.{csv,png,mat}
if nargin < 1, which = 'offline'; end
if nargin < 3, ovr = struct(); end
if nargin < 4, tag = ''; end
root = fileparts(fileparts(mfilename('fullpath')));
m = ['TP_' lower(which)];
was_open = bdIsLoaded(m);                      % 사람이 열어 둔 모델이면 끝나고 닫지 않는다
load_system(fullfile(root, 'simulink', [m '.slx']));
u = tp_settings(m);                            % 모델 '설정' 블록 값 → 그 위에 ovr
f = fieldnames(ovr);
for k = 1:numel(f), u.(f{k}) = ovr.(f{k}); end
assignin('base', 'tp_user', u);
evalin('base', 'tp_params');
for k = 1:numel(f), assignin('base', f{k}, ovr.(f{k})); end   % tp_params 뒤쪽 값도 덮이게 한 번 더
setappdata(0, 'TP_skip_setup', true);          % InitFcn 이 설정을 다시 깔지 않게 (덮어쓴 값 유지)
cleanup = onCleanup(@() setappdata(0, 'TP_skip_setup', false));
if nargin < 2 || isempty(T), T = evalin('base', 'T_end'); end
in = Simulink.SimulationInput(m);
in = in.setModelParameter('StopTime', num2str(T));
if strcmpi(which, 'offline')
    in = in.setModelParameter('EnablePacing', 'off');
end
w = tic;
out = sim(in);
fprintf('[%s] 시뮬 %.0f s / 벽시계 %.0f s\n', m, T, toc(w));
lab = m;  if ~isempty(tag), lab = [m '_' tag]; end
S = tp_eval(out, lab, fullfile(root, 'results'));
S.wall = toc(w);
if evalin('base', 'exist(''TP_RTF'',''var'')') == 1 && strcmpi(which, 'vrx')
    S.RTF = evalin('base', 'TP_RTF');
end
if ~was_open
    close_system(m, 0);   % InitFcn 이 페이싱을 바꿔 둔 것을 저장하지 않는다
end
end
