function tp_init(mdl)
% TP_INIT  모델 InitFcn — 설정을 깔고, VRX 모델이면 도메인·토픽을 확인하고
%   (설정 블록에서 켰으면) 배를 출발선으로 순간이동한 뒤 RTF 를 재서 페이싱을 맞춘다.
%   TP_manual_init (강의자료) 의 VRX 확인 절차를 그대로 따른다. GCS 창도 여기서 세운다 (tp_gcs).
%   재생 버튼: tp_params 기본값 → 모델 '설정' 블록 (tp_settings) 차례로 깐다.
%   tp_run 으로 돌리면 tp_run 이 이미 깔았으므로 건너뛴다.
mdl = char(mdl);
if ~isequal(getappdata(0, 'TP_skip_setup'), true) || ...
        evalin('base', 'exist(''wp_xy'',''var'')') ~= 1
    assignin('base', 'tp_user', tp_settings(mdl));
    evalin('base', 'tp_params');
end
evalin('base', 'clear out');
tp_gcs('init', mdl);          % GCS 창 (설정 블록 'GCS 창' 이 켜져 있을 때) — 실행 전에 세워 두어 주행 중 부하를 줄임
if ~endsWith(mdl, '_vrx')
    return
end

B   = @(v) evalin('base', v);
dom = B('ros_domain_id');
try
    prof = getpref('ROS_Toolbox', 'ROS_NetworkAddress_Profiles');
    dom_prof = double(prof{1}.DomainID);
catch
    dom_prof = [];
end
if ~isempty(dom_prof) && dom_prof ~= str2double(dom)
    error('tp:domain', 'Simulink ROS 프로필 Domain ID %d ≠ ros_domain_id %s', dom_prof, dom);
end
setenv('ROS_DOMAIN_ID', dom);
%  일시정지 (음성 '비상정지' 포함) 때도 추력 0 — 예전에 저장한 모델에도 붙게 여기서 건다 (2026-12-15)
pf = sprintf('tp_zero_thrust(''%s'', ''일시정지'');', mdl);
if ~strcmp(get_param(mdl, 'PauseFcn'), pf)
    set_param(mdl, 'PauseFcn', pf);
end

fprintf('\n[%s] VRX 준비 1/2 — ROS_DOMAIN_ID = %s, 토픽 확인\n', mdl, dom);
need = {'/wamv/thrusters/bow/thrust', '/wamv/sensors/gps/gps/fix', ...
        '/wamv/sensors/position/ground_truth_odometry'};
for k_ = 1:15         % 새 MATLAB 의 첫 목록은 발견이 덜 끝나 일부만 나온다 (2026-11-30 batch, 12 s 로도 한 번 모자람) — 2 s 간격으로 30 s 까지
    tl   = ros2('topic', 'list');
    miss = need(~ismember(need, tl));
    if isempty(miss), break, end
    pause(2);
end
if ~isempty(miss)
    error('tp:notopic', '토픽이 없다: %s  (가제보를 띄웠는가 · ROS_DOMAIN_ID = %s 인가)', ...
          strjoin(miss, ', '), dom);
end
try
    tp_zero_thrust(mdl, 'arm');     % 정지 · 일시정지 때 바로 0 을 보내게 추력 퍼블리셔를 미리 (연결에 ~1 s)
catch e
    warning('tp:zero', '추력 0 퍼블리셔를 미리 못 만듦 — 멈출 때 만든다: %s', e.message);
end

if B('vrx_teleport') > 0.5
    %  판 사이 순간이동 (tools/teleport_start.sh). MATLAB system() 이 한글 · 공백 경로를 못 넘기므로
    %  run_all.sh 가 WSL 홈 ~/tp_tools 에 복사해 둔 사본을 부른다 — 배포판 · 사용자 이름은 tp_wsl 이 처리
    seg = {'start', '출발선'; 'wp2', 'WP2 북쪽 (장애물부터)'};
    k_ = min(max(round(B('start_seg')), 1), 2);
    fprintf('[%s] 배를 %s 으로 순간이동 (약 11 초) — 끄려면 설정 블록에서\n', mdl, seg{k_, 2});
    [st, o] = tp_wsl(['bash ~/tp_tools/teleport_start.sh ' seg{k_, 1}]);
    if st ~= 0 || ~contains(o, ['teleported ' seg{k_, 1}])
        warning('tp:teleport', ['순간이동 실패 — 배가 있던 자리에서 시작한다.\n' ...
                '  ~/tp_tools/teleport_start.sh 가 있는가 (run_all.sh 가 복사함) · 가제보 GZ_PARTITION=hy1 인가\n%s'], o);
    end
end

fprintf('[%s] VRX 준비 2/2 — RTF 측정 (10 초)\n', mdl);
nd = ros2node(sprintf('/tp_rtf_probe_%d', randi(9999)));
sb = ros2subscriber(nd, need{3}, 'nav_msgs/Odometry');
m0 = receive(sb, 15);   w = tic;
t0 = double(m0.header.stamp.sec) + double(m0.header.stamp.nanosec)*1e-9;
pause(10);
m1 = receive(sb, 15);   tw = toc(w);
t1 = double(m1.header.stamp.sec) + double(m1.header.stamp.nanosec)*1e-9;
clear sb nd
RTF = (t1 - t0) / tw;
assignin('base', 'TP_RTF', RTF);
set_param(mdl, 'EnablePacing', 'on', 'PacingRate', sprintf('%.3f', min(max(RTF, 0.1), 1.0)));
fprintf('     배 위치 (북 %.2f, 동 %.2f) m, RTF = %.3f → 페이싱\n', ...
        m0.pose.pose.position.y, m0.pose.pose.position.x, RTF);
end
