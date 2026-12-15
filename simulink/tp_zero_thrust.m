function tp_zero_thrust(mdl, why)
% TP_ZERO_THRUST  VRX 추력 셋 (좌 · 우 · 선수) 에 0 을 보낸다.
%   가제보 추진기 플러그인은 마지막으로 받은 값을 붙잡는다 — Simulink 가 멈추면 (정지 · 일시정지 ·
%   음성 비상정지) 배가 이전 명령으로 계속 간다. 그것을 막는다 (정지 2026-12-09, 일시정지 2026-12-13 · 12-15).
%
%   tp_zero_thrust(mdl, 'arm')     실행 전 (tp_init) — 퍼블리셔 셋을 미리 만들어 둔다
%                                  (새 퍼블리셔는 브리지와 이어지는 데 ~1 s — 바로 보내면 0 이 버려진다)
%   tp_zero_thrust(mdl, why)       0 을 1.5 s 동안 20 Hz 로 보낸다 (why: '정지' · '일시정지' … 로그용)
%                                  미리 만든 셋이 없으면 만들고 1 s 기다린 뒤 보낸다
%   tp_zero_thrust(mdl, 'disarm')  퍼블리셔 셋을 지운다 (tp_stop 이 판 끝에)
%   '일시정지' 면 1.5 s 뒤에도 **일시정지인 동안 0.2 s 마다 0 을 계속** 보낸다 (타이머 tp_zero_hold, 이어가거나 멈추면 스스로 끝)
%     — 2026-12-15 음성 비상정지 가제보 판: MATLAB 안의 구독자는 일시정지 · 정지 뒤에도 왼쪽 추력 60 ~ 300 N 을 읽었다.
%       그러나 그때 ROS 쪽 퍼블리셔는 0 개 (ros2 topic info) 이고 배 속력은 0.00 ~ 0.05 m/s 그대로 — 가제보에 닿지 않는
%       MATLAB 안의 값이다. 그래도 일시정지 내내 0 을 덮어 두는 쪽이 안전해서 둔다
%   _vrx 가 아닌 모델 (TP_offline) 은 아무것도 안 한다.
%   가제보 확인 (2026-12-13): 일시정지 때 왼쪽 추력 38~145 N → 0 N 바로, 속도 0.69 → 0.00 m/s (관성 ~11 s)
persistent nd pb msg
mdl = char(mdl);
if ~endsWith(mdl, '_vrx')
    return
end
if nargin < 2, why = '정지'; end
switch why
    case 'disarm'
        stopHold();
        pb = [];  msg = [];  nd = [];
        return
    case 'arm'
        [nd, pb, msg] = make();
        return
end
t0 = tic;
try
    if isempty(pb) || ~isvalid(nd)
        [nd, pb, msg] = make();
        pause(1.0);
    end
    for n = 1:30
        for k = 1:3, send(pb{k}, msg{k}); end
        pause(0.05);
    end
    fprintf('[%s] %s — 추력 셋을 0 으로 (%.1f s)\n', mdl, why, toc(t0));
    if strcmp(why, '일시정지')
        stopHold();
        P = pb;  M = msg;
        tm = timer('Name', 'tp_zero_hold', 'Period', 0.2, 'ExecutionMode', 'fixedSpacing', 'BusyMode', 'drop');
        tm.TimerFcn = @(t, ~) holdZero(t, mdl, P, M);
        tm.StopFcn  = @(t, ~) delete(t);
        start(tm);
    end
catch e
    warning('tp:zero', '추력 0 송신 실패 (%s): %s', why, e.message);
end
end

function holdZero(t, mdl, pb, msg)
%  일시정지인 동안만 — 이어가기 · 정지 · 모델 닫힘이면 끝
try
    if ~bdIsLoaded(mdl) || ~strcmp(get_param(mdl, 'SimulationStatus'), 'paused')
        stop(t);  return
    end
    for k = 1:3, send(pb{k}, msg{k}); end
catch
    stop(t);
end
end

function stopHold()
t = timerfind('Name', 'tp_zero_hold');
if ~isempty(t), stop(t); delete(t); end
end

function [nd, pb, msg] = make()
dom = 7;                                          % tp_params ros_domain_id
try, dom = str2double(evalin('base', 'ros_domain_id')); catch, end
nd = ros2node(sprintf('/tp_zero_%d', randi(9999)), dom);
sides = {'left', 'right', 'bow'};
pb = cell(1, 3);  msg = cell(1, 3);
for i = 1:3
    pb{i}  = ros2publisher(nd, ['/wamv/thrusters/' sides{i} '/thrust'], 'std_msgs/Float64');
    msg{i} = ros2message(pb{i});   msg{i}.data = 0;
end
end
