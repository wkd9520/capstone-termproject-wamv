function tp_stop(mdl)
% TP_STOP  모델 StopFcn — VRX 면 추력 셋에 0 을 보낸다 (플러그인은 마지막 값을 붙잡는다).
%   재생 버튼으로 돌렸으면 결과를 평가해 results/ 에 남기고 base 에 S 로 둔다.
%   (StopFcn 때는 아직 out 이 base 에 없다 — 시뮬이 끝나 out 이 생기면 타이머가 평가한다.
%    tp_run 으로 돌렸으면 tp_run 이 평가하므로 건너뛴다)
mdl = char(mdl);
try
    tp_gcs('final');           % GCS 마지막 화면 + 주행 중 센 RMS
catch e
    warning('tp:gcs', 'GCS 마무리 실패: %s', e.message);
end
if endsWith(mdl, '_vrx')
    try
        nd = ros2node(sprintf('/tp_stop_%d', randi(9999)));
        for side = {'left', 'right', 'bow'}
            pb  = ros2publisher(nd, ['/wamv/thrusters/' side{1} '/thrust'], 'std_msgs/Float64');
            msg = ros2message(pb);   msg.data = 0;
            for k = 1:5, send(pb, msg); pause(0.05); end
        end
        clear pb nd
        fprintf('[%s] 추력 셋을 0 으로 돌려놓았다\n', mdl);
    catch e
        warning('tp:stop', '추력 0 송신 실패: %s', e.message);
    end
end
if isequal(getappdata(0, 'TP_skip_setup'), true)
    return
end
res = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results');
tm = timer('Name', 'tp_eval_after_run', 'StartDelay', 0.5, 'Period', 0.5, ...
           'TasksToExecute', 120, 'ExecutionMode', 'fixedSpacing');
tm.TimerFcn = @(t, ~) evalWhenReady(t, mdl, res);
tm.StopFcn  = @(t, ~) delete(t);
start(tm);
end

function evalWhenReady(t, mdl, res)
if evalin('base', 'exist(''out'',''var'')') ~= 1
    if t.TasksExecuted >= t.TasksToExecute
        fprintf('[%s] out 이 base 에 없어 판정을 건너뛴다 — >> S = tp_eval(out)\n', mdl);
    end
    return
end
stop(t);
try
    S = tp_eval(evalin('base', 'out'), [mdl '_play'], res);
    assignin('base', 'S', S);
catch e
    warning('tp:eval', '판정 실패: %s', e.message);
end
end
