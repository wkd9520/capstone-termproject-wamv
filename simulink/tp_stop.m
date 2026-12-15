function tp_stop(mdl)
% TP_STOP  모델 StopFcn — VRX 면 추력 셋에 0 을 보낸다 (플러그인은 마지막 값을 붙잡는다).
%   재생 버튼으로 돌렸으면 결과를 평가해 results/ 에 남기고 base 에 S 로 둔다.
%   (StopFcn 때는 아직 out 이 base 에 없다 — 시뮬이 끝나 out 이 생기면 타이머가 평가한다.
%    tp_run 으로 돌렸으면 tp_run 이 평가하므로 건너뛴다)
mdl = char(mdl);
%  정지 버튼 → 배를 먼저 세운다 (GCS 마무리보다 앞). 가제보 추진기는 마지막 추력을 붙잡아
%  배가 계속 갔다 (2026-12-09 고침) — tp_init 이 미리 만든 퍼블리셔로 0 을 1.5 s 보낸다
%  (일시정지도 같은 함수 — PauseFcn, 2026-12-15)
tp_zero_thrust(mdl, '정지');
tp_zero_thrust(mdl, 'disarm');
try
    tp_gcs('final');           % GCS 마지막 화면 + 주행 중 센 RMS
catch e
    warning('tp:gcs', 'GCS 마무리 실패: %s', e.message);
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
