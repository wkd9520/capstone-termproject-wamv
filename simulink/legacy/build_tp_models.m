function build_tp_models()
% (보관용) 2026-11-27 까지 쓰던 빌더 — 새 Core 하나에 함수를 모아 지었다. 지금은 build_tp_lecture 가 강의 W09 모델에서 짓는다.
% BUILD_TP_MODELS  텀프로젝트 모델 두 개를 만든다.
%
%     TP_offline.slx   운동방정식으로 도는 쌍둥이 (가제보 불필요)
%     TP_vrx.slx       가제보(haeyangnuri) 연동
%
%   >> setup                % 경로 + tp_params
%   >> build_tp_models
%
%   구조
%     [MotionModel | Navigation]  --x_n y_n psi u v r valid-->  Core  --FL FR FB-->  [MotionModel | Thrusters]
%
%     Core 안 (두 모델이 글자 하나까지 같다)
%       Planner     LOS 경로 유도 · 웨이포인트 전환 (W05 GuidanceLaw / W08 WpManager)
%       LoiterSel   벡터필드 로이터 (W07 LoiterVF) — 색별 중심·방향
%       TurnCount   회전수 (W07 · W08) — 모드가 바뀌면 0 부터
%       DockRef     전진 도킹 기준점 (W06 7단 TaskFront 의 단계 래치) · 후진 탈출
%       HoldJudge   위치유지 판정 (5 m · 0.1 m/s · 5 s)
%       MissionFSM  Stateflow 12 상태 — 웨이포인트 도착·판정으로 전이 (W08)
%       RefSelect   mode 로 지령 고르기 (W08 ModeSwitch)
%       OuterLoop   위치 P → 속도 지령 (W06 · W08)
%       PI_u · PI_v 속도 PI, 역계산 anti-windup (W06)
%       HeadingPD   헤딩 P-D (W04~W08)
%       Alloc       3 추진기 배분 (W06 allocFcn)
%
%   MotionModel · Navigation · Thrusters 는 강의자료 TP_manual 모델에서 블록째 복사한다
%   (base/ 의 사본). 2026-11-26 P0 에서 가제보와 k = 1.003 으로 검증된 블록이다.

here = fileparts(mfilename('fullpath'));
cd(here);
addpath(here);
base = fullfile(here, 'base');
addpath(base);
evalin('base', 'tp_params');

load_system('ros2lib');
load_system(fullfile(base, 'TP_manual_offline.slx'));
load_system(fullfile(base, 'TP_manual_vrx.slx'));

build_one(here, 'TP_offline', false);
build_one(here, 'TP_vrx',     true);

close_system('TP_manual_offline', 0);
close_system('TP_manual_vrx', 0);
fprintf('\n완료 — TP_offline.slx · TP_vrx.slx\n');
end

% =====================================================================
function build_one(here, m, is_vrx)
try, close_system(m, 0); catch, end
f = fullfile(here, [m '.slx']);
if isfile(f), delete(f); end
new_system(m);
set_param(m, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'Ts', ...
             'StopTime', 'T_end', 'ReturnWorkspaceOutputs', 'on', ...
             'ReturnWorkspaceOutputsName', 'out', 'SignalLogging', 'off');

if is_vrx
    add_block('TP_manual_vrx/Navigation', [m '/Navigation'], 'Position', [40 60 200 200]);
    add_block('TP_manual_vrx/Thrusters',  [m '/Thrusters'],  'Position', [760 60 920 200]);
    sink = 'Thrusters';
else
    add_block('TP_manual_offline/MotionModel', [m '/MotionModel'], 'Position', [760 60 920 200]);
    sink = 'MotionModel';
end

addCore(m, [400 40 600 320]);

tags = {'x_n','y_n','psi','u','v','r','valid'};
for k = 1:numel(tags)
    nm = ['Fr_' tags{k}];
    add_block('simulink/Signal Routing/From', [m '/' nm], ...
              'Position', [250 30+k*35 320 50+k*35], 'GotoTag', tags{k});
    add_line(m, [nm '/1'], sprintf('Core/%d', k), 'autorouting', 'on');
end

%  탐색 부표 관측 blob = [새 메시지; 색 코드; 상대방위 deg; 면적 px]  (P2)
%    VRX      카메라 -> search_color.py -> /tp/search/blob -> BlobSub
%    오프라인 카메라가 없으니 SimCam 이 같은 꼴의 관측을 기하로 만든다
if is_vrx
    addPointSub(m, 'BlobSub', '/tp/search/blob', [40 260 200 330]);
    add_line(m, 'BlobSub/1', 'Core/8', 'autorouting', 'on');
    addPointSub(m, 'PlacardSub', '/tp/dock/placard', [40 460 200 530]);
    add_line(m, 'PlacardSub/1', 'Core/10', 'autorouting', 'on');
else
    for k = 1:3
        nm = ['Fr2_' tags{k}];
        add_block('simulink/Signal Routing/From', [m '/' nm], ...
                  'Position', [40 250+k*35 110 270+k*35], 'GotoTag', tags{k});
    end
    fcn(m, 'SimCam', [160 280 300 380], simCamCode(), {'search_c','cam_hfov_deg','cam_range'});
    for k = 1:3, add_line(m, sprintf('Fr2_%s/1', tags{k}), sprintf('SimCam/%d', k), 'autorouting', 'on'); end
    add_line(m, 'SimCam/1', 'Core/8', 'autorouting', 'on');
    fcn(m, 'SimPlacard', [160 460 300 560], simPlacardCode(), {'bay_east','dock_bay','dock_pl_n','cam_hfov_deg'});
    for k = 1:3, add_line(m, sprintf('Fr2_%s/1', tags{k}), sprintf('SimPlacard/%d', k), 'autorouting', 'on'); end
    add_line(m, 'SimPlacard/1', 'Core/10', 'autorouting', 'on');
end

%  RL 게이트 지령 rl = [새 지령; u; 선회율; 새 active; active]  (P3)
%    VRX      rl_pilot.py -> /rl/command · /rl/active -> RlSub,  Stateflow 모드 -> ModePub -> /usv/mission/mode
%    오프라인 RL 없음 (0) — 모드 출력은 버림
if is_vrx
    addRlSub(m, [40 360 200 430]);
    add_line(m, 'RlSub/1', 'Core/9', 'autorouting', 'on');
    addModePub(m, [700 260 860 320]);
    add_line(m, 'Core/4', 'ModePub/1', 'autorouting', 'on');
else
    add_block('simulink/Sources/Constant', [m '/NoRL'], 'Position', [160 400 220 430], 'Value', 'zeros(5,1)');
    add_line(m, 'NoRL/1', 'Core/9', 'autorouting', 'on');
    add_block('simulink/Sinks/Terminator', [m '/ModeT'], 'Position', [700 270 720 290]);
    add_line(m, 'Core/4', 'ModeT/1', 'autorouting', 'on');
end
for k = 1:3
    add_line(m, sprintf('Core/%d', k), sprintf('%s/%d', sink, k), 'autorouting', 'on');
end

set_param(m, 'PostLoadFcn', sprintf('addpath(fileparts(get_param(''%s'',''FileName'')));', m), ...
             'InitFcn',  sprintf('tp_init(''%s'');', m), ...
             'StopFcn',  sprintf('tp_stop(''%s'');', m));
add_block('built-in/Note', [m '/n1'], 'Position', [40 320 40 320], 'Text', ...
    sprintf(['%s — 텀프로젝트 (P1 기준선: 게이트 LOS · 도킹 위치제어 전진 · 로이터 · 위치유지 · 장애물 지그재그)\n' ...
             'P2: 탐색 색 판정 (VRX 는 WSL 에서 search_color.py 를 같이 띄움)\n' ...
             'P3: RL 게이트 (rl_mode 0 끔 · 1 개루프 · 2 폐루프, WSL 에서 cloud_band_scan.py · rl_pilot.py)\n' ...
             'P4: 표식 판정 placard_judge.py -> DockSel (베이 확정) · RL 전진 도킹 (rl_dock_T 넘으면 위치제어)\n' ...
             '실행 전 >> setup   ·   결과 >> tp_eval(out)'], m));
save_system(m, f);
close_system(m);
fprintf('  %s 생성\n', m);
end

% =====================================================================
function addCore(m, pos)
ss = [m '/Core'];
add_block('built-in/Subsystem', ss, 'Position', pos);
ins  = {'x_n','y_n','psi','u','v','r','valid','blob','rl','placard'};
outs = {'FL','FR','FB','mode'};
for k = 1:numel(ins)
    add_block('simulink/Sources/In1', [ss '/' ins{k}], 'Position', [20 40+k*60 50 54+k*60], 'Port', num2str(k));
end
for k = 1:numel(outs)
    add_block('simulink/Sinks/Out1', [ss '/' outs{k}], 'Position', [1900 100+k*80 1930 114+k*80], 'Port', num2str(k));
end

% ---- 유도 · 판정 함수 ----------------------------------------------------
fcn(ss, 'Planner', [200 40 380 260], plannerCode(), ...
    {'wp_xy','wp_R','wp_first','wp_cnt','delta_tab'});
fcn(ss, 'SearchDir', [200 900 380 1040], searchDirCode(), ...
    {'search_c','search_dir','blob_tol_deg','blob_max_dist','blob_min_area','blob_min_ratio','Ts'});
fcn(ss, 'LoiterSel', [200 300 380 400], loiterCode(), ...
    {'search_c','search_rd','search_pc'});
fcn(ss, 'TurnCount', [450 300 630 420], turnCode(), ...
    {'search_rd','search_turns'});
fcn(ss, 'DockRef', [200 460 380 680], dockCode(), {'dock_q'});
fcn(ss, 'DockSel', [450 460 630 580], dockSelCode(), ...
    {'bay_east','dock_bay','dock_pl_n','dock_sel_tol','dock_sel_n','Ts'});
fcn(ss, 'DockJudge', [450 600 630 720], dockJudgeCode(), {'dock_judge_T','Ts'});
fcn(ss, 'HoldJudge', [200 720 380 860], holdCode(), ...
    {'hold_buoys','hold_R','hold_V','hold_T','Ts'});

% ---- 기억 (단위지연) ------------------------------------------------------
dly(ss, 'PlDly', 'pl_st0', [120 230 150 260]);
dly(ss, 'TcDly', 'tc_st0', [420 430 450 460]);
dly(ss, 'DkDly', 'dk_st0', [120 690 150 720]);
dly(ss, 'HjDly', 'hj_st0', [120 870 150 900]);
dly(ss, 'SdDly', 'sd_st0', [120 1050 150 1080]);
dly(ss, 'RlDly', 'rl_st0', [600 1050 630 1080]);
dly(ss, 'DsDly', 'ds_st0', [420 590 450 620]);
dly(ss, 'DjDly', 'dj_st0', [420 730 450 760]);
L(ss, 'Planner/6',   'PlDly/1');   L(ss, 'PlDly/1', 'Planner/5');
L(ss, 'TurnCount/3', 'TcDly/1');   L(ss, 'TcDly/1', 'TurnCount/5');
L(ss, 'SearchDir/4', 'SdDly/1');   L(ss, 'SdDly/1', 'SearchDir/6');
L(ss, 'DockRef/8',   'DkDly/1');   L(ss, 'DkDly/1', 'DockRef/7');
L(ss, 'HoldJudge/3', 'HjDly/1');   L(ss, 'HjDly/1', 'HoldJudge/6');

% ---- 미션 상태기계 ---------------------------------------------------------
addChart(ss, [720 200 880 360]);
add_block('simulink/Discrete/Unit Delay', [ss '/ModeDly'], 'Position', [920 265 950 295], ...
          'InitialCondition', '1', 'SampleTime', 'Ts');
set_param([ss '/ModeDly'], 'Description', ...
    '대수 루프 차단 — mode 가 유도·판정 함수로 돌아가고, 그 결과가 다시 상태기계로 들어온다 (W08 ModeDly).');
L(ss, 'MissionFSM/1', 'ModeDly/1');

% ---- 지령 고르기 · 바깥 고리 ----------------------------------------------
fcn(ss, 'RlSeam', [700 900 880 1040], rlSeamCode(), {'rl_mode','rl_use','rl_age_max','rl_e_max','rl_dock_T','dock_guard','gate_c','gate_guard','Ts'});
fcn(ss, 'RefSelect', [1000 40 1160 300], refCode(), {'hold_pts','hold_psi','uref_tab'});
fcn(ss, 'OuterLoop', [1220 40 1380 300], outerCode(), {'Kp_x','Kp_y','u_max','v_max'});

% ---- 안쪽 고리 ------------------------------------------------------------
add_block('simulink/Math Operations/Sum', [ss '/SumU'], 'Position', [1430 50 1450 70], 'Inputs', '+-');
add_block('simulink/Math Operations/Sum', [ss '/SumV'], 'Position', [1430 130 1450 150], 'Inputs', '+-');
add_block('simulink/Math Operations/Product', [ss '/GateSway'], 'Position', [1480 125 1510 155]);
pid(ss, 'PI_u', 'Kp_u', 'Ki_u', '2*F_max',   [1550 40 1620 80]);
pid(ss, 'PI_v', 'Kp_v', 'Ki_v', 'F_bow_max', [1550 120 1620 160]);
fcn(ss, 'HeadingPD', [1550 220 1680 300], headingCode(), {'Kp_psi','Kd_psi','N_max'});
fcn(ss, 'Alloc', [1720 60 1840 320], allocCode(), {'alloc_prm'});

% ---- 배선 ---------------------------------------------------------------
md = 'ModeDly/1';
% Planner (x_n, y_n, psi, mode, st_prev)
L(ss, 'x_n/1', 'Planner/1');  L(ss, 'y_n/1', 'Planner/2');  L(ss, 'psi/1', 'Planner/3');
L(ss, md, 'Planner/4');
% SearchDir (x_n, y_n, psi, mode, blob, st_prev)
L(ss, 'x_n/1', 'SearchDir/1');  L(ss, 'y_n/1', 'SearchDir/2');  L(ss, 'psi/1', 'SearchDir/3');
L(ss, md, 'SearchDir/4');  L(ss, 'blob/1', 'SearchDir/5');
% LoiterSel (x_n, y_n, mode, dir)
L(ss, 'x_n/1', 'LoiterSel/1');  L(ss, 'y_n/1', 'LoiterSel/2');  L(ss, md, 'LoiterSel/3');
L(ss, 'SearchDir/1', 'LoiterSel/4');
% TurnCount (theta, r_lo, mode, dir, st_prev)
L(ss, 'LoiterSel/3', 'TurnCount/1');  L(ss, 'LoiterSel/2', 'TurnCount/2');  L(ss, md, 'TurnCount/3');
L(ss, 'SearchDir/1', 'TurnCount/4');
% DockRef (x_n, y_n, psi, u, v, mode, st_prev)
L(ss, 'x_n/1', 'DockRef/1');  L(ss, 'y_n/1', 'DockRef/2');  L(ss, 'psi/1', 'DockRef/3');
L(ss, 'u/1', 'DockRef/4');    L(ss, 'v/1', 'DockRef/5');    L(ss, md, 'DockRef/6');
L(ss, 'DockSel/1', 'DockRef/8');  L(ss, 'RlSeam/1', 'DockRef/9');
% DockSel (x_n, y_n, psi, mode, placard, st_prev)
L(ss, 'x_n/1', 'DockSel/1');  L(ss, 'y_n/1', 'DockSel/2');  L(ss, 'psi/1', 'DockSel/3');
L(ss, md, 'DockSel/4');  L(ss, 'placard/1', 'DockSel/5');
L(ss, 'DockSel/4', 'DsDly/1');  L(ss, 'DsDly/1', 'DockSel/6');
% DockJudge (x_n, y_n, psi, u, v, mode, yb, dock_done_ref, st_prev)
L(ss, 'x_n/1', 'DockJudge/1');  L(ss, 'y_n/1', 'DockJudge/2');  L(ss, 'psi/1', 'DockJudge/3');
L(ss, 'u/1', 'DockJudge/4');    L(ss, 'v/1', 'DockJudge/5');    L(ss, md, 'DockJudge/6');
L(ss, 'DockSel/1', 'DockJudge/7');  L(ss, 'DockRef/5', 'DockJudge/8');
L(ss, 'DockJudge/3', 'DjDly/1');  L(ss, 'DjDly/1', 'DockJudge/9');
% HoldJudge (x_n, y_n, u, v, mode, st_prev)
L(ss, 'x_n/1', 'HoldJudge/1');  L(ss, 'y_n/1', 'HoldJudge/2');
L(ss, 'u/1', 'HoldJudge/3');    L(ss, 'v/1', 'HoldJudge/4');  L(ss, md, 'HoldJudge/5');
% MissionFSM (at_end, hold_ok, dock_done, exit_done, turns_done)
L(ss, 'Planner/3', 'MissionFSM/1');   L(ss, 'HoldJudge/1', 'MissionFSM/2');
L(ss, 'DockJudge/1', 'MissionFSM/3');   L(ss, 'DockRef/6',   'MissionFSM/4');
L(ss, 'TurnCount/2', 'MissionFSM/5');
% RefSelect (mode, psi_los, psi_lo, psi0, dx, dy, dpsi, dg)
L(ss, md, 'RefSelect/1');  L(ss, 'Planner/1', 'RefSelect/2');  L(ss, 'LoiterSel/1', 'RefSelect/3');
L(ss, 'Planner/5', 'RefSelect/4');
for k = 1:4, L(ss, sprintf('DockRef/%d', k), sprintf('RefSelect/%d', k+4)); end
% RlSeam (rl, mode, psi, st_prev) -> RefSelect (rl_ok, psi_rl, u_rl)
L(ss, 'rl/1', 'RlSeam/1');  L(ss, md, 'RlSeam/2');  L(ss, 'psi/1', 'RlSeam/3');
L(ss, 'RlSeam/6', 'RlDly/1');      L(ss, 'RlDly/1', 'RlSeam/4');   L(ss, 'DkDly/1', 'RlSeam/5');
% RlSeam 충돌 감시 (x_n, y_n, psi 는 위, u, v, yb_sel)
L(ss, 'x_n/1', 'RlSeam/6');  L(ss, 'y_n/1', 'RlSeam/7');  L(ss, 'u/1', 'RlSeam/8');  L(ss, 'v/1', 'RlSeam/9');
L(ss, 'DockSel/1', 'RlSeam/10');
for k = 1:3, L(ss, sprintf('RlSeam/%d', k), sprintf('RefSelect/%d', k+8)); end
L(ss, 'MissionFSM/1', 'mode/1');
% OuterLoop (x_ref, y_ref, x_n, y_n, psi, gate_p, gate_u, u_ref)
L(ss, 'RefSelect/2', 'OuterLoop/1');  L(ss, 'RefSelect/3', 'OuterLoop/2');
L(ss, 'x_n/1', 'OuterLoop/3');  L(ss, 'y_n/1', 'OuterLoop/4');  L(ss, 'psi/1', 'OuterLoop/5');
L(ss, 'RefSelect/4', 'OuterLoop/6');  L(ss, 'RefSelect/5', 'OuterLoop/7');  L(ss, 'RefSelect/6', 'OuterLoop/8');
% 안쪽 고리
L(ss, 'OuterLoop/1', 'SumU/1');  L(ss, 'u/1', 'SumU/2');  L(ss, 'SumU/1', 'PI_u/1');
L(ss, 'OuterLoop/2', 'SumV/1');  L(ss, 'v/1', 'SumV/2');  L(ss, 'SumV/1', 'GateSway/1');
L(ss, 'RefSelect/4', 'GateSway/2');  L(ss, 'GateSway/1', 'PI_v/1');
L(ss, 'RefSelect/1', 'HeadingPD/1');  L(ss, 'psi/1', 'HeadingPD/2');  L(ss, 'r/1', 'HeadingPD/3');
% Alloc (X, Y, N, valid)
L(ss, 'PI_u/1', 'Alloc/1');  L(ss, 'PI_v/1', 'Alloc/2');  L(ss, 'HeadingPD/1', 'Alloc/3');
L(ss, 'valid/1', 'Alloc/4');
for k = 1:3, L(ss, sprintf('Alloc/%d', k), sprintf('%s/1', outs{k})); end

% ---- 로그 (tp_params 의 log_cols 순서) --------------------------------------
add_block('simulink/Sources/Clock', [ss '/Clk'], 'Position', [1450 400 1470 420]);
src = {'Clk/1', 'MissionFSM/1', 'x_n/1', 'y_n/1', 'psi/1', 'u/1', 'v/1', 'r/1', ...
       'RefSelect/1', 'OuterLoop/1', 'OuterLoop/2', 'RefSelect/2', 'RefSelect/3', ...
       'Alloc/1', 'Alloc/2', 'Alloc/3', 'Planner/4', 'TurnCount/1', 'DockRef/7', ...
       'HoldJudge/2', 'Planner/2', 'BlobSel/2', 'BlobSel/3', 'BlobSel/4', ...
       'SearchDir/1', 'SearchDir/2', 'SearchDir/3', ...
       'RlSeam/1', 'RlSeam/3', 'RlSeam/4', 'RlSeam/5', ...
       'DockSel/1', 'DockSel/2', 'DockSel/3', 'DockJudge/2', 'PlSel/2', 'PlSel/3', ...
       'RlSeam/7', 'RlSeam/8'};
add_block('simulink/Signal Routing/Demux', [ss '/PlSel'], 'Position', [1450 1000 1455 1080], 'Outputs', '4');
L(ss, 'placard/1', 'PlSel/1');
for k = [1 4]
    add_block('simulink/Sinks/Terminator', [ss sprintf('/PlT%d', k)], 'Position', [1480 990+k*20 1490 1000+k*20]);
    L(ss, sprintf('PlSel/%d', k), sprintf('PlT%d/1', k));
end
add_block('simulink/Signal Routing/Demux', [ss '/BlobSel'], 'Position', [1450 900 1455 980], 'Outputs', '4');
L(ss, 'blob/1', 'BlobSel/1');
add_block('simulink/Sinks/Terminator', [ss '/BlobT'], 'Position', [1480 900 1490 910]);
L(ss, 'BlobSel/1', 'BlobT/1');
add_block('simulink/Signal Routing/Mux', [ss '/LogMux'], 'Position', [1700 400 1705 900], ...
          'Inputs', num2str(numel(src)));
for k = 1:numel(src), L(ss, src{k}, sprintf('LogMux/%d', k)); end
add_block('simulink/Sinks/To Workspace', [ss '/LogTP'], 'Position', [1760 630 1840 660], ...
          'VariableName', 'tp_log', 'SaveFormat', 'Array', 'SampleTime', 'Ts', ...
          'MaxDataPoints', 'inf');
L(ss, 'LogMux/1', 'LogTP/1');

Simulink.BlockDiagram.arrangeSystem(ss);
end

% =====================================================================
%  블록 도우미
% =====================================================================
function L(sys, a, b)
add_line(sys, a, b, 'autorouting', 'on');
end

function dly(sys, name, ic, pos)
add_block('simulink/Discrete/Unit Delay', [sys '/' name], 'Position', pos, ...
          'InitialCondition', ic, 'SampleTime', 'Ts');
end

function pid(sys, name, kp, ki, lim, pos)
p = [sys '/' name];
add_block('simulink/Continuous/PID Controller', p, 'Position', pos);
set_param(p, 'Controller', 'PI', 'P', kp, 'I', ki, ...
          'LimitOutput', 'on', 'UpperSaturationLimit', lim, 'LowerSaturationLimit', ['-' lim], ...
          'AntiWindupMode', 'back-calculation', 'Kb', 'Kb');
end

function fcn(sys, name, pos, code, params)
% MATLAB Function 블록을 놓고 코드를 심는다. params 는 base workspace 변수를
% 포트가 아니라 '매개변수' 로 받는다 (블록에 상수 선을 끌지 않으려고).
p = [sys '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', p, 'Position', pos);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', p);
ch.Script = code;
for k = 1:numel(params)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', params{k});
    d.Scope = 'Parameter';
end
set_param(p, 'Position', pos);
end

function addChart(sys, pos)
p = [sys '/MissionFSM'];
add_block('sflib/Chart', p, 'Position', pos);
ch = sfroot().find('-isa', 'Stateflow.Chart', 'Path', p);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = 'Ts';
ins = {'at_end','hold_ok','dock_done','exit_done','turns_done'};
for k = 1:numel(ins)
    d = Stateflow.Data(ch);  d.Name = ins{k};  d.Scope = 'Input';  d.Port = k;
end
d = Stateflow.Data(ch);  d.Name = 'mode';  d.Scope = 'Output';  d.Port = 1;  d.DataType = 'double';

names = evalin('base', 'mode_name');
S = cell(1, numel(names));
for k = 1:numel(names)
    s = Stateflow.State(ch);
    s.Name = names{k};
    s.LabelString = sprintf('%s\nen: mode = %d;', names{k}, k);
    col = mod(k-1, 7);  row = floor((k-1)/7);
    s.Position = [40 + col*230, 80 + row*220, 170, 70];
    S{k} = s;
end
t0 = Stateflow.Transition(ch);
t0.Destination = S{1};  t0.DestinationOClock = 0;
t0.SourceEndPoint = [S{1}.Position(1)+85, 30];  t0.MidPoint = [S{1}.Position(1)+85, 55];

%  k -> k+1 전이 조건 (웨이포인트 도착 · 판정). 순서대로 한 줄씩
cond = {'at_end', 'hold_ok', 'at_end', 'dock_done', 'exit_done', 'at_end', ...
        'turns_done', 'turns_done', 'turns_done', 'at_end', 'hold_ok', 'at_end'};
for k = 1:numel(cond)
    t = Stateflow.Transition(ch);
    t.Source = S{k};  t.Destination = S{k+1};
    t.LabelString = sprintf('[%s > 0.5]', cond{k});
end
set_param(p, 'Position', pos);
end

% =====================================================================
%  MATLAB Function 코드
% =====================================================================
function c = plannerCode()
c = strjoin({
'function [psi_los, y_e, at_end, idx, psi0, st] = Planner(x_n, y_n, psi, mode, st_prev, wp_xy, wp_R, wp_first, wp_cnt, delta_tab)'
'%#codegen'
'%  LOS 경로 유도 + 웨이포인트 전환 (W05 GuidanceLaw · W08 WpManager).'
'%  모드마다 자기 웨이포인트 묶음(wp_first..+wp_cnt-1)만 쓴다.'
'%  첫 구간은 그 모드에 들어온 자리 (x0, y0) 에서 시작한다.'
'%  전환은 경로 방향 판정 — 남은 진행거리 d - x_e < R (W05 sw_mode 1).'
'%  st = [idx; x0; y0; mode_prev; done; psi0]  (단위지연으로 되돌아온다)'
'm = min(max(round(mode), 1), numel(wp_first));'
'idx = st_prev(1);  x0 = st_prev(2);  y0 = st_prev(3);'
'mp  = st_prev(4);  done = st_prev(5);  psi0 = st_prev(6);'
'if m ~= mp'
'    idx = wp_first(m);  x0 = x_n;  y0 = y_n;  done = 0;  psi0 = psi;'
'end'
'n = wp_cnt(m);'
'psi_los = psi0;  y_e = 0;'
'if n >= 1'
'    f = wp_first(m);  last = f + n - 1;'
'    idx = min(max(idx, f), last);'
'    if idx == f'
'        xs = x0;  ys = y0;'
'    else'
'        xs = wp_xy(idx-1, 1);  ys = wp_xy(idx-1, 2);'
'    end'
'    xe = wp_xy(idx, 1);  ye = wp_xy(idx, 2);'
'    pi_p = atan2(ye - ys, xe - xs);'
'    x_e  =  (x_n - xs)*cos(pi_p) + (y_n - ys)*sin(pi_p);'
'    y_e  = -(x_n - xs)*sin(pi_p) + (y_n - ys)*cos(pi_p);'
'    p = pi_p - atan(y_e / delta_tab(m));'
'    psi_los = atan2(sin(p), cos(p));'
'    d = sqrt((xe - xs)^2 + (ye - ys)^2);'
'    if done < 0.5 && (d - x_e) < wp_R(idx)'
'        if idx < last'
'            idx = idx + 1;'
'        else'
'            done = 1;'
'        end'
'    end'
'end'
'at_end = done;'
'st = [idx; x0; y0; m; done; psi0];'
}, newline);
end

function c = loiterCode()
c = strjoin({
'function [psi_lo, r_lo, theta] = LoiterSel(x_n, y_n, mode, dir, search_c, search_rd, search_pc)'
'%#codegen'
'%  원 궤도 벡터필드 (W07 LoiterVF, 논문 식 30). mode 7·8·9 = 빨강·초록·노랑.'
'%  p_c 부호가 방향 — 양수 시계(우현선회), 음수 반시계(좌현선회). dir 은 SearchDir 가 정한다 (P2).'
'k  = min(max(round(mode) - 6, 1), 3);'
'dx = x_n - search_c(k, 1);'
'dy = y_n - search_c(k, 2);'
'r_lo  = sqrt(dx*dx + dy*dy);'
'theta = atan2(dy, dx);'
'if r_lo < 1e-6, r_lo = 1e-6; end'
'pc  = dir * search_pc;'
'chi = theta + atan2(pc*r_lo, -(r_lo - search_rd));'
'psi_lo = atan2(sin(chi), cos(chi));'
}, newline);
end

function c = turnCode()
c = strjoin({
'function [turns, turns_done, st] = TurnCount(theta, r_lo, mode, dir, st_prev, search_rd, search_turns)'
'%#codegen'
'%  회전수 (W07 · W08 TurnCount). 탐색 모드(7·8·9)에서만 세고, 모드가 바뀌면 0 부터.'
'%  원에 붙은 뒤(|r - rd| <= 0.3 rd)부터 센다. 규정 방향으로 돈 각만 센다.'
'%  st = [th_prev; acc; armed; mode_prev]'
'th_prev = st_prev(1);  acc = st_prev(2);  armed = st_prev(3);  mp = st_prev(4);'
'm = round(mode);'
'if m < 7 || m > 9 || m ~= mp'
'    acc = 0;  armed = 0;'
'end'
'turns = 0;'
'if m >= 7 && m <= 9'
'    if armed < 0.5'
'        if abs(r_lo - search_rd) <= 0.3*search_rd'
'            armed = 1;'
'        end'
'    else'
'        d = theta - th_prev;'
'        d = atan2(sin(d), cos(d));'
'        acc = acc + d;'
'    end'
'    turns = max(acc * dir, 0) / (2*pi);'
'end'
'turns_done = double(turns >= search_turns);'
'st = [theta; acc; armed; m];'
}, newline);
end

function c = searchDirCode()
c = strjoin({
'function [dir, src, seen_c, st] = SearchDir(x_n, y_n, psi, mode, blob, st_prev, search_c, search_dir, blob_tol_deg, blob_max_dist, blob_min_area, blob_min_ratio, Ts)'
'%#codegen'
'%  탐색 선회 방향을 카메라 색 판정으로 정한다 (P2, 규정 5.2(6): 빨강·초록 우현 · 노랑 좌현).'
'%  blob = [새 메시지; 색 코드 1빨강 2초록 3노랑; 상대방위 deg (우현 +); 면적 px]'
'%  목표 부표(모드 6·7 빨강 · 8 초록 · 9 노랑)의 지도 방위와 관측 방위가 blob_tol_deg 안이고'
'%  가깝고(blob_max_dist) 충분히 크면(blob_min_area, 그리고 거리에서 기대한 크기의 blob_min_ratio 배 이상) 그 색을 확정한다.'
'%  기대 크기 7497·(8/d)^2 px 는 가제보 실측(요구조건 7-2). 비율 조건은 P2 VRX 1회차에서 같은 방위 먼 곳의 다른 빨간 물체(0.13~0.18 배)를'
'%  노랑 부표로 잘못 확정한 것을 막는다 (정상 관측은 중앙 1.1, 하위 5 % 0.36).'
'%  확정 전에는 search_dir 표 값 (src = 0). 확정 뒤에는 색에서 정한 방향 (src = 1).'
'%  나이가 1 s 를 넘은 관측은 쓰지 않는다 (W09 이음새와 같은 생각).'
'%  st = [색 빨강자리; 초록자리; 노랑자리; 나이]'
'lat = st_prev(1:3);  age = st_prev(4);'
'if blob(1) > 0.5'
'    age = 0;'
'else'
'    age = age + Ts;'
'end'
'm = round(mode);'
'k = 0;'
'if m == 6 || m == 7'
'    k = 1;'
'elseif m == 8'
'    k = 2;'
'elseif m == 9'
'    k = 3;'
'end'
'seen_c = 0;'
'if k > 0'
'    dN = search_c(k, 1) - x_n;  dE = search_c(k, 2) - y_n;'
'    d  = sqrt(dN*dN + dE*dE);'
'    b  = atan2(dE, dN) - psi;'
'    b  = atan2(sin(b), cos(b)) * 180/pi;'
'    code = round(blob(2));'
'    a_exp = 7497 * (8 / max(d, 1))^2;'
'    if age < 1.0 && code >= 1 && code <= 3 && blob(4) >= blob_min_area && blob(4) >= blob_min_ratio * a_exp && ...'
'            d <= blob_max_dist && abs(blob(3) - b) <= blob_tol_deg'
'        lat(k) = code;'
'        seen_c = code;'
'    end'
'end'
'kk = max(k, 1);'
'if k > 0 && lat(kk) > 0.5'
'    if lat(kk) > 2.5'
'        dir = -1;'
'    else'
'        dir = 1;'
'    end'
'    src = 1;'
'else'
'    dir = search_dir(kk);'
'    src = 0;'
'end'
'st = [lat; age];'
}, newline);
end

function c = rlSeamCode()
c = strjoin({
'function [rl_ok, psi_rl, u_rl, w_rl, act, st, grd, clr] = RlSeam(rl, mode, psi, st_prev, dk_st, x_n, y_n, u_b, v_b, yb, rl_mode, rl_use, rl_age_max, rl_e_max, rl_dock_T, dock_guard, gate_c, gate_guard, Ts)'
'%#codegen'
'%  RL 지령 이음새 (P3, W09 AvoidSeam 과 같은 생각).'
'%  rl = [새 지령; u 지령 m/s; 선회율 지령 rad/s (NED, 우현 +); 새 active; active]'
'%  rl_ok = rl_mode >= 2  AND  active  AND  지령 나이 < rl_age_max  AND  (mode 1 Gate  OR  mode 4 Dock 이고 머문 시간 < rl_dock_T)'
'%  선회율은 선수각 지령으로 적분한다 — 켜지는 순간 현재 선수각에서 시작, 실제 선수각에서 rl_e_max 이상 벌어지지 않게.'
'%  rl_mode = 1 (개루프) 이면 계산 · 기록만 하고 rl_ok = 0 이라 제어기는 LOS 를 그대로 쓴다.'
'%  도킹은 DockRef 가 접근점에 세우고 선수를 맞춘 뒤(단계 2 도달, dk_st = DockRef 이전 상태)부터 RL — 학습 출발 자세와 같게.'
'%  P4 충돌 감시 — RL 도킹 중 선체 네 모서리 (지금 · dock_guard(1) 초 뒤 예측) 와 베이 벽 (칸막이 yb±4 · 뒷벽 북 29.8)'
'%  및 칸막이 끝 (북 22.5, yb±4) 사이 최소 여유 clr 가 dock_guard(2) (옆) · dock_guard(3) (뒷벽) 보다 작아지면'
'%  grd 래치 → 그 Dock 모드 동안 RL 을 끄고 위치제어 (DockRef 단계 2) 가 이어받는다.'
'%  P4 게이트 감시 — RL 게이트 중 선체 (지금 · gate_guard(1) 초 뒤 예측) 와 게이트 부표 12 개 (반지름 0.75) 의 최소 여유가'
'%  gate_guard(2) 밑이거나, 대지속력 gate_guard(3) 밑이 gate_guard(4) 초 이어지면 (부표에 박혀 멈춤) LOS 가 넘겨받고,'
'%  또 선수 앞 gate_guard(6) m 안, 옆 (반폭 + 부표 반지름 + gate_guard(7)) 안에 부표가 있으면 (충돌 진로) 넘김 —'
'%  1 s 예측만으로는 늦어 옆 부표를 끼고 크게 돌다 선미가 쓸림 (가제보 2026-11-27 G5 초록).'
'%  그때 지나던 게이트의 북 + gate_guard(5) 를 넘으면 다시 RL.'
'%  st = [나이; u; w; active; 적분 선수각; 직전 fresh; RL 도킹 시간; 도킹 준비 래치; 도킹 감시 래치;'
'%        게이트 감시 래치; 넘겨준 게이트 북; 멈춤 시간]'
'age = st_prev(1);  u = st_prev(2);  w = st_prev(3);  act = st_prev(4);  pint = st_prev(5);  fp = st_prev(6);  t4 = st_prev(7);  rdy = st_prev(8);  g4 = st_prev(9);'
'g1 = st_prev(10);  gn = st_prev(11);  tst = st_prev(12);'
'm = round(mode);'
'if m == 4'
'    if dk_st(1) >= 1.5'
'        rdy = 1;'
'    end'
'    if rdy > 0.5'
'        t4 = t4 + Ts;'
'    end'
'else'
'    t4 = 0;  rdy = 0;  g4 = 0;'
'end'
'%  충돌 감시 — 지금 자세와 Tp 초 뒤 예측 자세 둘 다'
'Tp = dock_guard(1);  ds = dock_guard(2);  dbk = dock_guard(3);'
'c = cos(psi);  s = sin(psi);'
'vn = u_b*c - v_b*s;  ve = u_b*s + v_b*c;'
'clr = 99;  bad = false;'
'for j = 1:2'
'    if j == 1, xc = x_n; yc = y_n; else, xc = x_n + vn*Tp; yc = y_n + ve*Tp; end'
'    for i = 1:4'
'        if i <= 2, a = 2.45; else, a = -2.45; end'
'        if i == 1 || i == 3, b = 1.23; else, b = -1.23; end'
'        cn = xc + a*c - b*s;  ce = yc + a*s + b*c;'
'        if cn > 22.5 - 0.6'
'            dl = min(ce - (yb - 4), (yb + 4) - ce);'
'            dk = 29.8 - cn;'
'            clr = min(clr, min(dl, dk));'
'            if dl < ds || dk < dbk, bad = true; end'
'        end'
'    end'
'    for q = 1:2'
'        if q == 1, te = yb - 4; else, te = yb + 4; end'
'        xb_ = c*(22.5 - xc) + s*(te - yc);  yb_ = -s*(22.5 - xc) + c*(te - yc);'
'        dt = max(abs(xb_) - 2.45, abs(yb_) - 1.23);'
'        clr = min(clr, dt);'
'        if dt < ds, bad = true; end'
'    end'
'end'
'if m == 4 && rdy > 0.5 && fp > 0.5 && bad'
'    g4 = 1;'
'end'
'%  게이트 감시'
'if m ~= 1'
'    g1 = 0;  tst = 0;'
'else'
'    Tg = gate_guard(1);  dgm = gate_guard(2);  vst = gate_guard(3);  Tst = gate_guard(4);  dps = gate_guard(5);'
'    cg = 99;  ahd = false;'
'    for j = 1:2'
'        if j == 1, xc = x_n; yc = y_n; else, xc = x_n + vn*Tg; yc = y_n + ve*Tg; end'
'        for k = 1:size(gate_c, 1)'
'            for q = 1:2'
'                if q == 1, be = gate_c(k,2) + 4.5; else, be = gate_c(k,2) - 4.5; end'
'                bx = c*(gate_c(k,1) - xc) + s*(be - yc);  by = -s*(gate_c(k,1) - xc) + c*(be - yc);'
'                ex = max(abs(bx) - 2.45, 0);  ey = max(abs(by) - 1.23, 0);'
'                cg = min(cg, sqrt(ex*ex + ey*ey) - 0.75);'
'                if j == 1 && bx > 0 && bx < gate_guard(6) && abs(by) < 1.23 + 0.75 + gate_guard(7)'
'                    ahd = true;'
'                end'
'            end'
'        end'
'    end'
'    clr = cg;'
'    if fp > 0.5 && x_n > gate_c(1,1) - 4 && sqrt(u_b*u_b + v_b*v_b) < vst'
'        tst = tst + Ts;'
'    else'
'        tst = 0;'
'    end'
'    if g1 < 0.5 && fp > 0.5 && (cg < dgm || tst >= Tst || ahd)'
'        g1 = 1;  tst = 0;'
'        gn = gate_c(end, 1);'
'        for k = size(gate_c, 1):-1:1'
'            if gate_c(k,1) > x_n - 2.45, gn = gate_c(k,1); end'
'        end'
'    end'
'    if g1 > 0.5 && x_n > gn + dps'
'        g1 = 0;'
'    end'
'end'
'grd = max(g1, g4);'
'if rl(1) > 0.5'
'    age = 0;  u = rl(2);  w = rl(3);'
'else'
'    age = age + Ts;'
'end'
'if rl(4) > 0.5'
'    act = rl(5);'
'end'
'%  rl_use = [게이트 도킹] — 구간마다 RL 을 켜고 끔'
'fresh = double(age < rl_age_max && act > 0.5 && ((m == 1 && rl_use(1) > 0.5 && g1 < 0.5) || (m == 4 && rl_use(2) > 0.5 && rdy > 0.5 && t4 < rl_dock_T && g4 < 0.5)));'
'if fp < 0.5'
'    pint = psi;'
'end'
'pint = pint + w*Ts;'
'e = atan2(sin(pint - psi), cos(pint - psi));'
'e = min(max(e, -rl_e_max), rl_e_max);'
'pint = psi + e;'
'psi_rl = atan2(sin(pint), cos(pint));'
'u_rl = u;  w_rl = w;'
'rl_ok = double(rl_mode >= 2 && fresh > 0.5);'
'st = [age; u; w; act; pint; fresh; t4; rdy; g4; g1; gn; tst];'
}, newline);
end

function addRlSub(m, pos)
%  /rl/command (Twist) · /rl/active (Bool) -> [새 지령; linear.x; angular.z; 새 active; data]
ss = [m '/RlSub'];
add_block('built-in/Subsystem', ss, 'Position', pos);
add_block('ros2lib/Subscribe', [ss '/SubCmd'], 'Position', [40 40 160 100]);
set_param([ss '/SubCmd'], 'topicSource', 'Specify your own', 'topic', '/rl/command', ...
          'messageType', 'geometry_msgs/Twist', 'sampleTime', 'Ts');
add_block('ros2lib/Subscribe', [ss '/SubAct'], 'Position', [40 160 160 220]);
set_param([ss '/SubAct'], 'topicSource', 'Specify your own', 'topic', '/rl/active', ...
          'messageType', 'std_msgs/Bool', 'sampleTime', 'Ts');
add_block('simulink/Signal Routing/Bus Selector', [ss '/SelCmd'], 'Position', [220 60 230 110]);
set_param([ss '/SelCmd'], 'OutputSignals', 'linear.x,angular.z');
add_block('simulink/Signal Routing/Bus Selector', [ss '/SelAct'], 'Position', [220 180 230 210]);
set_param([ss '/SelAct'], 'OutputSignals', 'data');
nm = {'D1','D2','D3','D4','D5'};
for k = 1:5
    add_block('simulink/Signal Attributes/Data Type Conversion', [ss '/' nm{k}], ...
              'Position', [280 20+k*40 320 45+k*40], 'OutDataTypeStr', 'double');
end
add_block('simulink/Signal Routing/Mux', [ss '/Mux'], 'Position', [380 40 385 260], 'Inputs', '5');
add_block('simulink/Sinks/Out1', [ss '/rl'], 'Position', [430 140 460 154]);
L(ss, 'SubCmd/1', 'D1/1');  L(ss, 'SubCmd/2', 'SelCmd/1');
L(ss, 'SelCmd/1', 'D2/1');  L(ss, 'SelCmd/2', 'D3/1');
L(ss, 'SubAct/1', 'D4/1');  L(ss, 'SubAct/2', 'SelAct/1');  L(ss, 'SelAct/1', 'D5/1');
for k = 1:5, L(ss, sprintf('%s/1', nm{k}), sprintf('Mux/%d', k)); end
L(ss, 'Mux/1', 'rl/1');
end

function addModePub(m, pos)
%  Stateflow 모드 -> /usv/mission/mode (std_msgs/Int32)
ss = [m '/ModePub'];
add_block('built-in/Subsystem', ss, 'Position', pos);
add_block('simulink/Sources/In1', [ss '/mode'], 'Position', [20 100 50 114]);
add_block('ros2lib/Blank Message', [ss '/Blank'], 'Position', [40 30 160 70]);
set_param([ss '/Blank'], 'entityType', 'std_msgs/Int32', 'messageType', 'std_msgs/Int32', 'SampleTime', 'Ts');
add_block('simulink/Signal Attributes/Data Type Conversion', [ss '/ToI'], ...
          'Position', [100 95 140 120], 'OutDataTypeStr', 'int32');
add_block('simulink/Signal Routing/Bus Assignment', [ss '/Asg'], 'Position', [220 40 230 120]);
set_param([ss '/Asg'], 'AssignedSignals', 'data');
add_block('ros2lib/Publish', [ss '/Pub'], 'Position', [290 60 410 100]);
set_param([ss '/Pub'], 'topicSource', 'Specify your own', 'topic', '/usv/mission/mode', ...
          'messageType', 'std_msgs/Int32');
L(ss, 'Blank/1', 'Asg/1');  L(ss, 'mode/1', 'ToI/1');  L(ss, 'ToI/1', 'Asg/2');
L(ss, 'Asg/1', 'Pub/1');
end

function c = dockSelCode()
c = strjoin({
'function [yb, bay_k, src, st] = DockSel(x_n, y_n, psi, mode, pl, st_prev, bay_east, dock_bay, dock_pl_n, dock_sel_tol, dock_sel_n, Ts)'
'%#codegen'
'%  목표 베이 고르기 (P4, 요구조건 A4 "베이 선택 일치"). 표식 색 · 모양 판정은 placard_judge.py 가 했다.'
'%  pl = [새 메시지; 일치 (1 색·모양 · 2 색만); 상대방위 deg; 고각 deg]'
'%  ToDock · Dock 모드에서 표식 방위로 동쪽 좌표 E = y + (dock_pl_n - x) tan(psi + beta) 를 내고,'
'%  가장 가까운 베이 중심과 dock_sel_tol 안이면 후보. 같은 후보가 dock_sel_n 번 이어지면 확정 (이후 고정).'
'%  확정 전에는 dock_bay 표 값 (src = 0). st = [확정 베이; 후보; 연속 수; 나이]'
'sel = st_prev(1);  cand = st_prev(2);  cnt = st_prev(3);  age = st_prev(4);'
'if pl(1) > 0.5'
'    age = 0;'
'else'
'    age = age + Ts;'
'end'
'm = round(mode);'
'if (m == 3 || m == 4) && sel < 0.5 && pl(1) > 0.5 && pl(2) > 0.5'
'    b = psi + pl(3)*pi/180;'
'    if cos(b) > 0.3 && x_n < dock_pl_n - 3'
'        E = y_n + (dock_pl_n - x_n) * tan(b);'
'        dbest = 1e9;  kb = 0;'
'        for k = 1:numel(bay_east)'
'            dd = abs(bay_east(k) - E);'
'            if dd < dbest'
'                dbest = dd;  kb = k;'
'            end'
'        end'
'        if dbest < dock_sel_tol'
'            if kb == cand'
'                cnt = cnt + 1;'
'            else'
'                cand = kb;  cnt = 1;'
'            end'
'            if cnt >= dock_sel_n'
'                sel = kb;'
'            end'
'        end'
'    end'
'end'
'if sel > 0.5'
'    kk = round(sel);  src = 1;'
'else'
'    kk = dock_bay;  src = 0;'
'end'
'yb = bay_east(kk);  bay_k = kk;'
'st = [sel; cand; cnt; age];'
}, newline);
end

function c = dockJudgeCode()
c = strjoin({
'function [dock_done, inbay, st] = DockJudge(x_n, y_n, psi, u, v, mode, yb, done_ref, st_prev, dock_judge_T, Ts)'
'%#codegen'
'%  도킹 성공 판정 (P4) — 선체 네 모서리 (4.9 x 2.46 m) 가 고른 베이 안 (북 22.5 ~ 29.8, 동 yb ± 4)'
'%  이고 대지속력 0.1 m/s 이하가 dock_judge_T 초 이어지면 끝. 위치제어 도킹(DockRef)의 판정도 그대로 받는다.'
'%  st = [유지 시간; mode_prev]'
't = st_prev(1);  mp = st_prev(2);'
'm = round(mode);'
'if m ~= mp'
'    t = 0;'
'end'
'c = cos(psi);  s = sin(psi);'
'inb = true;'
'for i = 1:4'
'    if i <= 2, a = 2.45; else, a = -2.45; end'
'    if i == 1 || i == 3, b = 1.23; else, b = -1.23; end'
'    cn = x_n + a*c - b*s;'
'    ce = y_n + a*s + b*c;'
'    if cn < 22.5 || cn > 29.8 || ce < yb - 4 || ce > yb + 4'
'        inb = false;'
'    end'
'end'
'inbay = double(inb);'
'if m == 4 && inb && sqrt(u*u + v*v) <= 0.1'
'    t = t + Ts;'
'else'
'    t = 0;'
'end'
'dock_done = double(done_ref > 0.5 || t >= dock_judge_T);'
'st = [t; m];'
}, newline);
end

function c = simPlacardCode()
c = strjoin({
'function pl = SimPlacard(x_n, y_n, psi, bay_east, dock_bay, dock_pl_n, cam_hfov_deg)'
'%#codegen'
'%  오프라인 전용 — 지정 표식(dock_bay 베이)이 화각 안이면 [1; 1; 방위; 5°] 를 낸다 (placard_judge.py 와 같은 꼴).'
'pl = [1; 0; 0; 0];'
'dN = dock_pl_n - x_n;  dE = bay_east(dock_bay) - y_n;'
'b = atan2(dE, dN) - psi;'
'b = atan2(sin(b), cos(b)) * 180/pi;'
'if abs(b) <= cam_hfov_deg/2 && dN > 1'
'    pl = [1; 1; b; 5];'
'end'
}, newline);
end

function c = simCamCode()
c = strjoin({
'function blob = SimCam(x_n, y_n, psi, search_c, cam_hfov_deg, cam_range)'
'%#codegen'
'%  오프라인 전용 — 카메라 대신, 탐색 부표 셋 중 화각·사거리 안에서 가장 크게 보일 것을 낸다.'
'%  면적은 가제보 실측(노랑 7497 px @ 약 8 m, 요구조건 7-2)에 거리 제곱 반비례로 맞춤.'
'%  blob = [새 메시지; 색 코드 (1 빨강 · 2 초록 · 3 노랑); 상대방위 deg; 면적 px]'
'best = 0;  code = 0;  bb = 0;'
'for k = 1:3'
'    dN = search_c(k, 1) - x_n;  dE = search_c(k, 2) - y_n;'
'    d  = sqrt(dN*dN + dE*dE);'
'    b  = atan2(dE, dN) - psi;'
'    b  = atan2(sin(b), cos(b)) * 180/pi;'
'    if abs(b) <= cam_hfov_deg/2 && d <= cam_range && d > 1'
'        a = 7497 * (8/d)^2;'
'        if a > best'
'            best = a;  code = k;  bb = b;'
'        end'
'    end'
'end'
'blob = [1; code; bb; best];'
}, newline);
end

function addPointSub(m, name, topic, pos)
%  geometry_msgs/Point 토픽을 받아 [새 메시지; x; y; z] 로 낸다 (탐색 blob · 도킹 표식)
ss = [m '/' name];
add_block('built-in/Subsystem', ss, 'Position', pos);
add_block('ros2lib/Subscribe', [ss '/Sub'], 'Position', [40 40 160 100]);
set_param([ss '/Sub'], 'topicSource', 'Specify your own', 'topic', topic, ...
          'messageType', 'geometry_msgs/Point', 'sampleTime', 'Ts');
add_block('simulink/Signal Attributes/Data Type Conversion', [ss '/ToD'], ...
          'Position', [220 35 260 65], 'OutDataTypeStr', 'double');
add_block('simulink/Signal Routing/Bus Selector', [ss '/Sel'], 'Position', [220 80 230 140]);
set_param([ss '/Sel'], 'OutputSignals', 'x,y,z');
add_block('simulink/Signal Routing/Mux', [ss '/Mux'], 'Position', [320 40 325 140], 'Inputs', '4');
add_block('simulink/Sinks/Out1', [ss '/out'], 'Position', [380 80 410 94]);
L(ss, 'Sub/1', 'ToD/1');  L(ss, 'Sub/2', 'Sel/1');
L(ss, 'ToD/1', 'Mux/1');
for k = 1:3, L(ss, sprintf('Sel/%d', k), sprintf('Mux/%d', k+1)); end
L(ss, 'Mux/1', 'out/1');
end

function c = dockCode()
c = strjoin({
'function [dx, dy, dpsi, dg, dock_done, exit_done, phase, st] = DockRef(x_n, y_n, psi, u, v, mode, st_prev, yb_sel, rl_ctl, dock_q)'
'%#codegen'
'%  전진 도킹 기준점 (W06 7단 TaskFront 를 상태기계에 맞게). P1 기준선 — P4 에서 RL 이 대신 몬다.'
'%    mode 4  phase 0 접근점으로 · 1 선수각 맞추고 멈춤 · 2 감속하며 전진 · 3 베이 안 정지'
'%    mode 5  접근점으로 후진 (선수각 유지)'
'%  dock_q = [정지점 북; 동; 접안 선수각; 접근거리; R_dock; R_stop; U_berth; R_brake; T_hold; R_exit; Ts]'
'%  st = [phase; t_hold; mode_prev]'
'%  P4 — 베이 동쪽 좌표는 DockSel 이 고른 yb_sel. RL 이 몰고 있으면(rl_ctl) 단계를 2 에 묶어 둔다'
'%  (RL 은 접근점 정렬 뒤에만 몰므로, 넘겨받으면 그 자리에서 베이 안 정지점으로 감속 전진 — 접근점으로 되돌아가지 않음)'
'xb = dock_q(1);  yb = yb_sel;  pd = dock_q(3);  La = dock_q(4);'
'Rd = dock_q(5);  Rs = dock_q(6);  Ub = dock_q(7);  Rb = dock_q(8);'
'Th = dock_q(9);  Rx = dock_q(10); Ts = dock_q(11);'
'ph = st_prev(1);  th = st_prev(2);  mp = st_prev(3);'
'm = round(mode);'
'if m ~= mp && m == 4'
'    ph = 0;  th = 0;'
'end'
'if m == 4 && rl_ctl > 0.5'
'    ph = 2;  th = 0;'
'end'
'ax = xb - La*cos(pd);'
'ay = yb - La*sin(pd);'
'dx = x_n;  dy = y_n;  dpsi = psi;  dg = 0;  dock_done = 0;  exit_done = 0;'
'spd = sqrt(u*u + v*v);'
'if m == 4'
'    if ph < 0.5'
'        dx = ax;  dy = ay;  dg = 1;'
'        da = sqrt((ax - x_n)^2 + (ay - y_n)^2);'
'        if da > 3'
'            dpsi = atan2(ay - y_n, ax - x_n);'
'        else'
'            dpsi = pd;'
'        end'
'        if da < Rd, ph = 1; end'
'    elseif ph < 1.5'
'        dx = ax;  dy = ay;  dpsi = pd;  dg = 1;'
'        e = atan2(sin(pd - psi), cos(pd - psi));'
'        if abs(e) < 5*pi/180 && abs(u) < 0.2, ph = 2; end'
'    elseif ph < 2.5'
'        dx = xb;  dy = yb;  dpsi = pd;'
'        db = sqrt((xb - x_n)^2 + (yb - y_n)^2);'
'        dg = min(1, max(db / Rb, 0.2));'
'        if db < Rs && spd < Ub, ph = 3; end'
'    else'
'        dx = xb;  dy = yb;  dpsi = pd;  dg = 1;'
'        if spd < 0.1'
'            th = th + Ts;'
'        else'
'            th = 0;'
'        end'
'        if th >= Th, dock_done = 1; end'
'    end'
'elseif m == 5'
'    dx = ax;  dy = ay;  dpsi = pd;  dg = 0.5;'
'    if sqrt((ax - x_n)^2 + (ay - y_n)^2) < Rx, exit_done = 1; end'
'end'
'phase = ph;'
'st = [ph; th; m];'
}, newline);
end

function c = holdCode()
c = strjoin({
'function [hold_ok, hold_t, st] = HoldJudge(x_n, y_n, u, v, mode, st_prev, hold_buoys, hold_R, hold_V, hold_T, Ts)'
'%#codegen'
'%  위치유지 판정 — 부표 중심 5 m 안 · 대지속력 0.1 m/s 이하가 연속 5 s (요구조건 3-2).'
'%  mode 2 = WP1, mode 11 = WP2. 벗어나면 0 부터 다시 센다.  st = [t; mode_prev]'
't = st_prev(1);  mp = st_prev(2);  m = round(mode);'
'k = 0;'
'if m == 2'
'    k = 1;'
'elseif m == 11'
'    k = 2;'
'end'
'if k == 0 || m ~= mp'
'    t = 0;'
'end'
'if k > 0'
'    d = sqrt((x_n - hold_buoys(k,1))^2 + (y_n - hold_buoys(k,2))^2);'
'    if d <= hold_R && sqrt(u*u + v*v) <= hold_V'
'        t = t + Ts;'
'    else'
'        t = 0;'
'    end'
'end'
'hold_t  = t;'
'hold_ok = double(t >= hold_T);'
'st = [t; m];'
}, newline);
end

function c = refCode()
c = strjoin({
'function [psi_ref, x_ref, y_ref, gate_p, gate_u, u_ref] = RefSelect(mode, psi_los, psi_lo, psi0, dx, dy, dpsi, dg, rl_ok, psi_rl, u_rl, hold_pts, hold_psi, uref_tab)'
'%#codegen'
'%  mode 로 지령을 고른다 (W08 ModeSwitch). 판단은 상태기계가 이미 끝냈다.'
'%    gate_u = 1  속도 지령 u_ref + 선수각 지령 (LOS · 로이터)'
'%    gate_p > 0  위치제어 (위치유지 · 도킹 · 탈출 · 종료)'
'%  선수각 고리는 어느 모드에서도 끊지 않는다.'
'm = min(max(round(mode), 1), numel(uref_tab));'
'psi_ref = psi_los;  x_ref = 0;  y_ref = 0;  gate_p = 0;  gate_u = 1;  u_ref = uref_tab(m);'
'if m == 2 || m == 11 || m == 13'
'    k = 1;'
'    if m == 11'
'        k = 2;'
'    elseif m == 13'
'        k = 3;'
'    end'
'    x_ref = hold_pts(k, 1);  y_ref = hold_pts(k, 2);  psi_ref = hold_psi(k);'
'    gate_p = 1;  gate_u = 0;'
'elseif m == 4 || m == 5'
'    x_ref = dx;  y_ref = dy;  psi_ref = dpsi;  gate_p = dg;  gate_u = 0;'
'elseif m >= 7 && m <= 9'
'    psi_ref = psi_lo;'
'end'
'%  P3 — 게이트 모드에서 RlSeam 이 허락하면 RL 지령 (선수각 · 속도) 으로 바꾼다. 그 밖은 위와 같음'
'if (m == 1 || m == 4) && rl_ok > 0.5'
'    psi_ref = psi_rl;  u_ref = u_rl;  gate_p = 0;  gate_u = 1;'
'end'
}, newline);
end

function c = outerCode()
c = strjoin({
'function [u_cmd, v_cmd] = OuterLoop(x_ref, y_ref, x_n, y_n, psi, gate_p, gate_u, u_ref, Kp_x, Kp_y, u_max, v_max)'
'%#codegen'
'%  위치 P → 선체고정 속도 지령 (W06 · W08 OuterLoop). u_cmd = 위치P·gate_p + u_ref·gate_u'
'eN = x_ref - x_n;'
'eE = y_ref - y_n;'
'e_x =  cos(psi)*eN + sin(psi)*eE;'
'e_y = -sin(psi)*eN + cos(psi)*eE;'
'uc = min(max(Kp_x*e_x, -u_max), u_max);'
'vc = min(max(Kp_y*e_y, -v_max), v_max);'
'u_cmd = uc*gate_p + u_ref*gate_u;'
'v_cmd = vc*gate_p;'
}, newline);
end

function c = headingCode()
c = strjoin({
'function N = HeadingPD(psi_ref, psi, r, Kp_psi, Kd_psi, N_max)'
'%#codegen'
'%  헤딩 P-D — N = Kp ssa(psi_ref - psi) - Kd r  (요각속도 되먹임, W04~W08)'
'e = atan2(sin(psi_ref - psi), cos(psi_ref - psi));'
'N = min(max(Kp_psi*e - Kd_psi*r, -N_max), N_max);'
}, newline);
end

function c = allocCode()
c = strjoin({
'function [FL, FR, FB] = Alloc(X, Y, N, valid, alloc_prm)'
'%#codegen'
'%  3 추진기 배분 (W06 allocFcn). 포화된 뒤의 FB 로 모멘트를 센다.'
'%  valid = 0 (가제보 첫 메시지 전) 이면 추력 0.'
'b = alloc_prm(1);  l3 = alloc_prm(2);  Fmax = alloc_prm(3);  Fbmax = alloc_prm(4);'
'FB = min(max(Y, -Fbmax), Fbmax);'
'M  = N - l3*FB;'
'FL = min(max(X/2 + M/(2*b), -Fmax), Fmax);'
'FR = min(max(X/2 - M/(2*b), -Fmax), Fmax);'
'if valid < 0.5'
'    FL = 0;  FR = 0;  FB = 0;'
'end'
}, newline);
end
