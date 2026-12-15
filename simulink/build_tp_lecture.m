function build_tp_lecture()
% BUILD_TP_LECTURE  텀프로젝트 모델 두 개를 9주차 모델에서 만든다.
%
%     TP_vrx.slx       가제보(haeyangnuri) 연동
%     TP_offline.slx   같은 모델에서 가제보 쪽 상자만 운동모델로 바꾼 쌍둥이
%
%   이 모델은 **새로 짓지 않는다.** 9주차 `W09_1_vrx.slx` 를 복사해 와서
%   9주차 빌더가 5주차 모델에 한 것과 똑같이 — 자리를 끊고 상자를 끼운다.
%
%       9주차   Guidance ─────────────────────> AvoidSeam -> InnerLoop ──────> CmdPublisher
%       텀      Guidance -> Mission -> RlSeam -> AvoidSeam -> InnerLoop ──────> CmdPublisher
%                  (8주차)   (8주차)   (새것)                  ↑ OuterLoop (8주차)
%
%   9주차에서 그대로 쓰는 상자    AvoidSeam · InnerLoop(헤딩 P-D · 속도 PI · 6주차 배분)
%                                 CmdPublisher · GoalPublisher · VizPublisher · AutoStop
%   8주차에서 가져오는 상자       Guidance (WpManager · LoiterVF · TurnCount · BerthRef)
%                                 Mission  (Stateflow MissionFSM · ModeSwitch)
%                                 OuterLoop (위치 P — 위치유지 · 도킹)
%   텀프로젝트에서 새로 생긴 상자 RlSeam            RL 지령 이음새 — AvoidSeam 과 같은 꼴
%                                 PerceptSubscriber 카메라 판정 토픽 둘 (탐색 색 · 도킹 표식)
%   바꿔 끼운 상자               PoseSubscriber    9주차는 odom, 텀프로젝트는 GPS·IMU
%                                                  (요구조건 3-2 위치유지 = GPS·IMU) —
%                                                  강의자료 TP_manual 의 Navigation 블록
%
%   원본(W08 · W09 · TP_manual) 은 건드리지 않는다. save_system 의 두 번째 인자는
%   "다른 이름으로 저장" 이다.
%
%   >> setup                % 경로 + tp_params
%   >> build_tp_lecture

here = fileparts(mfilename('fullpath'));
cd(here);  addpath(here);
evalin('base', 'tp_params');
lec = tp_course('10-주차별-강의자료');           % 강의 저장소 (WSL ~/Capstone-Design 또는 TP_COURSE_DIR)
W08 = fullfile(lec, 'W08_simulink', 'W08_3_dock_vrx.slx');
W09 = fullfile(lec, 'W09_simulink', 'W09_1_vrx.slx');
assert(isfile(W08) && isfile(W09), '강의자료 모델이 없다: %s', lec);

load_system('ros2lib');  load_system('sflib');
for x = {'W08_3_dock_vrx', 'W09_1_vrx', 'TP_vrx', 'TP_offline'}
    try, close_system(x{1}, 0); catch, end
end
load_system(W08);
load_system(fullfile(here, 'base', 'TP_manual_vrx.slx'));
load_system(fullfile(here, 'base', 'TP_manual_offline.slx'));

build_vrx(here, W09);
build_offline(here);

close_system('W08_3_dock_vrx', 0);
close_system('TP_manual_vrx', 0);
close_system('TP_manual_offline', 0);
fprintf('\n완료 — TP_vrx.slx · TP_offline.slx  (9주차 W09_1_vrx 에서)\n');
end

% =====================================================================
% 1) 복사하고, 9주차 상자 사이를 벌리고, 상자를 끼운다
% =====================================================================
function build_vrx(here, W09)
m = 'TP_vrx';
dst = fullfile(here, [m '.slx']);
if isfile(dst), delete(dst); end
load_system(W09);
save_system('W09_1_vrx', dst);          % 다른 이름으로 저장 — 원본 파일은 그대로다

% --- 1-1) 9주차 유도부를 8주차 것으로 -----------------------------------
%  9주차 Guidance 는 5주차 GuidanceLaw 하나 (웨이포인트 한 줄). 텀프로젝트는
%  모드마다 경로가 다르고 로이터 · 접안 기준점이 있다 — 8주차 Guidance 가 그 꼴이다.
%  9주차 Guidance 를 빼고 같은 자리에 8주차 Guidance 를 놓는다
pg = get_param([m '/Guidance'], 'Position');
unwire([m '/Guidance']);
delete_block([m '/Guidance']);
for t = {'Go_x_e', 'Go_y_e', 'Go_gate', 'Go_wp_idx'}       % 9주차 유도부 출력 태그 — 8주차 상자 안에 같은 것이 있다
    delete_block([m '/' t{1}]);
end

% --- 1-2) 사슬을 벌린다 — AvoidSeam 부터 오른쪽을 1000 px 옮긴다 ---------
shift_right(m, 480, 600, 1000);

add_block('W08_3_dock_vrx/Guidance', [m '/Guidance'], 'Position', [pg(1) pg(2) pg(1)+190 pg(2)+420]);
add_block('W08_3_dock_vrx/Mission',  [m '/Mission'],  'Position', [560 91 750 511]);
add_block('W08_3_dock_vrx/OuterLoop', [m '/OuterLoop'], 'Position', [1560 560 1750 840]);
%  9주차가 화면 가운데 둔 확인용 스코프 (oa · psi) 는 InnerLoop 아래로 비킨다
for b = find_system(m, 'SearchDepth', 1, 'Type', 'Block').'
    p = get_param(b{1}, 'Position');
    if p(1) >= 1000 && p(1) < 1600 && p(2) >= 600 && p(2) < 900
        set_param(b{1}, 'Position', p + [1000 400 1000 400]);
    end
end
set_param([m '/InnerLoop'], 'Position', [1975 39 2165 700]);
tpGuidance([m '/Guidance']);
tpMission([m '/Mission']);
tpOuterLoop([m '/OuterLoop']);
addRlSeam(m, [1060 117 1250 413]);
tpAvoidSeam([m '/AvoidSeam']);
tpInnerLoop([m '/InnerLoop']);

% --- 1-3) 항법 — odom 대신 GPS · IMU ----------------------------------
pp = get_param([m '/PoseSubscriber'], 'Position');
unwire([m '/PoseSubscriber']);
delete_block([m '/PoseSubscriber']);
for t = {'Go_x_n','Go_y_n','Go_psi','Go_u','Go_r','Go_beta','Go_chi','Go_U'}
    delete_block([m '/' t{1}]);
end
add_block('TP_manual_vrx/Navigation', [m '/PoseSubscriber'], 'Position', pp);
set_param([m '/PoseSubscriber'], 'BackgroundColor', get_param([m '/CmdPublisher'], 'BackgroundColor'));
addPerceptSub(m, [pp(1)+300 pp(2) pp(3)+300 pp(2)+200]);

% --- 1-4) 윗단 배선 -----------------------------------------------------
wireTop(m);

% --- 1-5) 발행 · 로깅 · 화면 · 멈춤 -------------------------------------
tpGoalPublisher([m '/GoalPublisher']);
tpVizPublisher([m '/VizPublisher']);
set_param([m '/AutoStop/Fr_gate'], 'GotoTag', 'valid');
delete_block([m '/Logging']);
addLogging(m, [500 1098 640 1168]);
delete_block([m '/Observe']);
addObserve(m, {'psi_ref','psi'; 'u_cmd','u'; '','mode'; '','rl_ok'; '','oa'; '','FB'}, [710 1098 880 1188]);
pa = get_param([m '/AutoStop'], 'Position');    % AutoStop 오른쪽에 (겹치지 않게)
addDriverView(m, [pa(3)+60 1098 pa(3)+230 1188]);   % 누가 모나 — RL · 위치제어 · LOS 를 스코프로
addGcs(m, [pa(3)+290 1098 pa(3)+460 1188]);          % GCS 창 (P5) — 위성지도 · 모드 · 실시간 플롯
addSettings(m, [250 -520 520 -380]);       % 사람이 바꾸는 값 (도킹 베이 · RL · 실행 시간 · 순간이동)

tidy(m);
setModel(m);
retitle(m);
save_system(m);
close_system(m);
close_system('W09_1_vrx', 0);
fprintf('  %s 생성 (W09_1_vrx 복사)\n', m);
end

% =====================================================================
% 2) 오프라인 쌍둥이 — 가제보와 말하는 상자만 바꾼다
% =====================================================================
function build_offline(here)
src = fullfile(here, 'TP_vrx.slx');
m = 'TP_offline';
dst = fullfile(here, [m '.slx']);
if isfile(dst), delete(dst); end
load_system(src);
save_system('TP_vrx', dst);

%  항법 · 추진기 토픽  →  강의자료 TP_manual 운동모델 (추력 셋을 받아 같은 태그를 낸다)
pc = get_param([m '/CmdPublisher'], 'Position');
unwire([m '/CmdPublisher']);   delete_block([m '/CmdPublisher']);
unwire([m '/PoseSubscriber']); delete_block([m '/PoseSubscriber']);
add_block('TP_manual_offline/MotionModel', [m '/MotionModel'], 'Position', pc);
L(m, 'Fr_FL/1', 'MotionModel/1');  L(m, 'Fr_FR/1', 'MotionModel/2');  L(m, 'Fr_FB/1', 'MotionModel/3');

%  보내는 토픽은 모두 뺀다 (가제보가 떠 있어도 오프라인이 추진기를 건드리지 않게)
delete_block([m '/GoalPublisher']);
delete_block([m '/VizPublisher']);

%  카메라 판정 토픽 → 기하로 흉내 (SimCam · SimPlacard)
pp = get_param([m '/PerceptSubscriber'], 'Position');
delete_block([m '/PerceptSubscriber']);
addSimPercept(m, pp);

%  RL · 회피 토픽 → 0 (구독 블록과 버스 고르기를 상수로)
stub_sub([m '/RlSeam'],    'CmdSub',  'SelCmd');
stub_sub([m '/RlSeam'],    'ActSub',  'SelAct');
stub_sub([m '/AvoidSeam'], 'CmdSub',  'SelCmd');
stub_sub([m '/AvoidSeam'], 'FlagSub', 'SelFlag');

setModel(m);
save_system(m);
close_system(m);
fprintf('  %s 생성 (TP_vrx 에서 토픽 상자만 바꿈)\n', m);
end

% =====================================================================
% GUIDANCE — 8주차 상자, 텀프로젝트에 맞게 고친 곳
% =====================================================================
function tpGuidance(g)
%  8주차 Guidance 의 함수 넷을 그대로 두고 **코드만** 텀프로젝트 것으로 바꾼다.
%    WpManager  웨이포인트 한 줄 → 모드마다 자기 경로 (경로표 wp_first · wp_cnt)
%    LoiterVF   **한 글자도 안 바꿈.** 중심 · 방향만 LoiterPick 이 모드에 맞춰 넣는다
%    TurnCount  로이터 모드 하나 → 탐색 모드 셋, 모드가 바뀌면 0 부터, 규정 방향으로 돈 각만
%    BerthRef   옆걸음 접안 → 전진 접안 (베이는 DockSel 이 카메라로 고름), 후진 탈출, RL 인계
%  새로 붙는 함수 셋
%    LoiterPick 탐색 부표 중심 · 선회 방향 고르기
%    SearchDir  카메라 색 판정 → 선회 방향 (P2)
%    DockSel    도킹 표식 판정 → 베이 (P4)

% ---- 입력 포트 · 쓰지 않는 출력 ----------------------------------------
%  8주차: 출력 3번 at_loiter (로이터 웨이포인트 도착). 텀프로젝트는 탐색이 **모드 차례**
%  (ToSearch 끝 = at_end) 로 시작하므로 뺀다
delete_line_any([g '/at_loiter']);
delete_block([g '/at_loiter']);
set_param([g '/at_end'], 'Port', '3');  set_param([g '/turns'], 'Port', '4');
set_param([g '/psi_dock'], 'Port', '5');  set_param([g '/gate_d'], 'Port', '6');

% ---- WpManager ---------------------------------------------------------
%  상수 블록 다섯은 8주차와 같은 자리 · 같은 이름이다. 값만 경로표로 바뀐다
set_param([g '/WPN'], 'Value', 'wp_north');
set_param([g '/WPE'], 'Value', 'wp_east');
set_param([g '/Dlt'], 'Value', 'delta_tab');
set_param([g '/Rsw'], 'Value', 'wp_R');
set_param([g '/LWP'], 'Value', 'wp_rng');
set_param([g '/IdxDly'], 'InitialCondition', 'pl_st0', 'SampleTime', 'Ts_ctrl');
unwire([g '/WpManager']);
setFcn([g '/WpManager'], wpManagerCode(), {'avoid_exit_e'});
addFrom(g, 'Fr_psi_wp', 'i_psi', [420 590 460 612]);
L(g, 'Fr_x_n_1/1', 'WpManager/1');  L(g, 'Fr_y_n_1/1', 'WpManager/2');  L(g, 'Fr_psi_wp/1', 'WpManager/3');
L(g, 'WPN/1', 'WpManager/4');  L(g, 'WPE/1', 'WpManager/5');  L(g, 'Dlt/1', 'WpManager/6');
L(g, 'Rsw/1', 'WpManager/7');  L(g, 'LWP/1', 'WpManager/8');  L(g, 'Fr_mode_1/1', 'WpManager/9');
L(g, 'IdxDly/1', 'WpManager/10');
L(g, 'WpManager/1', 'psi_los/1');  L(g, 'WpManager/2', 'Go_y_e/1');
L(g, 'WpManager/3', 'Go_wp_idx/1');  L(g, 'WpManager/4', 'at_end/1');
%  8주차는 구간 번호 하나를 태그(wp_idx)로 되돌렸다. 여기는 상태 묶음 st 를 같은 길로 (태그 wp_st)
delete_block_if([g '/Go_idx']);
set_param([g '/Fr_wp_idx'], 'GotoTag', 'wp_st', 'Name', 'Fr_wp_st');
addGoto(g, 'Go_wp_st', 'wp_st', [910 1000 950 1022]);
L(g, 'WpManager/5', 'Go_wp_st/1');

% ---- LoiterVF — 코드는 그대로, 중심 · 방향을 모드로 고른다 -----------------
for b = {'LCN', 'LCE', 'Pc'}
    delete_line_any([g '/' b{1}]);  delete_block([g '/' b{1}]);
end
set_param([g '/LRD'], 'Value', 'search_rd');
set_param([g '/LRD2'], 'Value', 'search_rd');
fcn(g, 'LoiterPick', [-180 1450 -20 1700], loiterPickCode(), {'search_c', 'search_pc'});
addFrom(g, 'Fr_mode_lp', 'i_mode', [-330 1470 -290 1492]);
addFrom(g, 'Fr_dir_lp',  'dir',    [-330 1520 -290 1542]);
L(g, 'Fr_mode_lp/1', 'LoiterPick/1');  L(g, 'Fr_dir_lp/1', 'LoiterPick/2');
L(g, 'LoiterPick/1', 'LoiterVF/3');  L(g, 'LoiterPick/2', 'LoiterVF/4');  L(g, 'LoiterPick/3', 'LoiterVF/6');

% ---- TurnCount — 탐색 모드 셋, 규정 방향 -------------------------------
setFcn([g '/TurnCount'], turnCountCode(), {});
addFrom(g, 'Fr_dir_tc', 'dir', [420 2215 460 2237]);
L(g, 'Fr_dir_tc/1', 'TurnCount/8');

% ---- BerthRef — 전진 접안 · 후진 탈출 · RL 인계 · 옆걸음 마무리 (dock_sway) -------------------------
%  출력 x_ref · y_ref 는 **접안 기준점** 이다. 위치유지 점과 섞이지 않도록
%  태그 이름을 x_dock · y_dock 으로 바꾼다 (고르는 것은 Mission 의 ModeSwitch)
set_param([g '/Go_x_ref'], 'GotoTag', 'x_dock', 'Name', 'Go_x_dock');
set_param([g '/Go_y_ref'], 'GotoTag', 'y_dock', 'Name', 'Go_y_dock');
set_param([g '/PhaseDly'], 'InitialCondition', 'dk_st0', 'SampleTime', 'Ts_ctrl');
unwire([g '/BerthRef']);
setFcn([g '/BerthRef'], berthRefCode(), {});
addFrom(g, 'Fr_v_br',  'v',      [420 750 460 772]);
addFrom(g, 'Fr_yb_br', 'yb_sel', [420 790 460 812]);
addFrom(g, 'Fr_rl_br', 'rl_ok',  [420 830 460 852]);
L(g, 'Fr_x_n_3/1', 'BerthRef/1');  L(g, 'Fr_y_n_3/1', 'BerthRef/2');  L(g, 'Fr_psi_1/1', 'BerthRef/3');
L(g, 'Fr_u_1/1', 'BerthRef/4');    L(g, 'Fr_mode_3/1', 'BerthRef/5'); L(g, 'DQ/1', 'BerthRef/6');
L(g, 'PhaseDly/1', 'BerthRef/7');  L(g, 'Fr_v_br/1', 'BerthRef/8');   L(g, 'Fr_yb_br/1', 'BerthRef/9');
L(g, 'Fr_rl_br/1', 'BerthRef/10');
L(g, 'BerthRef/1', 'Go_x_dock/1');  L(g, 'BerthRef/2', 'Go_y_dock/1');  L(g, 'BerthRef/3', 'psi_dock/1');
L(g, 'BerthRef/4', 'gate_d/1');     L(g, 'BerthRef/5', 'Go_phase/1');
addGoto(g, 'Go_dock_done_ref', 'dock_done_ref', [910 640 960 662]);
addGoto(g, 'Go_exit_done', 'exit_done', [910 680 960 702]);
L(g, 'BerthRef/6', 'Go_dock_done_ref/1');  L(g, 'BerthRef/7', 'Go_exit_done/1');
L(g, 'BerthRef/8', 'Go_ph_prev/1');          % 8주차처럼 태그 ph_prev -> Fr_ph_prev -> PhaseDly
addGoto(g, 'Go_ph_dly', 'ph_dly', [420 520 470 542]);   % 한 박자 늦은 단계 — RlSeam 이 정렬 끝을 본다
L(g, 'PhaseDly/1', 'Go_ph_dly/1');

% ---- 카메라 판정 둘 (P2 · P4) -------------------------------------------
fcn(g, 'SearchDir', [1150 1300 1350 1500], searchDirCode(), ...
    {'search_c','search_dir','blob_tol_deg','blob_max_dist','blob_min_area','blob_min_ratio','Ts'});
dly(g, 'SdDly', 'sd_st0', [1080 1520 1110 1550]);
addFrom(g, 'Fr_x_sd', 'i_x_n', [1040 1300 1080 1322]);  addFrom(g, 'Fr_y_sd', 'i_y_n', [1040 1330 1080 1352]);
addFrom(g, 'Fr_p_sd', 'i_psi', [1040 1360 1080 1382]);  addFrom(g, 'Fr_m_sd', 'i_mode', [1040 1390 1080 1412]);
addFrom(g, 'Fr_blob', 'blob',  [1040 1420 1080 1442]);
L(g, 'Fr_x_sd/1', 'SearchDir/1');  L(g, 'Fr_y_sd/1', 'SearchDir/2');  L(g, 'Fr_p_sd/1', 'SearchDir/3');
L(g, 'Fr_m_sd/1', 'SearchDir/4');  L(g, 'Fr_blob/1', 'SearchDir/5');  L(g, 'SdDly/1', 'SearchDir/6');
L(g, 'SearchDir/4', 'SdDly/1');
addGoto(g, 'Go_dir', 'dir', [1420 1300 1470 1322]);  addGoto(g, 'Go_dir_src', 'dir_src', [1420 1350 1470 1372]);
addGoto(g, 'Go_seen_c', 'seen_c', [1420 1400 1470 1422]);
L(g, 'SearchDir/1', 'Go_dir/1');  L(g, 'SearchDir/2', 'Go_dir_src/1');  L(g, 'SearchDir/3', 'Go_seen_c/1');

fcn(g, 'DockSel', [1150 500 1350 700], dockSelCode(), ...
    {'bay_east','dock_bay','dock_pl_n','dock_sel_tol','dock_sel_n','rl_dock_from','Ts'});
dly(g, 'DsDly', 'ds_st0', [1080 720 1110 750]);
addFrom(g, 'Fr_x_ds', 'i_x_n', [1040 500 1080 522]);  addFrom(g, 'Fr_y_ds', 'i_y_n', [1040 530 1080 552]);
addFrom(g, 'Fr_p_ds', 'i_psi', [1040 560 1080 582]);  addFrom(g, 'Fr_m_ds', 'i_mode', [1040 590 1080 612]);
addFrom(g, 'Fr_pl',   'placard', [1040 620 1080 642]);
L(g, 'Fr_x_ds/1', 'DockSel/1');  L(g, 'Fr_y_ds/1', 'DockSel/2');  L(g, 'Fr_p_ds/1', 'DockSel/3');
L(g, 'Fr_m_ds/1', 'DockSel/4');  L(g, 'Fr_pl/1', 'DockSel/5');    L(g, 'DsDly/1', 'DockSel/6');
L(g, 'DockSel/4', 'DsDly/1');
addGoto(g, 'Go_yb_sel', 'yb_sel', [1420 500 1470 522]);  addGoto(g, 'Go_bay_sel', 'bay_sel', [1420 550 1470 572]);
addGoto(g, 'Go_bay_src', 'bay_src', [1420 600 1470 622]);
L(g, 'DockSel/1', 'Go_yb_sel/1');  L(g, 'DockSel/2', 'Go_bay_sel/1');  L(g, 'DockSel/3', 'Go_bay_src/1');

note(g, [1150 80], sprintf(['8주차 Guidance — 함수 넷의 이름 · 자리 · 상수 블록은 그대로, 코드만 텀프로젝트로.\n' ...
    '  WpManager  모드마다 자기 경로 (wp_rng = [wp_first; wp_cnt])\n' ...
    '  LoiterVF   한 글자도 안 바꿈 — 중심 · 방향은 LoiterPick 이 모드로 고름\n' ...
    '  TurnCount  탐색 모드 셋 (7 · 8 · 9), 모드가 바뀌면 0 부터, 규정 방향으로 돈 각만\n' ...
    '  BerthRef   RL 인계 · 옆걸음 마무리 (6 선회 · 7 옆걸음 · 3 정지 · 4 옆걸음 탈출) 또는 전진 접안\n' ...
    '새로 붙은 것 (오른쪽)\n' ...
    '  SearchDir  카메라 색 판정 → 선회 방향 (P2)\n' ...
    '  DockSel    도킹 표식 판정 → 베이 (P4)']));
end

% =====================================================================
% MISSION — 8주차 상자: Stateflow 상태기계 + ModeSwitch
% =====================================================================
function tpMission(s)
%  8주차: 상태 넷 (WpFollow · Loiter · Dock · Finish).  텀프로젝트: 상태 열셋.
%  "판단(차트)과 조건 계산(MATLAB Function)을 나눈다" 는 8주차 원칙대로
%  조건 계산 둘 (HoldJudge 위치유지 · DockJudge 베이 안 정지) 을 차트 앞에 붙인다.

delete_line_any([s '/at_loiter']);  delete_block([s '/at_loiter']);
set_param([s '/at_end'], 'Port', '3');  set_param([s '/turns'], 'Port', '4');
set_param([s '/psi_dock'], 'Port', '5');  set_param([s '/gate_d'], 'Port', '6');
for b = {'Fr_phase', 'Go_gate_p', 'Go_gate_u', 'Go_psi_ref'}
    delete_line_any([s '/' b{1}]);  delete_block([s '/' b{1}]);
end
A = find_system(s, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'annotation');   % 8주차 상태 넷 설명 — 아래에서 새로 단다
for i = 1:numel(A), try, delete(A(i)); catch, end, end
%  상태기계를 다시 짓는다 (8주차 차트와 같은 설정 — Classic, MATLAB 액션, DISCRETE)
pc = get_param([s '/MissionFSM'], 'Position');
delete_line_any([s '/MissionFSM']);  delete_block([s '/MissionFSM']);
addChart(s, [pc(1) pc(2) pc(3) pc(4)+120]);
set_param([s '/Req'], 'Value', 'search_turns');
set_param([s '/ModeDly'], 'SampleTime', 'Ts_ctrl');

%  조건 계산 둘
fcn(s, 'HoldJudge', [-260 380 -60 520], holdCode(), {'hold_buoys','hold_R','hold_V','hold_T','Ts'});
dly(s, 'HjDly', 'hj_st0', [-330 540 -300 570]);
for k = 1:4
    t = {'x_n','y_n','u','v'};
    addFrom(s, ['Fr_hj_' t{k}], t{k}, [-400 375+k*25 -360 395+k*25]);
    L(s, sprintf('Fr_hj_%s/1', t{k}), sprintf('HoldJudge/%d', k));
end
addFrom(s, 'Fr_hj_mode', 'mode', [-400 505 -360 527]);
L(s, 'Fr_hj_mode/1', 'HoldJudge/5');  L(s, 'HjDly/1', 'HoldJudge/6');  L(s, 'HoldJudge/3', 'HjDly/1');
addGoto(s, 'Go_hold_t', 'hold_t', [0 450 50 472]);  L(s, 'HoldJudge/2', 'Go_hold_t/1');

fcn(s, 'DockJudge', [-260 620 -60 820], dockJudgeCode(), {'dock_judge_T','Ts'});
dly(s, 'DjDly', 'dj_st0', [-330 840 -300 870]);
t = {'x_n','y_n','psi','u','v','mode','yb_sel','dock_done_ref'};
for k = 1:numel(t)
    addFrom(s, ['Fr_dj_' t{k}], t{k}, [-420 600+k*25 -360 620+k*25]);
    L(s, sprintf('Fr_dj_%s/1', t{k}), sprintf('DockJudge/%d', k));
end
L(s, 'DjDly/1', 'DockJudge/9');  L(s, 'DockJudge/3', 'DjDly/1');
addGoto(s, 'Go_inbay', 'inbay', [0 700 50 722]);  L(s, 'DockJudge/2', 'Go_inbay/1');
addFrom(s, 'Fr_exit_done', 'exit_done', [80 330 120 352]);

%  RL 도킹을 WP1 에서 바로 (rl_dock_from = 2) — ToDock 을 "RL 출발점에 서기" 로 바꾸고 그 끝을 at_end 로
fcn(s, 'Wp1Prep', [-260 960 -60 1200], wp1PrepCode(), {'rl_dock_from','wp1_rl','wp1_wait','hold_pts','Ts','wp1_aim','bay_east','dock_pl_n','cam_hfov_deg','wp1_aim_mg'});
dly(s, 'WrDly', 'wr_st0', [-330 1220 -300 1250]);
t = {'x_n','y_n','psi','u','v','mode','bay_sel','bay_src'};
for k = 1:numel(t)
    addFrom(s, ['Fr_wr_' t{k}], t{k}, [-420 940+k*25 -360 960+k*25]);
    L(s, sprintf('Fr_wr_%s/1', t{k}), sprintf('Wp1Prep/%d', k));
end
L(s, 'at_end/1', 'Wp1Prep/9');  L(s, 'WrDly/1', 'Wp1Prep/10');  L(s, 'Wp1Prep/4', 'WrDly/1');

%  차트 입력: at_end · hold_ok · turns · req_turns · dock_done · exit_done
L(s, 'Wp1Prep/1', 'MissionFSM/1');  L(s, 'HoldJudge/1', 'MissionFSM/2');
L(s, 'turns/1', 'MissionFSM/3');   L(s, 'Req/1', 'MissionFSM/4');
L(s, 'DockJudge/1', 'MissionFSM/5');  L(s, 'Fr_exit_done/1', 'MissionFSM/6');
L(s, 'MissionFSM/1', 'ModeDly/1');

%  ModeSwitch — 8주차 것에 위치유지 점 · 모드별 속력을 더함
unwire([s '/ModeSwitch']);
setFcn([s '/ModeSwitch'], modeSwitchCode(), {'hold_pts', 'hold_psi', 'uref_tab', 'rl_dock_from'});
set_param([s '/ModeSwitch'], 'Position', [490 270 670 560]);
addFrom(s, 'Fr_x_dock', 'x_dock', [380 470 420 492]);
addFrom(s, 'Fr_y_dock', 'y_dock', [380 500 420 522]);
L(s, 'ModeDly/1', 'ModeSwitch/1');  L(s, 'psi_los/1', 'ModeSwitch/2');  L(s, 'psi_lo/1', 'ModeSwitch/3');
L(s, 'psi_dock/1', 'ModeSwitch/4'); L(s, 'gate_d/1', 'ModeSwitch/5');
L(s, 'Fr_x_dock/1', 'ModeSwitch/6');  L(s, 'Fr_y_dock/1', 'ModeSwitch/7');
L(s, 'Wp1Prep/2', 'ModeSwitch/8');    L(s, 'Wp1Prep/3', 'ModeSwitch/9');  L(s, 'Wp1Prep/5', 'ModeSwitch/10');

%  출력 — 8주차는 gate_p · gate_u 둘 (선수각은 태그). 이음새 사슬(→ RlSeam → AvoidSeam)
%  에 선수각을 **선으로** 넘기려고 psi_ref 를 1번 포트로 낸다
add_block('simulink/Sinks/Out1', [s '/psi_ref'], 'Position', [750 233 780 247], 'Port', '1');
set_param([s '/gate_p'], 'Port', '2');  set_param([s '/gate_u'], 'Port', '3');
add_block('simulink/Sinks/Out1', [s '/u_ref'], 'Position', [750 483 780 497], 'Port', '4');
L(s, 'ModeSwitch/1', 'psi_ref/1');  L(s, 'ModeSwitch/2', 'gate_p/1');  L(s, 'ModeSwitch/3', 'gate_u/1');
L(s, 'ModeSwitch/6', 'u_ref/1');
addGoto(s, 'Go_x_ref', 'x_ref', [750 420 800 442]);  addGoto(s, 'Go_y_ref', 'y_ref', [750 450 800 472]);
L(s, 'ModeSwitch/4', 'Go_x_ref/1');  L(s, 'ModeSwitch/5', 'Go_y_ref/1');
note(s, [0 -150], sprintf(['8주차 Mission — 판단(차트)과 조건 계산(MATLAB Function)을 나눈다.\n' ...
    '  MissionFSM  Stateflow 13 상태, 앞 상태의 조건이 서면 다음 상태로 (en: mode = k 만, 8주차와 같은 설정)\n' ...
    '  HoldJudge   위치유지 판정 — 부표 5 m 안 · 0.1 m/s 이하 5 s (요구조건 3-2)\n' ...
    '  DockJudge   베이 안 정지 판정 — 선체 네 모서리가 베이 안 · 0.1 m/s 이하 3 s\n' ...
    '  ModeSwitch  8주차 것 + 위치유지 점 셋 · 모드별 속력 u_ref']));
end

% =====================================================================
% OUTERLOOP — 8주차 상자. 상수 u_ref 를 모드별 속력 입력으로
% =====================================================================
function tpOuterLoop(s)
p = get_param([s '/URf'], 'Position');
delete_line_any([s '/URf']);  delete_block([s '/URf']);
add_block('simulink/Sources/In1', [s '/u_ref'], 'Position', [p(1) p(2)+5 p(1)+30 p(2)+19], 'Port', '8');
L(s, 'u_ref/1', 'GateFwd/1');
end

% =====================================================================
% AVOIDSEAM — 9주차 그대로 + 설정 블록 켬/끔 (P6, 2026-12-01)
% =====================================================================
function tpAvoidSeam(s)
%  9주차 Take = oa_flag AND 신선 (0.5 s 안). 여기에 avoid_on (설정 블록 '장애물 회피기') 을 하나 더 AND —
%  끄면 회피 노드가 떠 있어도 Avoid 는 지그재그 LOS 로 돈다. 회피 노드 (ros/tp_avoid/obs_avoid.py) 는 mode 12 에서만 깃발을 세운다
n = numel(get_param([s '/Take'], 'PortHandles').Inport);
set_param([s '/Take'], 'Inputs', num2str(n + 1));
p = get_param([s '/Take'], 'Position');
add_block('simulink/Sources/Constant', [s '/AvoidOn'], 'Value', 'avoid_on', 'OutDataTypeStr', 'boolean', ...
          'SampleTime', 'Ts_ctrl', 'Position', [p(1)-120 p(4)+20 p(1)-60 p(4)+45]);
L(s, 'AvoidOn/1', sprintf('Take/%d', n + 1));
note(s, [p(1)-160 p(4)+70], sprintf(['텀프로젝트 (P6): Take 에 AvoidOn (설정 블록 ''장애물 회피기'') 을 더 AND.\n' ...
    '회피 노드 obs_avoid.py — VFH + 격자 기억 + 경계 가상벽 + 라이다 벽 끝 찾기, mode 12 에서만 깃발']));
end

% =====================================================================
% RLSEAM — 9주차 AvoidSeam 과 같은 꼴의 이음새
% =====================================================================
function addRlSeam(m, pos)
% 이음새 — 포트 psi_cmd, gate_p -> psi_ref, gate_p, rl_ok, u_rl
%
%   AvoidSeam 이 "파이썬 회피기의 방위각을 쓸까" 를 고르듯, 이것은 "파이썬 RL 정책의
%   지령을 쓸까" 를 고른다. 블록 차례도 같다 — 구독 · 나이(Age) · 신선(Fresh) ·
%   그리고(Take) · 고르기(Pick).
%   다른 것 셋
%     (1) 정책은 **선회율**을 보낸다 (방위각이 아니라). RateToPsi 가 지금 선수각에서
%         적분해 방위각 지령으로 만든다 — 가제보 odom 과 GPS·IMU 항법의 좌표 차를 피하려고
%     (2) 깃발이 하나 더 있다 — Allow. 쓸 모드인가(게이트 1 · 도킹 4), 도킹이면 접근점
%         정렬을 마쳤는가, 그리고 도킹 **충돌 감시** (도크 벽에 닿을 것 같으면 끔). 게이트는 순수 RL, G6 만 충돌 감시 (부딪힐 것 같으면 그 게이트만 LOS)
%     (3) RL 이 몰면 위치제어 문 gate_p 를 닫는다 (옆걸음 PI 와 싸우지 않게)
s = [m '/RlSeam'];
add_block('built-in/Subsystem', s, 'Position', pos, ...
          'BackgroundColor', get_param([m '/AvoidSeam'], 'BackgroundColor'));
outp = {'psi_ref', 'gate_p', 'rl_ok', 'u_rl'};
add_block('simulink/Sources/In1', [s '/psi_cmd'],   'Position', [60 240 90 254], 'Port', '1');
add_block('simulink/Sources/In1', [s '/gate_p_in'], 'Position', [60 600 90 614], 'Port', '2');
oy = [190 610 480 40];
for k = 1:4
    add_block('simulink/Sinks/Out1', [s '/' outp{k}], 'Position', [1260 oy(k) 1290 oy(k)+14], 'Port', num2str(k));
end

% ---- 정책 지령 : /rl/command (linear.x = 속력, angular.z = 선회율) -------
add_block('ros2lib/Subscribe', [s '/CmdSub'], 'Position', [80 50 210 170]);
set_param([s '/CmdSub'], 'topicSource', 'Specify your own', 'topic', '/rl/command', ...
          'messageType', 'geometry_msgs/Twist', 'sampleTime', 'Ts_ctrl');
add_block('simulink/Signal Routing/Goto', [s '/Go_new'], 'GotoTag', 'rl_new', 'Position', [240 78 320 102]);
add_block('simulink/Signal Routing/Bus Selector', [s '/SelCmd'], 'Position', [380 100 430 160]);
set_param([s '/SelCmd'], 'OutputSignals', 'linear.x,angular.z');
L(s, 'CmdSub/1', 'Go_new/1');  L(s, 'CmdSub/2', 'SelCmd/1');

% ---- 정책이 켜져 있나 : /rl/active ---------------------------------------
add_block('ros2lib/Subscribe', [s '/ActSub'], 'Position', [80 300 210 360]);
set_param([s '/ActSub'], 'topicSource', 'Specify your own', 'topic', '/rl/active', ...
          'messageType', 'std_msgs/Bool', 'sampleTime', 'Ts_ctrl');
add_block('simulink/Signal Routing/Bus Selector', [s '/SelAct'], 'Position', [380 320 430 360]);
set_param([s '/SelAct'], 'OutputSignals', 'data');
add_block('simulink/Sinks/Terminator', [s '/ActNew'], 'Position', [240 305 260 325]);
L(s, 'ActSub/1', 'ActNew/1');  L(s, 'ActSub/2', 'SelAct/1');

% ---- 그 말이 아직 유효한가 (AvoidSeam 과 같은 블록) ----------------------
add_block('simulink/Sources/Constant', [s '/One'], 'Value', '1', 'Position', [360 408 440 432]);
add_block('simulink/Signal Routing/From', [s '/Fr_new'], 'GotoTag', 'rl_new', 'Position', [430 448 510 472]);
add_block('simulink/Discrete/Discrete-Time Integrator', [s '/Age'], 'Position', [540 380 620 500]);
set_param([s '/Age'], 'IntegratorMethod', 'Integration: Forward Euler', ...
    'SampleTime', 'Ts_ctrl', 'ExternalReset', 'level', 'InitialCondition', '0');   % AvoidSeam 과 같이 0 — 되묶기가 이 값으로 돌린다
add_block('simulink/Sources/Constant', [s '/TimeOut'], 'Value', 'rl_age_max', 'Position', [540 548 640 572]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [s '/Fresh'], ...
          'Operator', '<', 'Position', [660 420 700 480]);
L(s, 'One/1', 'Age/1');  L(s, 'Fr_new/1', 'Age/2');  L(s, 'Age/1', 'Fresh/1');  L(s, 'TimeOut/1', 'Fresh/2');

% ---- 쓸 차례인가 · 닿을 것 같은가 (텀프로젝트) ----------------------------
fcn(s, 'Allow', [540 650 740 900], allowCode(), ...
    {'rl_mode','rl_use','rl_dock_T','dock_guard','gate_c','hold_buoys','wp1_guard_r','gate_guard','gate_guard_k','Ts'});
t = {'mode','ph_dly','x_n','y_n','psi','u','v','yb_sel'};
for k = 1:numel(t)
    addFrom(s, ['Fr_al_' t{k}], t{k}, [400 640+k*28 460 660+k*28]);
    L(s, sprintf('Fr_al_%s/1', t{k}), sprintf('Allow/%d', k));
end
add_block('simulink/Discrete/Unit Delay', [s '/RlDly'], 'InitialCondition', '0', ...
          'SampleTime', 'Ts_ctrl', 'Position', [460 930 490 960]);
add_block('simulink/Discrete/Unit Delay', [s '/AlDly'], 'InitialCondition', 'zeros(6,1)', ...
          'SampleTime', 'Ts_ctrl', 'Position', [460 980 490 1010]);
L(s, 'RlDly/1', 'Allow/9');  L(s, 'AlDly/1', 'Allow/10');  L(s, 'Allow/4', 'AlDly/1');

% ---- 셋을 함께 묻는다 -----------------------------------------------------
add_block('simulink/Logic and Bit Operations/Logical Operator', [s '/Take'], ...
          'Operator', 'AND', 'Inputs', '3', 'Position', [810 320 850 400]);
add_block('simulink/Signal Attributes/Data Type Conversion', [s '/ToD'], ...
          'OutDataTypeStr', 'double', 'Position', [900 342 950 378]);
L(s, 'SelAct/1', 'Take/1');  L(s, 'Fresh/1', 'Take/2');  L(s, 'Allow/1', 'Take/3');
L(s, 'Take/1', 'ToD/1');  L(s, 'ToD/1', 'RlDly/1');

% ---- 선회율 → 방위각 지령 --------------------------------------------------
fcn(s, 'RateToPsi', [560 90 720 230], rateToPsiCode(), {'rl_e_max', 'rl_lead', 'Ts'});
addFrom(s, 'Fr_rp_psi', 'psi', [460 175 500 197]);
add_block('simulink/Discrete/Unit Delay', [s '/PsiDly'], 'InitialCondition', '0', ...
          'SampleTime', 'Ts_ctrl', 'Position', [460 225 490 255]);
L(s, 'SelCmd/2', 'RateToPsi/1');  L(s, 'Fr_rp_psi/1', 'RateToPsi/2');
L(s, 'RlDly/1', 'RateToPsi/3');   L(s, 'PsiDly/1', 'RateToPsi/4');  L(s, 'RateToPsi/2', 'PsiDly/1');

% ---- 고른다 (AvoidSeam 의 Pick 과 같은 스위치) ------------------------------
add_block('simulink/Signal Routing/Switch', [s '/Pick'], 'Position', [1020 70 1060 310]);
set_param([s '/Pick'], 'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');
L(s, 'RateToPsi/1', 'Pick/1');  L(s, 'ToD/1', 'Pick/2');  L(s, 'psi_cmd/1', 'Pick/3');
L(s, 'Pick/1', 'psi_ref/1');
add_block('simulink/Sources/Constant', [s '/Zero'], 'Value', '0', 'Position', [900 540 950 560]);
add_block('simulink/Signal Routing/Switch', [s '/PickGp'], 'Position', [1020 520 1060 700]);
set_param([s '/PickGp'], 'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');
L(s, 'Zero/1', 'PickGp/1');  L(s, 'ToD/1', 'PickGp/2');  L(s, 'gate_p_in/1', 'PickGp/3');
L(s, 'PickGp/1', 'gate_p/1');
L(s, 'ToD/1', 'rl_ok/1');  L(s, 'SelCmd/1', 'u_rl/1');

% ---- 로그 태그 --------------------------------------------------------------
G = {'rl_u','SelCmd/1'; 'rl_w','SelCmd/2'; 'rl_guard','Allow/2'; 'dock_clr','Allow/3'};
for k = 1:size(G, 1)
    addGoto(s, ['Go_' G{k,1}], G{k,1}, [1120 760+k*35 1180 782+k*35]);
    set_param([s '/Go_' G{k,1}], 'Tag', '');      % 로그 태그는 오른쪽 아래에 모아 둔다 (snug 하지 않음)
    L(s, G{k,2}, ['Go_' G{k,1} '/1']);
end
add_block('simulink/Signal Attributes/Data Type Conversion', [s '/ActD'], ...
          'OutDataTypeStr', 'double', 'Position', [600 300 640 320]);
addGoto(s, 'Go_rl_active', 'rl_active', [680 298 740 322]);
L(s, 'SelAct/1', 'ActD/1');  L(s, 'ActD/1', 'Go_rl_active/1');

note(s, [80 1080], sprintf(['RL 이음새 — 9주차 AvoidSeam 과 같은 꼴 (구독 · Age · Fresh · Take · Pick).\n\n' ...
    '  Take = active AND (지령이 끊긴 지 rl_age_max 초보다 적다) AND Allow\n' ...
    '  Allow = 쓸 모드 (게이트 1 · 도킹 4, rl_use) AND 도킹 접근점 정렬 끝 AND 도킹 충돌 감시 통과\n' ...
    '  Pick 의 2번(Take) 이 0.5 이상이면 1번(RL 방위각), 아니면 3번(Mission 의 지령)\n\n' ...
    '토픽 둘 — 받기만 한다 (정책은 WSL 의 rl_pilot.py)\n' ...
    '  /rl/command  geometry_msgs/Twist  linear.x = 속력 [m/s], angular.z = 선회율 [rad/s, NED 우현 +]\n' ...
    '  /rl/active   std_msgs/Bool        정책이 돌고 있으면 true\n\n' ...
    '게이트 — 순수 RL, G6 만 충돌 감시 (1 s 예측 부표 여유 · 앞 충돌 진로 · 멈춤 → G6 지날 때까지 LOS)\n' ...
    '도킹 충돌 감시 (P4) — 1 s 예측 벽 여유 → 위치제어 (BerthRef 단계 2)']));
end

% =====================================================================
% INNERLOOP — 9주차 상자 그대로 + 두 가지
% =====================================================================
function tpInnerLoop(s)
%  (1) 속력 지령 — 9주차는 상수 u_ref. 텀프로젝트는 OuterLoop 의 u_cmd 이고,
%      RL 이 몰면 정책의 u_rl. 9주차 PickU (회피 속력) 앞에 같은 꼴의 PickRL 을 하나 더 둔다
%  (2) 옆힘 Y — 9주차는 "Y 에 들어오는 선 하나만 갈아 끼우면 된다" 며 Y_zero 로 비워 둔 자리.
%      위치유지 · 도킹에 8주차 옆걸음 PI (SumV → GateSway → PI_v) 를 그 자리에 끼운다
add_block('simulink/Sources/In1', [s '/u_cmd'], 'Position', [40 560 75 590], 'Port', '8');
add_block('simulink/Sources/In1', [s '/rl_ok'], 'Position', [40 610 75 640], 'Port', '9');
add_block('simulink/Sources/In1', [s '/u_rl'],  'Position', [40 660 75 690], 'Port', '10');
add_block('simulink/Sources/In1', [s '/v_cmd'], 'Position', [40 710 75 740], 'Port', '11');
add_block('simulink/Sources/In1', [s '/v'],     'Position', [40 760 75 790], 'Port', '12');
add_block('simulink/Sources/In1', [s '/gate_p'], 'Position', [40 810 75 840], 'Port', '13');

delete_line_any([s '/u_ref']);  delete_block([s '/u_ref']);
add_block('simulink/Signal Routing/Switch', [s '/PickRL'], 'Position', [120 470 160 550]);
set_param([s '/PickRL'], 'Criteria', 'u2 >= Threshold', 'Threshold', '0.5');
L(s, 'u_rl/1', 'PickRL/1');  L(s, 'rl_ok/1', 'PickRL/2');  L(s, 'u_cmd/1', 'PickRL/3');
L(s, 'PickRL/1', 'PickU/3');
addGoto(s, 'Go_u_cmd', 'u_cmd', [300 470 350 492]);
L(s, 'PickU/1', 'Go_u_cmd/1');

delete_line_any([s '/Y_zero']);  delete_block([s '/Y_zero']);
add_block('W08_3_dock_vrx/InnerLoop/SumV',     [s '/SumV'],     'Position', [240 720 260 740]);
add_block('W08_3_dock_vrx/InnerLoop/GateSway', [s '/GateSway'], 'Position', [295 715 340 750]);
add_block('W08_3_dock_vrx/InnerLoop/PI_v',     [s '/PI_v'],     'Position', [420 700 490 760]);
L(s, 'v_cmd/1', 'SumV/1');  L(s, 'v/1', 'SumV/2');  L(s, 'SumV/1', 'GateSway/1');
%  (3) 게이트 옆미끄러짐 잡기 (2026-11-30, 사용자) — 게이트(mode 1) 에서도 옆걸음 PI 를 켜고 v_cmd = 0
%      (게이트에선 OuterLoop 가 v_cmd = 0). 선회 때 바깥으로 미끄러지는 것을 선수추진기가 잡는다.
%      어디로 갈지는 그대로 RL (선수각 · 속력) — 코스 좌표를 쓰지 않는다. gate_sway = 0 이면 전과 같음
fcn(s, 'SwayGate', [120 800 230 860], strjoin({
    'function g = SwayGate(gate_p, mode, gate_sway, avoid_sway)'
    '%#codegen'
    '%  옆걸음 PI 를 켤 정도: 위치제어 문 gate_p, 게이트 모드에서 gate_sway 가 켜졌으면 1'
    '%  장애물 구간 (Avoid 12) 에서 avoid_sway 가 켜졌으면 1 (P6, 2026-12-01 — 막대 끝 선회 때 옆미끄러짐 0.42 m/s)'
    'g = gate_p;'
    'if gate_sway > 0.5 && round(mode) == 1'
    '    g = 1;'
    'end'
    'if avoid_sway > 0.5 && round(mode) == 12'
    '    g = 1;'
    'end'
    }, newline), {'gate_sway', 'avoid_sway'});
addFrom(s, 'Fr_mode_sw', 'mode', [40 860 75 882]);
L(s, 'gate_p/1', 'SwayGate/1');  L(s, 'Fr_mode_sw/1', 'SwayGate/2');
L(s, 'SwayGate/1', 'GateSway/2');  L(s, 'GateSway/1', 'PI_v/1');  L(s, 'PI_v/1', 'Alloc/2');
%  선수추진기가 요 모멘트를 함께 내므로 한계는 8주차 식 (2 F_max b + F_bow_max l_bow)
set_param([s '/SatN'], 'UpperLimit', 'N_max', 'LowerLimit', '-N_max');
%  (4) 게이트 헤딩 게인 배수 (2026-11-30, 사용자 "헤딩 돌리는 게 늦다") — 게이트(mode 1) 에서만
%      SumN (= Kp_psi·e − Kd_psi·r) 에 gate_psi_k 를 곱한다. P · D 를 같은 배로 → 빨라지고 감쇠는 √k 배.
%      가제보 실측: 지령보다 1.1 ~ 1.35 s 늦고 후면 추력차는 평균 30 ~ 120 N (한계 1000 N) — 힘은 남는다
delete_line(s, 'SumN/1', 'SatN/1');
p = get_param([s '/SatN'], 'Position');
add_block('simulink/Math Operations/Product', [s '/PsiGainMul'], 'Position', [p(1)-60 p(2)-5 p(1)-30 p(4)+5]);
fcn(s, 'PsiGain', [p(1)-200 p(4)+30 p(1)-90 p(4)+80], strjoin({
    'function k = PsiGain(mode, psi_k_tab)'
    '%#codegen'
    '%  헤딩 PD 출력 배수 — 모드별 (게이트 · 도킹 · 웨이포인트 · 선회, tp_params 의 psi_k_tab), 위치유지는 1'
    'k = psi_k_tab(min(max(round(mode), 1), numel(psi_k_tab)));'
    }, newline), {'psi_k_tab'});
L(s, 'SumN/1', 'PsiGainMul/1');  L(s, 'Fr_mode_sw/1', 'PsiGain/1');
L(s, 'PsiGain/1', 'PsiGainMul/2');  L(s, 'PsiGainMul/1', 'SatN/1');
%      (2026-12-01) 도킹 · 웨이포인트 이동 · 탐색 선회에도 배수 — 모드별 표 psi_k_tab
%  (5) 게이트 속도 게인 배수 (2026-12-01, 사용자) — 게이트(mode 1) 에서만 속도 오차 SurgeErr (= 지령 − u) 에
%      gate_u_k 를 곱해 PI_u 에 넣는다 (같은 날 도킹 · 웨이포인트 · 선회도 — u_k_tab). Kp_u · Ki_u 를 같은 배로 키우는 것과 같다 (역계산 anti-windup 은 그대로)
delete_line(s, 'SurgeErr/1', 'PI_u/1');
p = get_param([s '/PI_u'], 'Position');
add_block('simulink/Math Operations/Product', [s '/UGainMul'], 'Position', [p(1)-60 p(2)-5 p(1)-30 p(2)+25]);
fcn(s, 'UGain', [p(1)-200 p(2)+40 p(1)-90 p(2)+90], strjoin({
    'function k = UGain(mode, u_k_tab)'
    '%#codegen'
    '%  속도 PI 입력 배수 — 모드별 (게이트 · 도킹 · 웨이포인트 · 선회, tp_params 의 u_k_tab), 위치유지는 1'
    'k = u_k_tab(min(max(round(mode), 1), numel(u_k_tab)));'
    }, newline), {'u_k_tab'});
L(s, 'SurgeErr/1', 'UGainMul/1');  L(s, 'Fr_mode_sw/1', 'UGain/1');
L(s, 'UGain/1', 'UGainMul/2');  L(s, 'UGainMul/1', 'PI_u/1');
end

% =====================================================================
% 윗단 배선
% =====================================================================
function wireTop(m)
%  태그 Froms (8주차 · 9주차와 같은 꼴: Fr_<태그>)
F = @(nm, tag, x, y) addFrom(m, nm, tag, [x y x+70 y+25]);
F('Fr_mode_g', 'mode', -85, 330);  F('Fr_psi_g', 'psi', -85, 380);  F('Fr_u_g', 'u', -85, 430);
L(m, 'Fr_x_n/1', 'Guidance/1');  L(m, 'Fr_y_n/1', 'Guidance/2');  L(m, 'Fr_mode_g/1', 'Guidance/3');
L(m, 'Fr_psi_g/1', 'Guidance/4'); L(m, 'Fr_u_g/1', 'Guidance/5');
for k = 1:6, L(m, sprintf('Guidance/%d', k), sprintf('Mission/%d', k)); end
L(m, 'Guidance/1', 'Go_psi_los/1');
L(m, 'Mission/1', 'RlSeam/1');  L(m, 'Mission/2', 'RlSeam/2');
L(m, 'RlSeam/1', 'AvoidSeam/1');
%  멀리 가는 것은 9주차처럼 태그로 — "태그를 신호 옆에 모아 꺾임을 없앨 것" (교수 지시 2026-10-01)
GT = {'Mission', 3, 'gate_u'; 'Mission', 4, 'u_ref'; 'RlSeam', 2, 'gate_p'; 'RlSeam', 3, 'rl_ok'; 'RlSeam', 4, 'u_rl'};
for k = 1:size(GT, 1)
    addGoto(m, ['Go_' GT{k,3}], GT{k,3}, [0 0 80 25]);
    L(m, sprintf('%s/%d', GT{k,1}, GT{k,2}), ['Go_' GT{k,3} '/1']);
end
%  OuterLoop — 8주차처럼 입력 전부 태그 (x_ref, y_ref, x_n, y_n, psi, gate_p, gate_u, u_ref)
tg = {'x_ref','y_ref','x_n','y_n','psi','gate_p','gate_u','u_ref'};
for k = 1:numel(tg)
    F(['Fr_' tg{k} '_o'], tg{k}, 0, 0);  L(m, ['Fr_' tg{k} '_o/1'], sprintf('OuterLoop/%d', k));
end
%  InnerLoop — 9주차 1~7번은 그대로, 8~13번이 텀프로젝트
set_param([m '/Fr_gate'], 'GotoTag', 'valid', 'Name', 'Fr_valid');   % 9주차 gate(경로 끝 정지) 자리에 항법 유효 깃발
tg = {9, 'rl_ok'; 10, 'u_rl'; 12, 'v'; 13, 'gate_p'};
for k = 1:size(tg, 1)
    F(['Fr_' tg{k,2} '_i'], tg{k,2}, 0, 0);  L(m, ['Fr_' tg{k,2} '_i/1'], sprintf('InnerLoop/%d', tg{k,1}));
end
L(m, 'OuterLoop/1', 'InnerLoop/8');  L(m, 'OuterLoop/2', 'InnerLoop/11');
addGoto(m, 'Go_v_cmd', 'v_cmd', [0 0 80 25]);
L(m, 'OuterLoop/2', 'Go_v_cmd/1');
end

% =====================================================================
% 토픽 상자 — 받기 (카메라 판정) · 보내기 (모드)
% =====================================================================
function addPerceptSub(m, pos)
%  파이썬 판정 노드 둘이 낸 결과를 받는다. 둘 다 geometry_msgs/Point 하나라
%  같은 네 블록짜리 줄이다 (9주차 VizPublisher 의 줄과 같은 꼴, 방향만 반대).
%    /tp/search/blob    search_color.py   x = 색 (1 빨강 · 2 초록 · 3 노랑), y = 방위 deg, z = 면적 px
%    /tp/dock/placard   placard_judge.py  x = 일치 (1 색·모양 · 2 색만),   y = 방위 deg, z = 고각 deg
%  태그 blob · placard = [새 메시지; x; y; z]
s = [m '/PerceptSubscriber'];
add_block('built-in/Subsystem', s, 'Position', pos, ...
          'BackgroundColor', get_param([m '/CmdPublisher'], 'BackgroundColor'));
rows = {'blob', '/tp/search/blob'; 'placard', '/tp/dock/placard'};
for k = 1:2
    dy = (k-1)*200;  tg = rows{k,1};
    add_block('ros2lib/Subscribe', [s '/Sub_' tg], 'Position', [60 80+dy 190 160+dy]);
    set_param([s '/Sub_' tg], 'topicSource', 'Specify your own', 'topic', rows{k,2}, ...
              'messageType', 'geometry_msgs/Point', 'sampleTime', 'Ts_ctrl');
    add_block('simulink/Signal Attributes/Data Type Conversion', [s '/New_' tg], ...
              'OutDataTypeStr', 'double', 'Position', [260 80+dy 300 100+dy]);
    add_block('simulink/Signal Routing/Bus Selector', [s '/Sel_' tg], 'Position', [260 120+dy 270 170+dy]);
    set_param([s '/Sel_' tg], 'OutputSignals', 'x,y,z');
    add_block('simulink/Signal Routing/Mux', [s '/Mux_' tg], 'Inputs', '4', 'Position', [360 80+dy 365 170+dy]);
    addGoto(s, ['Go_' tg], tg, [420 115+dy 480 137+dy]);
    L(s, sprintf('Sub_%s/1', tg), sprintf('New_%s/1', tg));  L(s, sprintf('Sub_%s/2', tg), sprintf('Sel_%s/1', tg));
    L(s, sprintf('New_%s/1', tg), sprintf('Mux_%s/1', tg));
    for j = 1:3, L(s, sprintf('Sel_%s/%d', tg, j), sprintf('Mux_%s/%d', tg, j+1)); end
    L(s, sprintf('Mux_%s/1', tg), sprintf('Go_%s/1', tg));
end
note(s, [60 480], sprintf(['카메라 판정 받기 — 파이썬은 판정만, 제어는 시뮬링크 (요구조건 C2)\n' ...
    '  /tp/search/blob   search_color.py   x 색 · y 방위 · z 면적\n' ...
    '  /tp/dock/placard  placard_judge.py  x 일치 · y 방위 · z 고각']));
end

function addSimPercept(m, pos)
%  오프라인 전용 — 카메라가 없으니 같은 꼴의 관측을 기하로 만든다
s = [m '/SimCamera'];
add_block('built-in/Subsystem', s, 'Position', pos, ...
          'BackgroundColor', get_param([m '/Logging'], 'BackgroundColor'));
t = {'x_n','y_n','psi'};
for k = 1:3, addFrom(s, ['Fr_' t{k}], t{k}, [40 60+k*40 100 80+k*40]); end
fcn(s, 'SimCam', [200 80 360 200], simCamCode(), {'search_c','cam_hfov_deg','cam_range'});
fcn(s, 'SimPlacard', [200 260 360 380], simPlacardCode(), {'bay_east','dock_bay','dock_pl_n','cam_hfov_deg'});
for k = 1:3
    L(s, sprintf('Fr_%s/1', t{k}), sprintf('SimCam/%d', k));
    L(s, sprintf('Fr_%s/1', t{k}), sprintf('SimPlacard/%d', k));
end
addGoto(s, 'Go_blob', 'blob', [420 130 480 152]);   L(s, 'SimCam/1', 'Go_blob/1');
addGoto(s, 'Go_placard', 'placard', [420 310 480 332]);  L(s, 'SimPlacard/1', 'Go_placard/1');
end

function tpGoalPublisher(s)
%  9주차: 구간 번호 idx 의 **끝점** wp(idx+1) (5주차 GuidanceLaw 는 구간 번호를 냈다).
%  텀프로젝트 WpManager 는 쫓는 점의 번호 자체를 낸다 → wp(idx). 원점 보정은 0
%  (텀프로젝트 NED 는 월드 원점 기준이다 — tp_params 머리글)
setFcn([s '/Goal'], [ ...
'function [ex, ey] = Goal(idx, wn, we, orgN, orgE)'                            newline ...
'%#codegen'                                                                    newline ...
'% 지금 쫓는 웨이포인트를 월드 ENU 로 바꾼다.'                                 newline ...
'%   들어오는 것  idx  WpManager 가 쫓고 있는 **점 번호** (경로표 wp_tab 의 줄)' newline ...
'%   나가는 것    ex   ENU x = 동,   ey   ENU y = 북'                           newline ...
''                                                                             newline ...
'n = numel(wn);'                                                               newline ...
'k = min(max(round(idx), 1), n);   % 9주차는 +1 (구간 번호) — 여기는 점 번호' newline ...
''                                                                             newline ...
'ex = we(k) + orgE;'                                                           newline ...
'ey = wn(k) + orgN;'], {});
end

function tpVizPublisher(s)
%  9주차 그림용 발행 두 줄에 **모드** 한 줄을 더한다 — rl_pilot.py 가 어느 정책
%  (게이트 · 도킹) 을 돌릴지 이것으로 안다
dy = 400;
addFrom(s, 'Fr_mode', 'mode', [60 100+dy 150 125+dy]);
add_block('simulink/Signal Attributes/Data Type Conversion', [s '/ToI'], ...
          'OutDataTypeStr', 'int32', 'Position', [190 100+dy 240 125+dy]);
add_block('ros2lib/Blank Message', [s '/Blank_mode'], 'Position', [300 90+dy 400 130+dy]);
set_param([s '/Blank_mode'], 'entityType', 'std_msgs/Int32', 'messageType', 'std_msgs/Int32', 'SampleTime', 'Ts_ctrl');
add_block('simulink/Signal Routing/Bus Assignment', [s '/Asg_mode'], 'Position', [480 80+dy 560 170+dy]);
set_param([s '/Asg_mode'], 'AssignedSignals', 'data');
add_block('ros2lib/Publish', [s '/Pub_mode'], 'Position', [660 100+dy 780 140+dy]);
set_param([s '/Pub_mode'], 'topicSource', 'Specify your own', 'topic', '/usv/mission/mode', ...
          'messageType', 'std_msgs/Int32');
L(s, 'Blank_mode/1', 'Asg_mode/1');  L(s, 'Fr_mode/1', 'ToI/1');  L(s, 'ToI/1', 'Asg_mode/2');
L(s, 'Asg_mode/1', 'Pub_mode/1');
%  도킹 목표 표식 — 설정 블록의 베이 → tp_params 의 dock_target (10·색 + 모양)
dy = 520;
add_block('simulink/Sources/Constant', [s '/DockTarget'], 'Value', 'dock_target', ...
          'OutDataTypeStr', 'int32', 'Position', [130 100+dy 240 125+dy]);
add_block('ros2lib/Blank Message', [s '/Blank_tgt'], 'Position', [300 90+dy 400 130+dy]);
set_param([s '/Blank_tgt'], 'entityType', 'std_msgs/Int32', 'messageType', 'std_msgs/Int32', 'SampleTime', 'Ts_ctrl');
add_block('simulink/Signal Routing/Bus Assignment', [s '/Asg_tgt'], 'Position', [480 80+dy 560 170+dy]);
set_param([s '/Asg_tgt'], 'AssignedSignals', 'data');
add_block('ros2lib/Publish', [s '/Pub_tgt'], 'Position', [660 100+dy 780 140+dy]);
set_param([s '/Pub_tgt'], 'topicSource', 'Specify your own', 'topic', '/tp/dock/target', ...
          'messageType', 'std_msgs/Int32');
L(s, 'Blank_tgt/1', 'Asg_tgt/1');  L(s, 'DockTarget/1', 'Asg_tgt/2');  L(s, 'Asg_tgt/1', 'Pub_tgt/1');
%  빨강 잃으면 제자리 선회 켬/끔 — 설정 블록 → tp_params 의 rl_recover → rl_pilot.py (2026-12-01)
dy = 640;
add_block('simulink/Sources/Constant', [s '/RlRecover'], 'Value', 'rl_recover', ...
          'OutDataTypeStr', 'int32', 'Position', [130 100+dy 240 125+dy]);
add_block('ros2lib/Blank Message', [s '/Blank_rec'], 'Position', [300 90+dy 400 130+dy]);
set_param([s '/Blank_rec'], 'entityType', 'std_msgs/Int32', 'messageType', 'std_msgs/Int32', 'SampleTime', 'Ts_ctrl');
add_block('simulink/Signal Routing/Bus Assignment', [s '/Asg_rec'], 'Position', [480 80+dy 560 170+dy]);
set_param([s '/Asg_rec'], 'AssignedSignals', 'data');
add_block('ros2lib/Publish', [s '/Pub_rec'], 'Position', [660 100+dy 780 140+dy]);
set_param([s '/Pub_rec'], 'topicSource', 'Specify your own', 'topic', '/rl/recover', ...
          'messageType', 'std_msgs/Int32');
L(s, 'Blank_rec/1', 'Asg_rec/1');  L(s, 'RlRecover/1', 'Asg_rec/2');  L(s, 'Asg_rec/1', 'Pub_rec/1');
%  장애물 구간 속력 상한 — 설정 블록 → tp_params 의 avoid_u → obs_avoid.py (2026-12-02)
dy = 760;
add_block('simulink/Sources/Constant', [s '/AvoidU'], 'Value', 'avoid_u', ...
          'OutDataTypeStr', 'double', 'Position', [130 100+dy 240 125+dy]);
add_block('ros2lib/Blank Message', [s '/Blank_au'], 'Position', [300 90+dy 400 130+dy]);
set_param([s '/Blank_au'], 'entityType', 'std_msgs/Float64', 'messageType', 'std_msgs/Float64', 'SampleTime', 'Ts_ctrl');
add_block('simulink/Signal Routing/Bus Assignment', [s '/Asg_au'], 'Position', [480 80+dy 560 170+dy]);
set_param([s '/Asg_au'], 'AssignedSignals', 'data');
add_block('ros2lib/Publish', [s '/Pub_au'], 'Position', [660 100+dy 780 140+dy]);
set_param([s '/Pub_au'], 'topicSource', 'Specify your own', 'topic', '/tp/avoid/umax', ...
          'messageType', 'std_msgs/Float64');
L(s, 'Blank_au/1', 'Asg_au/1');  L(s, 'AvoidU/1', 'Asg_au/2');  L(s, 'Asg_au/1', 'Pub_au/1');
note(s, [60 1040], sprintf(['텀프로젝트 — 네 줄 더함\n' ...
    '  /usv/mission/mode  std_msgs/Int32  Stateflow 모드 (rl_pilot.py 가 1 게이트 · 4 도킹 정책을 고름)\n' ...
    '  /tp/dock/target    std_msgs/Int32  도킹 목표 표식 = 10·색 + 모양 (설정 블록의 베이에서)\n' ...
    '                     색 1 빨강 2 초록 3 파랑 4 노랑 5 주황 · 모양 1 삼각형 2 원형 3 네모\n' ...
    '                     placard_judge.py · rl_pilot.py 가 받아 찾을 표식을 바꾼다\n' ...
    '  /rl/recover        std_msgs/Int32  빨강 잃으면 제자리 선회 1 켬 · 0 끔 (설정 블록에서, rl_pilot.py 가 받음)\n' ...
    '  /tp/avoid/umax     std_msgs/Float64  장애물 구간 속력 상한 [m/s] (설정 블록에서, obs_avoid.py 가 받음)']));
end

function addSettings(m, pos)
%  설정 블록 — 사람이 바꾸는 값을 한곳에 (더블클릭 대화상자). 포트 없음.
%  InitFcn (tp_init) · tp_run 이 tp_settings 로 읽어 tp_params 에 넘긴다
s = [m '/설정'];
add_block('built-in/Subsystem', s, 'Position', pos, 'BackgroundColor', 'yellow');
note(s, [40 40], sprintf(['빈 상자 — 값은 마스크 (더블클릭) 에 있다.\n' ...
    'tp_init (InitFcn) · tp_run 이 tp_settings.m 으로 읽는다']));
mk = Simulink.Mask.create(s);
mk.Type = '텀프로젝트 설정';
mk.Description = sprintf(['값을 바꾸고 확인 → 재생 버튼. 실행할 때 tp_params 기본값 위에 덮인다.\n' ...
    'MATLAB 에서: set_param(''%s/설정'', ''dock_bay'', ''3 동쪽 — 빨강 삼각형'')\n' ...
    'VRX 는 먼저 가제보 + 보조 노드 (bash tools/vrx_up.sh) 를 띄워 둔다.'], m);
bays = {'1 서쪽 — 파랑 네모', '2 가운데 — 초록 원형', '3 동쪽 — 빨강 삼각형'};
mk.addParameter('Type', 'popup', 'Name', 'dock_bay', 'Prompt', '도킹 목표 베이 (지정 표식)', ...
                'TypeOptions', bays, 'Value', bays{3}, 'Evaluate', 'off');   % 기본값 = 사용자 설정 (2026-12-01)
rlm = {'2 폐루프 — RL 이 몬다', '1 개루프 — RL 지령은 기록만, LOS 가 몬다', '0 끔'};
mk.addParameter('Type', 'popup', 'Name', 'rl_mode', 'Prompt', 'RL 모드', ...
                'TypeOptions', rlm, 'Value', rlm{1}, 'Evaluate', 'off');
mk.addParameter('Type', 'checkbox', 'Name', 'rl_gate', 'Prompt', 'RL 게이트 (끄면 LOS)', 'Value', 'on', 'Evaluate', 'off');
mk.addParameter('Type', 'checkbox', 'Name', 'rl_dock', 'Prompt', 'RL 도킹 (끄면 위치제어)', 'Value', 'on', 'Evaluate', 'off');
mk.addParameter('Type', 'checkbox', 'Name', 'dock_guard_on', 'Prompt', 'RL 도킹 충돌 감시 (벽에 가까우면 위치제어로)', ...
                'Value', 'off', 'Evaluate', 'off');
mk.addParameter('Type', 'checkbox', 'Name', 'dock_in_on', 'Prompt', 'RL 도킹: 베이 안에 다 들어가면 위치제어로 (뒷벽에서 띄워 재정렬)', ...
                'Value', 'on', 'Evaluate', 'off');
mk.addParameter('Type', 'checkbox', 'Name', 'gate_guard_on', 'Prompt', 'G6 충돌 감시 (부딪힐 것 같을 때만 LOS)', ...
                'Value', 'on', 'Evaluate', 'off');
mk.addParameter('Type', 'checkbox', 'Name', 'rl_recover', 'Prompt', 'RL 게이트: 빨강 잃으면 제자리 선회 (빨강 · 초록 보이면 RL)', ...
                'Value', 'on', 'Evaluate', 'off');
mk.addParameter('Type', 'edit', 'Name', 'gate_psi_k', 'Prompt', '게이트 헤딩 게인 배수 (1 = 기본)', ...
                'Value', '2.5', 'Evaluate', 'off');
mk.addParameter('Type', 'edit', 'Name', 'gate_u_k', 'Prompt', '게이트 속도 게인 배수 (1 = 기본)', ...
                'Value', '1.5', 'Evaluate', 'off');
kn = {'dock_psi_k', '도킹 헤딩 게인 배수 (Dock · DockExit)', '7'; 'dock_u_k', '도킹 속도 게인 배수', '0.5'; ...
      'wp_psi_k', '웨이포인트 이동 헤딩 게인 배수 (ToDock · ToSearch · ToWP2 · Avoid)', '2'; 'wp_u_k', '웨이포인트 이동 속도 게인 배수', '2'; ...
      'turn_psi_k', '탐색 선회 헤딩 게인 배수 (빨강 · 초록 · 노랑)', '8'; 'turn_u_k', '탐색 선회 속도 게인 배수', '8'};
for i = 1:size(kn, 1)
    mk.addParameter('Type', 'edit', 'Name', kn{i,1}, 'Prompt', kn{i,2}, 'Value', kn{i,3}, 'Evaluate', 'off');
end
mk.addParameter('Type', 'edit', 'Name', 'turn_u', 'Prompt', '탐색 선회 속력 [m/s] (게인 배수는 이 값을 따라가는 빠르기)', ...
                'Value', '1.5', 'Evaluate', 'off');   % 2026-12-02
mk.addParameter('Type', 'checkbox', 'Name', 'gate_sway', 'Prompt', '게이트 옆미끄러짐 잡기 (선수추진기)', ...
                'Value', 'on', 'Evaluate', 'off');
mk.addParameter('Type', 'checkbox', 'Name', 'wp1_aim', 'Prompt', 'WP1 위치유지 · RL 도킹 출발 때 선수를 목표 표식 쪽으로 (끄면 북향)', ...
                'Value', 'on', 'Evaluate', 'off');   % 2026-12-02 사용자
mk.addParameter('Type', 'checkbox', 'Name', 'dock_sway', 'Prompt', '도킹 옆걸음 마무리 — RL 이 베이 앞까지, 위치제어가 서향으로 돌려 순수 옆걸음 진입 · 탈출 (끄면 전진 접안)', ...
                'Value', 'on', 'Evaluate', 'off');   % 2026-12-07 사용자 (B3)
frm = {'1 접근점 — 베이 앞 9 m 에서 정렬한 뒤', '2 WP1 — 위치유지 원에서 바로'};
mk.addParameter('Type', 'popup', 'Name', 'rl_dock_from', 'Prompt', 'RL 도킹 시작 자리', ...
                'TypeOptions', frm, 'Value', frm{2}, 'Evaluate', 'off');
mk.addParameter('Type', 'edit', 'Name', 'rl_dock_T', 'Prompt', 'RL 도킹 시간 한계 [s]', 'Value', '90', 'Evaluate', 'off');
mk.addParameter('Type', 'edit', 'Name', 'T_end', 'Prompt', '실행 시간 [s] (규정 900)', 'Value', '500', 'Evaluate', 'off');
mk.addParameter('Type', 'checkbox', 'Name', 'avoid_on', 'Prompt', '장애물 회피기 (끄면 지그재그 LOS)', ...
                'Value', 'on', 'Evaluate', 'off');   % 2026-12-01 P6
mk.addParameter('Type', 'edit', 'Name', 'avoid_u', 'Prompt', '장애물 구간 속력 상한 [m/s] (회피 노드에 보냄)', ...
                'Value', '1.5', 'Evaluate', 'off');   % 2026-12-02
mk.addParameter('Type', 'checkbox', 'Name', 'avoid_sway', 'Prompt', '장애물 구간 옆미끄러짐 잡기 (선수추진기)', ...
                'Value', 'on', 'Evaluate', 'off');   % 2026-12-01 P6
seg = {'1 처음부터 — 출발선 · 게이트', '2 장애물부터 — WP2 북쪽에서 (ToWP2 → HoldWP2 → Avoid)'};
mk.addParameter('Type', 'popup', 'Name', 'start_seg', 'Prompt', '시작 구간', ...
                'TypeOptions', seg, 'Value', seg{1}, 'Evaluate', 'off');   % 2026-12-01 P6 시험용
mk.addParameter('Type', 'checkbox', 'Name', 'vrx_teleport', 'Prompt', 'VRX: 시작 전 배를 시작 자리 (출발선 · WP2 북쪽) 로 순간이동', ...
                'Value', 'on', 'Evaluate', 'off');
mk.addParameter('Type', 'checkbox', 'Name', 'gcs_on', 'Prompt', 'GCS 창 (위성지도 · 모드 · 실시간 플롯 D4~D7, 모니터링 전용)', ...
                'Value', 'on', 'Evaluate', 'off');   % 2026-12-07 P5
mk.addParameter('Type', 'checkbox', 'Name', 'llm_on', 'Prompt', '가산 F1 — LLM 임무 지시 (출발 전 한 번, AI=1 bash run_all.sh 일 때. 안 되면 아래 설정값 그대로)', ...
                'Value', 'off', 'Evaluate', 'off');  % 2026-12-07 F1
mk.addParameter('Type', 'edit', 'Name', 'llm_text', 'Prompt', 'LLM 임무 지시문 (도킹 표식 · 탐색 · 시작 구간)', ...
                'Value', '도킹은 빨간 세모 베이에 하고, 탐색은 규정대로 해', 'Evaluate', 'off');
mk.Display = ['disp([''텀프로젝트 설정'' char(10) ''(더블클릭)'' char(10) char(10) ' ...
              '''도킹: '' dock_bay char(10) ''RL: '' rl_mode char(10) ''RL 도킹 시작: '' rl_dock_from char(10) ''시작: '' start_seg])'];
mk.IconOpaque = 'opaque';
end

% =====================================================================
% 로깅 · 화면 — 9주차와 같은 꼴, tp_eval 이 읽는 열 순서 (tp_params 의 log_cols)
% =====================================================================
function addLogging(m, pos)
%  9주차는 신호마다 To Workspace 하나. 텀프로젝트는 열이 39 개라 Mux 하나로 묶어
%  행렬 tp_log 로 낸다 (tp_eval 이 이 꼴을 읽는다). 받는 쪽은 9주차처럼 전부 태그다
s = [m '/Logging'];
add_block('built-in/Subsystem', s, 'Position', pos, ...
          'BackgroundColor', get_param([m '/AutoStop'], 'BackgroundColor'));
col = evalin('base', 'log_cols');
src = cell(size(col));
spec = struct('blob_c', {{'blob', 2}}, 'blob_b', {{'blob', 3}}, 'blob_a', {{'blob', 4}}, ...
              'pl_match', {{'placard', 2}}, 'pl_bear', {{'placard', 3}});
alias = struct('search_dir_cmd', 'dir', 'dock_phase', 'phase', 'turns', 'turns');
add_block('simulink/Sources/Clock', [s '/Clk'], 'Position', [60 40 90 60]);
n = numel(col);
add_block('simulink/Signal Routing/Mux', [s '/LogMux'], 'Inputs', num2str(n), 'Position', [400 40 405 40+n*30]);
for k = 1:n
    c = col{k};  y = 40 + (k-1)*30;
    if strcmp(c, 't')
        L(s, 'Clk/1', 'LogMux/1');  continue
    end
    if isfield(spec, c)
        tg = spec.(c){1};  j = spec.(c){2};
        dm = ['Dm_' c];
        addFrom(s, ['Fr_' c], tg, [60 y 140 y+20]);
        add_block('simulink/Signal Routing/Selector', [s '/' dm], 'Position', [200 y 240 y+20], ...
                  'InputPortWidth', '4', 'Indices', num2str(j));
        L(s, ['Fr_' c '/1'], [dm '/1']);  L(s, [dm '/1'], sprintf('LogMux/%d', k));
    else
        tg = c;
        if isfield(alias, c), tg = alias.(c); end
        addFrom(s, ['Fr_' c], tg, [200 y 280 y+20]);
        L(s, ['Fr_' c '/1'], sprintf('LogMux/%d', k));
    end
    src{k} = c;
end
add_block('simulink/Sinks/To Workspace', [s '/LogTP'], 'Position', [480 600 560 630], ...
          'VariableName', 'tp_log', 'SaveFormat', 'Array', 'SampleTime', 'Ts_ctrl', 'MaxDataPoints', 'inf');
L(s, 'LogMux/1', 'LogTP/1');
addGoto(s, 'Go_logvec', 'tp_logvec', [480 680 560 700]);   % 같은 줄을 GCS 상자가 받는다 (P5)
L(s, 'LogMux/1', 'Go_logvec/1');
end

% =====================================================================
% GCS — 위성지도 · 모드 · 실시간 플롯 D4~D7 (P5, 2026-12-07). 모니터링 전용: 출력이 어디에도 이어지지 않는다
% =====================================================================
function addGcs(m, pos)
%  로그 줄 (tp_logvec, tp_log 와 같은 열) 을 받아 MATLAB 함수 tp_gcs 로 그린다.
%  그림은 코드 생성이 안 되므로 coder.extrinsic (강의 TP_manual 의 GCS 상자와 같은 꼴)
s = [m '/GCS'];
add_block('built-in/Subsystem', s, 'Position', pos, ...
          'BackgroundColor', 'cyan');
addFrom(s, 'Fr_logvec', 'tp_logvec', [40 60 130 85]);
add_block('simulink/Discrete/Zero-Order Hold', [s '/ZOH'], 'SampleTime', 'Ts_ctrl', 'Position', [170 57 205 88]);
fcn(s, 'GcsFcn', [250 45 380 100], strjoin({
    'function y = GcsFcn(v)'
    '%#codegen'
    '%  GCS 창 그리기 — 모니터링 전용. 그림은 MATLAB 함수 tp_gcs 가 그린다 (설정 블록 ''GCS 창'' 으로 켬/끔)'
    'coder.extrinsic(''tp_gcs'');'
    'y = 0;'
    'y = tp_gcs(v);'
    }, newline), {});
add_block('simulink/Sinks/Terminator', [s '/Term'], 'Position', [420 62 440 82]);
L(s, 'Fr_logvec/1', 'ZOH/1');  L(s, 'ZOH/1', 'GcsFcn/1');  L(s, 'GcsFcn/1', 'Term/1');
note(s, [40 140], sprintf(['GCS (요구조건 D1~D7, 모니터링 전용 — 규정 4.2(12))\n' ...
    '  입력: 로그 줄 tp_logvec (Logging 의 LogMux, 열 = tp_params log_cols)\n' ...
    '  창:   위성지도 항적 · 선체 선수방향 · 현재 모드 (Stateflow 상태 이름) · 지령 내는 쪽\n' ...
    '        실시간 플롯 D4 ψ · D5 u · D6 v · D7 x·y — 명령 대비 실제, 제목에 주행 중 RMS (tp_rms 와 같은 정의)\n' ...
    '  출력은 어디에도 이어지지 않는다 — 배를 움직이는 길이 없다\n' ...
    '  설정 블록 ''GCS 창'' 으로 켬/끔, 그리는 간격 gcs_every (tp_params)']));
end

function addObserve(m, pairs, pos)
%  9주차 addObserve 와 같은 것 (포트 없는 상자, 신호는 안에서 From 으로)
nAx = size(pairs, 1);
s = [m '/Observe'];
add_block('built-in/Subsystem', s, 'Position', pos, ...
          'BackgroundColor', get_param([m '/AutoStop'], 'BackgroundColor'));
ROW = 120;  GAP = 60;
add_block('simulink/Sinks/Scope', [s '/Scope'], 'Position', [360 60 410 60+ROW*nAx], ...
          'NumInputPorts', num2str(nAx));
for i = 1:nAx
    ref = pairs{i,1};  act = pairs{i,2};  yi = 60 + ROW*(i-1);
    if isempty(ref)
        addFrom(s, ['Fr_' act], act, [60 yi 130 yi+25]);
        L(s, ['Fr_' act '/1'], sprintf('Scope/%d', i));
    else
        add_block('simulink/Signal Routing/Mux', sprintf('%s/MuxSc%d', s, i), 'Inputs', '2', ...
                  'Position', [250 yi 255 yi+GAP+25]);
        addFrom(s, ['Fr_' ref], ref, [60 yi 130 yi+25]);
        addFrom(s, ['Fr_' act], act, [60 yi+GAP 130 yi+GAP+25]);
        L(s, ['Fr_' ref '/1'], sprintf('MuxSc%d/1', i));  L(s, ['Fr_' act '/1'], sprintf('MuxSc%d/2', i));
        L(s, sprintf('MuxSc%d/1', i), sprintf('Scope/%d', i));
    end
end
end

function addDriverView(m, pos)
%  누가 배를 모나 — 도킹 중 RL 인지 위치제어인지 눈으로 본다 (포트 없는 상자, Observe 와 같은 꼴)
%    driver  0 LOS · 헤딩 추종 (게이트 LOS · 로이터 · 탐색)
%            1 RL (RlSeam 이 RL 지령을 고름, rl_ok)
%            2 위치제어 (OuterLoop 위치 P 문 gate_p 가 열림 — 위치유지 · 도킹 접근 · 감시 인계 · 탈출)
s = [m '/DriverView'];
add_block('built-in/Subsystem', s, 'Position', pos, ...
          'BackgroundColor', get_param([m '/AutoStop'], 'BackgroundColor'));
t = {'mode', 'rl_ok', 'gate_p', 'dock_clr', 'rl_guard'};
for k = 1:numel(t)
    addFrom(s, ['Fr_' t{k}], t{k}, [40 40+k*50 110 65+k*50]);
end
fcn(s, 'Driver', [200 130 330 220], strjoin({
    'function driver = Driver(rl_ok, gate_p)'
    '%#codegen'
    '%  0 LOS · 헤딩 추종,  1 RL,  2 위치제어'
    'if rl_ok > 0.5'
    '    driver = 1;'
    'elseif gate_p > 0.5'
    '    driver = 2;'
    'else'
    '    driver = 0;'
    'end'
    }, newline), {});
L(s, 'Fr_rl_ok/1', 'Driver/1');  L(s, 'Fr_gate_p/1', 'Driver/2');
add_block('simulink/Signal Routing/Mux', [s '/MuxClr'], 'Inputs', '2', 'Position', [260 237 265 317]);
add_block('simulink/Discontinuities/Saturation', [s '/ClrSat'], 'UpperLimit', '3', 'LowerLimit', '-1', ...
          'Position', [180 237 220 267]);
L(s, 'Fr_dock_clr/1', 'ClrSat/1');  L(s, 'ClrSat/1', 'MuxClr/1');  L(s, 'Fr_rl_guard/1', 'MuxClr/2');
add_block('simulink/Sinks/Scope', [s '/Scope'], 'Position', [420 60 470 360], 'NumInputPorts', '3');
L(s, 'Fr_mode/1', 'Scope/1');  L(s, 'Driver/1', 'Scope/2');  L(s, 'MuxClr/1', 'Scope/3');
add_block('simulink/Sinks/Display', [s '/Now'], 'Position', [420 400 500 430]);
L(s, 'Driver/1', 'Now/1');
ln = get_param([s '/Driver'], 'LineHandles');  set(ln.Outport(1), 'Name', 'driver (0 LOS · 1 RL · 2 위치제어)');
ln = get_param([s '/Fr_mode'], 'LineHandles');  set(ln.Outport(1), 'Name', 'mode (4 Dock · 5 DockExit)');
ln = get_param([s '/MuxClr'], 'LineHandles');  set(ln.Outport(1), 'Name', '[벽 여유 m (−1~3) ; 감시 작동]');
note(s, [40 470], sprintf(['누가 배를 모나 — 스코프 2번 축\n' ...
    '  0  LOS · 헤딩 추종 (게이트 LOS · 로이터 · 탐색)\n' ...
    '  1  RL  (RlSeam 이 RL 지령을 고름)\n' ...
    '  2  위치제어 (OuterLoop 위치 P — 위치유지 · 도킹 접근 · 감시 인계 · 탈출)\n' ...
    '3번 축: 1 s 예측 벽 여유 [m] (도킹 감시 0.6 / 뒷벽 0.8 밑이면 인계) 와 감시 작동(1)\n' ...
    '도킹에서 보는 순서: mode 4 → driver 2 (접근점) → 1 (RL 진입) → (감시 작동이면) 2']));
end

% =====================================================================
% 모델 설정 · 설명
% =====================================================================
function setModel(m)
set_param(m, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'Ts_ctrl', ...
          'StopTime', 'T_end', 'ReturnWorkspaceOutputs', 'on', ...
          'ReturnWorkspaceOutputsName', 'out', 'SignalLogging', 'off', ...
          'PostLoadFcn', sprintf('addpath(fileparts(get_param(''%s'',''FileName'')));', m), ...
          'InitFcn',  sprintf('tp_init(''%s'');', m), ...
          'StopFcn',  sprintf('tp_stop(''%s'');', m), ...
          'PauseFcn', sprintf('tp_zero_thrust(''%s'', ''일시정지'');', m));   % 2026-12-15 일시정지 · 음성 비상정지 → 추력 0
end

function retitle(m)
A = find_system(m, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'annotation');
for i = 1:numel(A), try, delete(A(i)); catch, end, end
add_block('built-in/Note', [m '/n1'], 'Position', [250 -342 250 -342], 'Text', sprintf([ ...
    '텀프로젝트 — 9주차 W09_1_vrx 를 복사해 상자를 끼운 모델 (Gazebo 필요)\n' ...
    'Guidance -> Mission -> RlSeam -> AvoidSeam -> Inner Loop -> Gazebo -> PoseSubscriber\n' ...
    '                                              ↑ Outer Loop (위치유지 · 도킹)\n\n' ...
    '9주차 그대로   AvoidSeam · InnerLoop(헤딩 P-D · 속도 PI · 6주차 배분) · CmdPublisher · GoalPublisher · VizPublisher · AutoStop\n' ...
    '8주차에서      Guidance (WpManager · LoiterVF · TurnCount · BerthRef) · Mission (Stateflow 13 상태 · ModeSwitch) · OuterLoop\n' ...
    '새로 생긴 것   RlSeam (RL 지령 이음새 — AvoidSeam 과 같은 꼴) · PerceptSubscriber (카메라 판정 토픽 둘)\n' ...
    '바꿔 끼운 것   PoseSubscriber — odom 대신 GPS·IMU (강의자료 TP_manual 의 Navigation)\n\n' ...
    'InnerLoop 에 더한 것 둘 — (1) 속력: 상수 u_ref 자리에 OuterLoop u_cmd, RL 이 몰면 u_rl (PickRL)\n' ...
    '                         (2) 옆힘: 9주차가 비워 둔 Y_zero 자리에 8주차 옆걸음 PI (위치유지 · 도킹)\n\n' ...
    '실행: 위 노란 "설정" 블록에서 값 (도킹 베이 · RL · 실행 시간 · 순간이동) → 재생 버튼.  끝나면 판정이 자동으로 나온다 (base 의 S, results/)\n' ...
    '      VRX 는 먼저 Git Bash 에서 bash tools/vrx_up.sh (가제보 + search_color.py · placard_judge.py · rl_pilot.py)']));
end

% =====================================================================
% 배치 정리 — 9주차 빌더의 snug_tags 와 같은 생각: 태그를 자기 포트 옆에 붙이고 선을 다시 긋는다
% =====================================================================
function tidy(m)
for s = {'Mission', 'PerceptSubscriber'}
    Simulink.BlockDiagram.arrangeSystem([m '/' s{1}]);
end
snug(m, true);                     % 윗단은 9주차 태그까지 자기 포트 옆으로
snug([m '/Guidance'], true);       % 함수 포트 수가 바뀌어 8주차 태그 · 상수 · 출력 자리가 어긋났다
for s = {[m '/InnerLoop'], [m '/RlSeam']}
    snug(s{1}, false);
end
for s = {m, [m '/Guidance'], [m '/InnerLoop'], [m '/OuterLoop'], [m '/RlSeam']}
    ln = find_system(s{1}, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
    try, Simulink.BlockDiagram.routeLine(ln); catch, end
end
end

function snug(sys, all)
%  이 빌더가 붙인 From 은 자기가 들어가는 포트 바로 왼쪽, Goto 는 자기를 내는 포트 바로 오른쪽으로.
%  강의 블록에 원래 있던 태그는 건드리지 않는다 (Tag 속성 'tp' 인 것만)
ty = {'From', 'Goto'};
if all, ty = [ty, {'Constant', 'Outport'}]; end
b = {};  used = struct();
for k = 1:numel(ty), b = [b; find_system(sys, 'SearchDepth', 1, 'BlockType', ty{k})]; end %#ok<AGROW>
for i = 1:numel(b)
    if ~all && ~strcmp(get_param(b{i}, 'Tag'), 'tp'), continue, end
    lh = get_param(b{i}, 'LineHandles');
    p0 = get_param(b{i}, 'Position');  w = max(p0(3) - p0(1), 30);  h = min(max(p0(4) - p0(2), 14), 30);
    bt = get_param(b{i}, 'BlockType');
    if any(strcmp(bt, {'From', 'Constant'}))
        l = lh.Outport(1);  if l <= 0, continue, end
        d = get_param(l, 'DstPortHandle');  d = d(d > 0);  if isempty(d), continue, end
        xy = get_param(d(1), 'Position');
        set_param(b{i}, 'Position', [xy(1)-w-45 xy(2)-h/2 xy(1)-45 xy(2)+h/2]);
    else
        l = lh.Inport(1);  if l <= 0, continue, end
        sp = get_param(l, 'SrcPortHandle');
        xy = get_param(sp, 'Position');
        %  한 포트에서 둘 이상 받으면 (예: turns → 출력 · 태그) 아래로 한 칸씩 내린다
        key = sprintf('p%d', round(sp * 1e3));
        n = 0;  if isfield(used, key), n = used.(key); end
        used.(key) = n + 1;
        dy = n * 40;
        set_param(b{i}, 'Position', [xy(1)+45 xy(2)-h/2+dy xy(1)+45+w xy(2)+h/2+dy]);
    end
end
end

% =====================================================================
% 작은 도우미 — 9주차 빌더의 것과 같은 일
% =====================================================================
function L(sys, a, b)
add_line(sys, a, b, 'autorouting', 'on');
end

function unwire(blk)
lh = get_param(blk, 'LineHandles');
h = [lh.Inport(:); lh.Outport(:)];
for x = h(h > 0).', try, delete_line(x); catch, end, end
end

function delete_line_any(blk)
unwire(blk);
end

function delete_block_if(blk)
if getSimulinkBlockHandle(blk) > 0
    unwire(blk);  delete_block(blk);
end
end

function shift_right(m, x0, ymax, dx)
%  x0 보다 오른쪽, ymax 보다 위에 있는 블록을 dx 만큼 오른쪽으로 (사슬을 벌린다)
b = find_system(m, 'SearchDepth', 1, 'Type', 'Block');
for i = 2:numel(b)
    p = get_param(b{i}, 'Position');
    if p(1) >= x0 && p(2) < ymax
        set_param(b{i}, 'Position', p + [dx 0 dx 0]);
    end
end
end

function addFrom(sys, name, tag, pos)
add_block('simulink/Signal Routing/From', [sys '/' name], 'GotoTag', tag, 'Position', pos, 'Tag', 'tp');
end

function addGoto(sys, name, tag, pos)
add_block('simulink/Signal Routing/Goto', [sys '/' name], 'GotoTag', tag, ...
          'TagVisibility', 'global', 'Position', pos, 'Tag', 'tp');
end

function dly(sys, name, ic, pos)
add_block('simulink/Discrete/Unit Delay', [sys '/' name], 'Position', pos, ...
          'InitialCondition', ic, 'SampleTime', 'Ts_ctrl');
end

function note(sys, xy, txt)
add_block('built-in/Note', [sys '/note_' num2str(randi(1e6))], 'Position', [xy xy], 'Text', txt);
end

function setFcn(blk, code, params)
fp = get_param(blk, 'Position');
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = code;
for k = 1:numel(params)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', params{k});
    assert(~isempty(d), '%s 에 매개변수 %s 가 없다', blk, params{k});
    d.Scope = 'Parameter';
end
set_param(blk, 'Position', fp);
end

function fcn(sys, name, pos, code, params)
p = [sys '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function', p, 'Position', pos);
setFcn(p, code, params);
end

function stub_sub(sys, subName, selName)
%  오프라인 — 구독 블록 하나와 그 버스 고르기를 상수 0 으로 바꾼다 (메시지가 안 오는 것과 같다)
sub = [sys '/' subName];  sel = [sys '/' selName];
ps = get_param(sub, 'Position');  pl = get_param(sel, 'Position');
dNew = dests(sub, 1);  nOut = numel(get_param(sel, 'PortHandles').Outport);
dSel = cell(1, nOut);
for k = 1:nOut, dSel{k} = dests(sel, k); end
unwire(sub);  unwire(sel);  delete_block(sub);  delete_block(sel);
add_block('simulink/Sources/Constant', [sub '_0'], 'Value', '0', 'Position', [ps(1) ps(2) ps(1)+60 ps(2)+25]);
for h = dNew, add_line(sys, get_param([sub '_0'], 'PortHandles').Outport(1), h, 'autorouting', 'on'); end
for k = 1:nOut
    c = sprintf('%s_%d', sel, k);
    add_block('simulink/Sources/Constant', c, 'Value', '0', 'Position', [pl(1) pl(2)+(k-1)*35 pl(1)+50 pl(2)+(k-1)*35+25]);
    for h = dSel{k}, add_line(sys, get_param(c, 'PortHandles').Outport(1), h, 'autorouting', 'on'); end
end
end

function d = dests(blk, k)
lh = get_param(blk, 'LineHandles');
d = [];
if numel(lh.Outport) >= k && lh.Outport(k) > 0
    d = get_param(lh.Outport(k), 'DstPortHandle').';
    d = d(d > 0);
end
end

% =====================================================================
% 상태기계 — 8주차 MissionFSM 과 같은 설정 (Classic · MATLAB 액션 · DISCRETE · en: 만)
% =====================================================================
function addChart(sys, pos)
p = [sys '/MissionFSM'];
add_block('sflib/Chart', p, 'Position', pos);
ch = sfroot().find('-isa', 'Stateflow.Chart', 'Path', p);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = 'Ts_ctrl';
ins = {'at_end', 'hold_ok', 'turns', 'req_turns', 'dock_done', 'exit_done'};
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
%  시작 구간 (start_seg, 2026-12-01 P6) — 기본 전이가 갈림점으로 가서 1 이면 Gate, 2 면 ToWP2 (장애물부터)
d = Stateflow.Data(ch);  d.Name = 'start_seg';  d.Scope = 'Parameter';
jn = Stateflow.Junction(ch);  jn.Position.Center = [S{1}.Position(1)+85, 20];  jn.Position.Radius = 7;
t0 = Stateflow.Transition(ch);
t0.Destination = jn;
t0.SourceEndPoint = [S{1}.Position(1)+85, -15];  t0.MidPoint = [S{1}.Position(1)+85, 0];
k_seg = find(strcmp(names, 'ToWP2'));
tj = Stateflow.Transition(ch);  tj.Source = jn;  tj.Destination = S{k_seg};
tj.LabelString = '[start_seg > 1.5]';  tj.ExecutionOrder = 1;
tj = Stateflow.Transition(ch);  tj.Source = jn;  tj.Destination = S{1};  tj.DestinationOClock = 0;
tj.LabelString = '';  tj.ExecutionOrder = 2;
%  k -> k+1 전이 — 8주차처럼 조건은 차트 밖에서 계산하고 차트는 묻기만 한다
cond = {'at_end > 0.5', 'hold_ok > 0.5', 'at_end > 0.5', 'dock_done > 0.5', 'exit_done > 0.5', ...
        'at_end > 0.5', 'turns >= req_turns', 'turns >= req_turns', 'turns >= req_turns', ...
        'at_end > 0.5', 'hold_ok > 0.5', 'at_end > 0.5'};
for k = 1:numel(cond)
    t = Stateflow.Transition(ch);
    t.Source = S{k};  t.Destination = S{k+1};
    t.LabelString = ['[' cond{k} ']'];
end
set_param(p, 'Position', pos);
end

% =====================================================================
%  MATLAB Function 코드 — 8주차 함수 이름 그대로, 텀프로젝트에 맞춘 본문
% =====================================================================
function c = wpManagerCode()
c = strjoin({
'function [psi_los, y_e, idx, at_end, st] = WpManager(x_n, y_n, psi, wp_x, wp_y, Delta, R, wp_rng, mode, st_prev, avoid_exit_e)'
'%#codegen'
'% Waypoint bookkeeping plus LOS guidance (week 7 · 8) — 텀프로젝트: 모드마다 자기 경로.'
'%   경로표 wp_x · wp_y · R 는 모든 모드의 점을 이어 붙인 것. 모드 m 의 점은'
'%   wp_rng(1,m) 번부터 wp_rng(2,m) 개 (tp_params 의 route).'
'%   첫 구간은 그 모드에 들어온 자리 (x0, y0) 에서 시작한다 — 모드가 바뀌는 곳이 곧 출발점.'
'%   전환은 경로 방향 판정 — 남은 진행거리 d - x_e < R (W05 sw_mode 1).'
'%   경로가 없는 모드(위치유지 · 도킹)는 들어온 때의 선수각을 낸다.'
'%   st = [idx; x0; y0; mode_prev; done; psi0]'
'm = min(max(round(mode), 1), size(wp_rng, 2));'
'idx = st_prev(1);  x0 = st_prev(2);  y0 = st_prev(3);'
'mp  = st_prev(4);  done = st_prev(5);  psi0 = st_prev(6);'
'if m ~= mp'
'    idx = wp_rng(1, m);  x0 = x_n;  y0 = y_n;  done = 0;  psi0 = psi;'
'end'
'n = wp_rng(2, m);'
'psi_los = psi0;  y_e = 0;'
'if n >= 1'
'    f = wp_rng(1, m);  last = f + n - 1;'
'    idx = min(max(idx, f), last);'
'    if idx == f'
'        xk = x0;  yk = y0;'
'    else'
'        xk = wp_x(idx-1);  yk = wp_y(idx-1);'
'    end'
'    xk1 = wp_x(idx);  yk1 = wp_y(idx);'
'    pi_p = atan2(yk1 - yk, xk1 - xk);'
'    x_e  =  (x_n - xk)*cos(pi_p) + (y_n - yk)*sin(pi_p);'
'    y_e  = -(x_n - xk)*sin(pi_p) + (y_n - yk)*cos(pi_p);'
'    p = pi_p - atan(y_e / Delta(m));'
'    psi_los = atan2(sin(p), cos(p));'
'    d = sqrt((xk1 - xk)^2 + (yk1 - yk)^2);'
'    if done < 0.5 && (d - x_e) < R(idx)'
'        if idx < last'
'            idx = idx + 1;'
'        else'
'            done = 1;'
'        end'
'    end'
'end'
'%  P6 (2026-12-01): Avoid (12) 는 회피기가 몰면 지그재그 점을 안 따라가므로 — 종료 게이트 (동 −70) 를'
'%  선체가 다 지나면 (중심 동 < avoid_exit_e) 끝. 지그재그 LOS 로 돌 때도 같은 자리에서 끝난다'
'if m == 12 && y_n < avoid_exit_e'
'    done = 1;'
'end'
'at_end = done;'
'st = [idx; x0; y0; m; done; psi0];'
}, newline);
end

function c = loiterPickCode()
c = strjoin({
'function [x_c, y_c, pc] = LoiterPick(mode, dir, search_c, search_pc)'
'%#codegen'
'%  LoiterVF 에 넣을 원 중심과 p_c 를 모드로 고른다 (8주차는 상수 셋이던 자리).'
'%  mode 7 · 8 · 9 = 빨강 · 초록 · 노랑 탐색 부표.  p_c 부호가 방향 — 양수 시계, 음수 반시계.'
'%  dir 은 SearchDir 가 카메라 색으로 정한다 (P2).'
'k = min(max(round(mode) - 6, 1), 3);'
'x_c = search_c(k, 1);  y_c = search_c(k, 2);'
'pc  = dir * search_pc;'
}, newline);
end

function c = turnCountCode()
c = strjoin({
'function [turns, th_out, acc_out, armed] = TurnCount( ...'
'         theta, r, rd, mode, th_prev, acc_prev, armed_prev, dir)'
'%#codegen'
'% Count laps, but only while the mission is loitering.'
'%   텀프로젝트: 로이터 모드가 셋 (7 빨강 · 8 초록 · 9 노랑) 이고 **이어서** 온다.'
'%   그래서 armed 에 1 대신 **모드 번호**를 담아, 모드가 바뀌면 0 부터 다시 센다.'
'%   규정 방향(dir: +1 시계 · -1 반시계)으로 돈 각만 센다.'
'th_out = theta;'
'm = round(mode);'
'if m < 7 || m > 9 || (armed_prev > 0.5 && round(armed_prev) ~= m)'
'    turns = 0; acc_out = 0; armed = 0;'
'    return'
'end'
'%  세기 시작: 부표에서 rd ± 0.6 rd (5 m 면 2 ~ 8 m) 안에 들면. 2026-12-08 — 0.3 rd (3.5 ~ 6.5 m) 였는데 선회 속력 1.5 m/s 에서'
'%  실제 반경이 6.5 ~ 7.2 m 라 Simulink 가 조금만 밀려도 (k 1.07) 세기가 안 시작돼 빨강을 계속 돎. 바퀴는 부표 중심을 돈 각이라 반경과 무관'
'tol = 0.6*rd;'
'if armed_prev < 0.5'
'    acc_out = 0;'
'    if abs(r - rd) <= tol'
'        armed = m;'
'    else'
'        armed = 0;'
'    end'
'else'
'    armed = m;'
'    d = theta - th_prev;'
'    d = atan2(sin(d), cos(d));'
'    acc_out = acc_prev + d;'
'end'
'turns = max(acc_out*dir, 0) / (2*pi);'
}, newline);
end

function c = berthRefCode()
c = strjoin({
'function [x_ref, y_ref, psi_dock, gate_d, phase, dock_done, exit_done, st] = BerthRef( ...'
'         x_n, y_n, psi, u, mode, q, ph_prev, v, yb_sel, rl_ok)'
'%#codegen'
'% 접안 기준점 — 위치제어(OuterLoop)가 따라갈 점 하나와 선수각 하나를 낸다 (8주차).'
'%   텀프로젝트: 옆걸음 접안 대신 **전진** 접안 (베이 입구 남쪽에서 북쪽으로).'
'%   q = [정지점 북; 동(표 값); 접안 선수각; 접근거리; R_dock; R_stop; U_berth; R_brake; T_hold; R_exit; Ts; …; 탈출 선회 점 북; 동; 허용]'
'%   베이 동쪽 좌표는 DockSel 이 카메라로 고른 yb_sel.'
'%     mode 4  phase 0 접근점으로 · 1 선수각 맞추고 멈춤 · 2 감속하며 전진 · 3 베이 안 정지'
'%     mode 5  phase 4 접근점으로 후진 (선수각 유지) · 5 그 자리에서 ToSearch 첫 점 쪽으로 선회'
'%   RL 이 몰고 있으면(rl_ok) 단계를 2 에 묶어 둔다 — RL 은 접근점 정렬 뒤에만 몰므로,'
'%   충돌 감시가 넘겨주면 그 자리에서 정지점으로 감속 전진 (접근점으로 되돌아가지 않음).'
'%   q(12) = rl_dock_from. 2 (WP1 에서 바로 RL) 면 Dock 에 들어오자마자 단계 2 — RL 이 곧바로 몬다.'
'%     RL 이 3 s 넘게 안 몰고 (노드 없음 · 감시가 넘김) 배가 아직 접근점보다 1 m 넘게 남쪽이면'
'%     단계 0 (접근점 정렬 — P4 길) 으로 돌아간다. 멀리서 베이로 비스듬히 위치제어가 들이밀지 않게.'
'%   q(13) > 0.5 (RL 도킹 · 다 들어가면 위치제어, 2026-12-01): RL 이 안 몰 때 선미 두 모서리가 입구선 22.5 + q(14)'
'%     을 넘고 베이 안이면 단계 3 — 감속 전진 (약한 게인) 을 건너뛰고 정지점에서 전체 게인으로 버티며 선수 정렬.'
'%     정지점 북 q(1) = 26 → 뱃머리가 뒷벽 29.8 에서 1.35 m. 더 깊이 들어와 있으면 뒤로 물러난다'
'%   옆걸음 마무리 (q(18) > 0.5, B3 — 2026-12-07 사용자 "RL 접근 + 옆걸음 마무리"):'
'%     접근점 = 선회점 (북 q(19) · 동 베이 중심). RL 이 북 q(19) − 0.5 까지 몰면 Allow 가 끄고'
'%     6 선회점에 버티며 선수를 q(20) (서향) 으로 · 7 선수각을 묶은 채 기준점을 q(21) m/s 로 북쪽 정지점까지'
'%     밀어 순수 옆걸음 (OuterLoop 가 v_cmd 만 냄) · 3 베이 안 정지. 탈출 4 는 같은 길을 옆걸음으로 되돌아 나옴'
'%   st = [phase; t_hold; mode_prev; RL 없이 지난 시간; 옆걸음 기준점 북]'
'xb = q(1);  yb = yb_sel;  pd = q(3);  La = q(4);'
'Rd = q(5);  Rs = q(6);  Ub = q(7);  Rb = q(8);'
'Th = q(9);  Rx = q(10); Ts = q(11); frm = q(12);'
'sw = q(18) > 0.5;  psw = q(20);  Usw = q(21);  Rsw = q(22);'
'ph = ph_prev(1);  th = ph_prev(2);  mp = ph_prev(3);  tn = ph_prev(4);  rr = ph_prev(5);'
'm = round(mode);'
'if m ~= mp && m == 4'
'    ph = 0;  th = 0;  tn = 0;'
'    if frm > 1.5'
'        ph = 2;'
'    end'
'end'
'if m == 4 && rl_ok > 0.5'
'    ph = 2;  th = 0;  tn = 0;'
'elseif m == 4'
'    tn = tn + Ts;'
'end'
'ax = xb - La*cos(pd);'
'ay = yb - La*sin(pd);'
'if sw'
'    ax = q(19);  ay = yb;'
'end'
'if m == 4 && frm > 1.5 && ph > 1.5 && ph < 2.5 && tn > 3 && x_n < ax - 1'
'    ph = 0;'
'end'
'x_ref = x_n;  y_ref = y_n;  psi_dock = psi;  gate_d = 0;  dock_done = 0;  exit_done = 0;'
'spd = sqrt(u*u + v*v);'
'if m == 4'
'    if ph < 0.5'
'        x_ref = ax;  y_ref = ay;  gate_d = 1;'
'        da = sqrt((ax - x_n)^2 + (ay - y_n)^2);'
'        if da > 3'
'            psi_dock = atan2(ay - y_n, ax - x_n);'
'        else'
'            psi_dock = pd;'
'        end'
'        if da < Rd, ph = 1; end'
'        if frm > 1.5 && x_n < 12.5'
'            %  WP1 근처에서 돌아왔으면 (북 10 · 동 0 부표) 먼저 옆 3.4 m 줄로 부표 북쪽까지 — 곧장 가면 부표를 친다'
'            yl = y_n;'
'            if abs(yl) < 3.4'
'                if yl < 0'
'                    yl = -3.4;'
'                else'
'                    yl = 3.4;'
'                end'
'            end'
'            x_ref = 13.5;  y_ref = yl;  psi_dock = 0;'
'        end'
'    elseif ph < 1.5'
'        x_ref = ax;  y_ref = ay;  psi_dock = pd;  gate_d = 1;'
'        e = atan2(sin(pd - psi), cos(pd - psi));'
'        if abs(e) < 5*pi/180 && abs(u) < 0.2'
'            if sw'
'                ph = 6;  th = 0;'
'            else'
'                ph = 2;'
'            end'
'        end'
'    elseif ph < 2.5'
'        x_ref = xb;  y_ref = yb;  psi_dock = pd;'
'        db = sqrt((xb - x_n)^2 + (yb - y_n)^2);'
'        gate_d = min(1, max(db / Rb, 0.2));'
'        if db < Rs && spd < Ub, ph = 3; end'
'        if q(13) > 0.5 && rl_ok < 0.5 && x_n - 2.45*cos(psi) - 1.23*abs(sin(psi)) > 22.5 + q(14) && abs(y_n - yb) < 4'
'            ph = 3;  x_ref = xb;  y_ref = yb;  gate_d = 1;'
'        end'
'        if frm > 1.5 && rl_ok < 0.5 && x_n < ax - 1'
'            %  WP1 에서 바로 RL — RL 을 기다리는 동안 (또는 감시가 넘겨받은 직후) 은 그 자리에 선다.'
'            %  멀리서 정지점으로 곧장 밀면 WP1 부표 · 칸막이로 간다. 3 s 지나면 위에서 단계 0 으로'
'            x_ref = x_n;  y_ref = y_n;  psi_dock = psi;  gate_d = 1;'
'        end'
'        if sw && rl_ok < 0.5 && x_n > ax - 1.5'
'            %  옆걸음 마무리 — RL 이 선회점 앞까지 몰았음 (Allow 가 넘겨받음) → 선회점에 버티며 선수 돌리기'
'            ph = 6;  th = 0;  x_ref = ax;  y_ref = ay;  psi_dock = pd;  gate_d = 1;'
'        end'
'    elseif ph > 5.5 && ph < 6.5'
'        %  6 선회점에 버팀. 선회점보다 0.2 m 넘게 북쪽이거나 (선수가 입구선에 가까움) 베이 중심 줄에서 1 m 넘게'
'        %  어긋나 있으면 (돌 때 입구 벽 끝에 가까움) 북향 그대로 선회점으로 옮긴 뒤에 돌린다'
'        x_ref = ax;  y_ref = ay;  psi_dock = psw;  gate_d = 1;'
'        if x_n > ax + 0.2 || abs(y_n - ay) > 1.0'
'            psi_dock = pd;'
'        end'
'        e = atan2(sin(psw - psi), cos(psw - psi));'
'        if abs(e) < 3*pi/180 && sqrt((ax - x_n)^2 + (ay - y_n)^2) < Rsw && spd < 0.1'
'            th = th + Ts;'
'        else'
'            th = 0;'
'        end'
'        if th >= 1'
'            ph = 7;  th = 0;  rr = x_n;'
'        end'
'    elseif ph > 6.5'
'        %  7 순수 옆걸음 — 선수각 psw 고정, 기준점만 북으로 Usw m/s. 선체 좌표로는 옆 (+v) 만 남는다'
'        rr = min(rr + Usw*Ts, xb);'
'        x_ref = rr;  y_ref = yb;  psi_dock = psw;  gate_d = 1;'
'        if rr >= xb && abs(xb - x_n) < 0.3 && spd < Ub'
'            ph = 3;  th = 0;'
'        end'
'    else'
'        x_ref = xb;  y_ref = yb;  psi_dock = pd;  gate_d = 1;'
'        if sw'
'            psi_dock = psw;'
'        end'
'        if spd < 0.1'
'            th = th + Ts;'
'        else'
'            th = 0;'
'        end'
'        if th >= Th, dock_done = 1; end'
'    end'
'elseif m == 5'
'    %  단계 4 후진 (선수각 유지) → 접근점 Rx 안이면 단계 5 제자리 선회: 접근점에 버티며 선수를'
'    %  ToSearch 첫 점 (q(15), q(16)) 쪽으로 — 도크 남쪽에서 서쪽이라 좌현. 차가 q(17) 안이면 끝 (2026-12-02 사용자)'
'    %  옆걸음 마무리면 단계 4 도 옆걸음 — 선수각 psw 를 묶고 기준점을 남으로 Usw m/s. 선회점 + 0.2 m 보다 남쪽이어야 선회'
'    if m ~= mp, ph = 4;  rr = x_n; end'
'    x_ref = ax;  y_ref = ay;  psi_dock = pd;  gate_d = 0.5;'
'    if sw && ph < 4.5'
'        rr = max(rr - Usw*Ts, ax);'
'        x_ref = rr;  psi_dock = psw;  gate_d = 1;'
'    end'
'    if ph < 4.5 && sqrt((ax - x_n)^2 + (ay - y_n)^2) < Rx && (~sw || x_n < ax + 0.2), ph = 5; end'
'    if ph > 4.5'
'        psi_dock = atan2(q(16) - y_n, q(15) - x_n);'
'        if abs(atan2(sin(psi_dock - psi), cos(psi_dock - psi))) < q(17), exit_done = 1; end'
'    end'
'end'
'phase = ph;'
'st = [ph; th; m; tn; rr];'
}, newline);
end

function c = modeSwitchCode()
c = strjoin({
'function [psi_ref, gate_p, gate_u, x_ref, y_ref, u_ref] = ModeSwitch(mode, psi_los, psi_lo, psi_dock, gate_d, x_dock, y_dock, x_pr, y_pr, psi_pr, hold_pts, hold_psi, uref_tab, rl_dock_from)'
'%#codegen'
'%  상태 번호를 받아 **쓸 지령**을 고른다. 판단은 상태기계가 이미 끝냈다 (8주차).'
'%    gate_u = 1  전진 속도 u_ref + 선수각 지령 (LOS · 로이터)'
'%    gate_p > 0  위치제어 (위치유지 · 도킹 · 탈출 · 종료)'
'%  텀프로젝트: 위치유지 점 셋 (WP1 · WP2 · 종료) 과 모드별 속력 u_ref 를 더함.'
'%  rl_dock_from = 2 면 ToDock(3) 은 LOS 대신 위치제어로 RL 출발점 (Wp1Prep 의 x_pr · y_pr · 선수 psi_pr) 에 선다.'
'%  선수각 고리는 어느 모드에서도 끊지 않는다.'
'm = min(max(round(mode), 1), numel(uref_tab));'
'psi_ref = psi_los;  x_ref = 0;  y_ref = 0;  gate_p = 0;  gate_u = 1;  u_ref = uref_tab(m);'
'if m == 2 && rl_dock_from > 1.5'
'    x_ref = x_pr;  y_ref = y_pr;  psi_ref = psi_pr;  gate_p = 1;  gate_u = 0;   % 선수 = 목표 표식 쪽 (wp1_aim) 또는 북'
'elseif m == 2 || m == 11 || m == 13'
'    k = 1;'
'    if m == 11'
'        k = 2;'
'    elseif m == 13'
'        k = 3;'
'    end'
'    x_ref = hold_pts(k, 1);  y_ref = hold_pts(k, 2);  psi_ref = hold_psi(k);'
'    gate_p = 1;  gate_u = 0;'
'elseif m == 3 && rl_dock_from > 1.5'
'    x_ref = x_pr;  y_ref = y_pr;  psi_ref = psi_pr;  gate_p = 1;  gate_u = 0;'
'elseif m == 4 || m == 5'
'    x_ref = x_dock;  y_ref = y_dock;  psi_ref = psi_dock;  gate_p = gate_d;  gate_u = 0;'
'elseif m >= 7 && m <= 9'
'    psi_ref = psi_lo;'
'end'
}, newline);
end

function c = allowCode()
c = strjoin({
'function [allow, grd, clr, st] = Allow(mode, ph_prev, x_n, y_n, psi, u_b, v_b, yb, rl_prev, st_prev, rl_mode, rl_use, rl_dock_T, dock_guard, gate_c, hold_buoys, wp1_guard_r, gate_guard, gate_guard_k, Ts)'
'%#codegen'
'%  RL 을 쓸 차례인가 (P3 · P4).'
'%    게이트(1) — rl_use(1). 순수 RL — gate_guard_k (G6) 감시가 넘길 때만 LOS'
'%    도킹(4)   — rl_use(2). BerthRef 가 접근점에 세우고 선수를 맞춘 뒤(단계 2) 부터,'
'%                rl_dock_T 초까지. 충돌 감시: 1 s 예측 선체 네 모서리와 베이 벽 여유가'
'%                옆 dock_guard(2) · 뒷벽 dock_guard(3) 밑이면 그 Dock 모드 동안 끔.'
'%                WP1 부표 (hold_buoys(1,:), 반지름 wp1_guard_r) 와 선체 여유도 dock_guard(2) 밑이면 끔'
'%                (WP1 에서 바로 RL 할 때 부표 옆을 지나므로, 2026-11-30)'
'%                다 들어감 (2026-12-01 사용자): dock_guard(4) 켜져 있고 선미 두 모서리가 입구선 22.5 + dock_guard(5)'
'%                을 넘고 베이 안 (동 yb ± 4) 이면 끔 → BerthRef 가 정지점에서 버티며 선수 정렬 (뒷벽에 닿기 전에)'
'%  rl_mode < 2 (개루프) 면 늘 0 — 지령은 기록만 된다.'
'%    게이트 감시 (2026-11-30 사용자: "G6 에서만, 부딪힐 것 같을 때만 LOS") — gate_guard_k 에 적힌 게이트 (G6) 부표만 본다.'
'%                1 s 예측 부표 여유 < gate_guard(2) · 선수 앞 gate_guard(6) m 안 충돌 진로 · 그 게이트 앞에서'
'%                gate_guard(3) m/s 밑으로 gate_guard(4) s 멈춤 → LOS. 그 게이트 북 + gate_guard(5) 를 지나면 다시 RL.'
'%                gate_guard_k 가 비었거나 0 이면 감시 없음 (순수 RL). 다른 게이트는 늘 순수 RL'
'%  st = [RL 도킹 시간; 도킹 준비 래치; 도킹 감시 래치; 게이트 감시 래치; 넘겨준 게이트 북; 멈춤 시간]'
't4 = st_prev(1);  rdy = st_prev(2);  g4 = st_prev(3);  g1 = st_prev(4);  gn = st_prev(5);  tst = st_prev(6);'
'm = round(mode);'
'if m == 4'
'    if ph_prev(1) >= 1.5, rdy = 1; end'
'    if rdy > 0.5, t4 = t4 + Ts; end'
'else'
'    t4 = 0;  rdy = 0;  g4 = 0;'
'end'
'c = cos(psi);  s = sin(psi);'
'vn = u_b*c - v_b*s;  ve = u_b*s + v_b*c;'
'clr = 99;'
'%  도킹 감시 — 지금 자세와 Tp 초 뒤 예측 자세'
'if m == 4'
'    Tp = dock_guard(1);  ds = dock_guard(2);  dbk = dock_guard(3);  bad = false;'
'    for j = 1:2'
'        if j == 1, xc = x_n; yc = y_n; else, xc = x_n + vn*Tp; yc = y_n + ve*Tp; end'
'        for i = 1:4'
'            if i <= 2, a = 2.45; else, a = -2.45; end'
'            if i == 1 || i == 3, b = 1.23; else, b = -1.23; end'
'            cn = xc + a*c - b*s;  ce = yc + a*s + b*c;'
'            if cn > 22.5 - 0.6'
'                dl = min(ce - (yb - 4), (yb + 4) - ce);  dk = 29.8 - cn;'
'                clr = min(clr, min(dl, dk));'
'                if dl < ds || dk < dbk, bad = true; end'
'            end'
'        end'
'        for q = 1:2'
'            if q == 1, te = yb - 4; else, te = yb + 4; end'
'            bx = c*(22.5 - xc) + s*(te - yc);  by = -s*(22.5 - xc) + c*(te - yc);'
'            dt = max(abs(bx) - 2.45, abs(by) - 1.23);'
'            clr = min(clr, dt);'
'            if dt < ds, bad = true; end'
'        end'
'        bx = c*(hold_buoys(1,1) - xc) + s*(hold_buoys(1,2) - yc);  by = -s*(hold_buoys(1,1) - xc) + c*(hold_buoys(1,2) - yc);'
'        ex = max(abs(bx) - 2.45, 0);  ey = max(abs(by) - 1.23, 0);'
'        db = sqrt(ex*ex + ey*ey) - wp1_guard_r;'
'        clr = min(clr, db);'
'        if db < ds, bad = true; end'
'    end'
'    if dock_guard(4) > 0.5'
'        sn = x_n - 2.45*c - 1.23*abs(s);   % 선미 두 모서리 중 남쪽 것의 북 좌표'
'        if sn > 22.5 + dock_guard(5) && abs(y_n - yb) < 4, bad = true; end'
'    end'
'    if dock_guard(6) > 0.5 && x_n > dock_guard(7), bad = true; end   % 옆걸음 마무리 — 선회점 앞에서 위치제어로 (B3, 2026-12-07)'
'    if rdy > 0.5 && rl_prev > 0.5 && bad, g4 = 1; end'
'end'
'%  게이트 — 부표 여유는 모든 게이트를 기록, 감시는 gate_guard_k 게이트만'
'if m ~= 1'
'    g1 = 0;  tst = 0;'
'else'
'    for k = 1:size(gate_c, 1)'
'        for q = 1:2'
'            if q == 1, be = gate_c(k,2) + 4.5; else, be = gate_c(k,2) - 4.5; end'
'            bx = c*(gate_c(k,1) - x_n) + s*(be - y_n);  by = -s*(gate_c(k,1) - x_n) + c*(be - y_n);'
'            ex = max(abs(bx) - 2.45, 0);  ey = max(abs(by) - 1.23, 0);'
'            clr = min(clr, sqrt(ex*ex + ey*ey) - 0.75);'
'        end'
'    end'
'    Tg = gate_guard(1);  cg = 99;  ahd = false;  near = false;  gk = gate_c(end, 1);'
'    for ii = 1:numel(gate_guard_k)'
'        k = round(gate_guard_k(ii));'
'        if k < 1 || k > size(gate_c, 1), continue; end'
'        if x_n > gate_c(k,1) - 8 && x_n < gate_c(k,1) + 3, near = true;  gk = gate_c(k,1); end'
'        for j = 1:2'
'            if j == 1, xc = x_n; yc = y_n; else, xc = x_n + vn*Tg; yc = y_n + ve*Tg; end'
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
'    if near && rl_prev > 0.5 && sqrt(u_b*u_b + v_b*v_b) < gate_guard(3)'
'        tst = tst + Ts;'
'    else'
'        tst = 0;'
'    end'
'    if g1 < 0.5 && rl_prev > 0.5 && (cg < gate_guard(2) || ahd || tst >= gate_guard(4))'
'        g1 = 1;  tst = 0;  gn = gk;'
'    end'
'    if g1 > 0.5 && x_n > gn + gate_guard(5), g1 = 0; end'
'end'
'grd = max(g1, g4);'
'ok = (m == 1 && rl_use(1) > 0.5 && g1 < 0.5) || (m == 4 && rl_use(2) > 0.5 && rdy > 0.5 && t4 < rl_dock_T && g4 < 0.5 && ph_prev(1) < 5.5);'
'allow = rl_mode >= 2 && ok;'
'st = [t4; rdy; g4; g1; gn; tst];'
}, newline);
end

function c = rateToPsiCode()
c = strjoin({
'function [psi_rl, pint] = RateToPsi(w, psi, rl_prev, pint_prev, rl_e_max, rl_lead, Ts)'
'%#codegen'
'%  정책의 선회율을 선수각 지령으로 적분한다.'
'%  RL 이 켜지는 순간 지금 선수각에서 시작하고, 실제 선수각에서 rl_e_max 이상 벌어지지 않게 묶는다.'
'%  rl_lead [s] — 선수각 고리가 늦는 만큼 지령을 앞당긴다 (psi_rl = 적분 + rl_lead·w). 0 이면 앞당김 없음'
'pint = pint_prev;'
'if rl_prev < 0.5'
'    pint = psi;'
'end'
'pint = pint + w*Ts;'
'e = atan2(sin(pint - psi), cos(pint - psi));'
'e = min(max(e, -rl_e_max), rl_e_max);'
'pint = psi + e;'
'pl = pint + rl_lead*w;'
'psi_rl = atan2(sin(pl), cos(pl));'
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

function c = wp1PrepCode()
c = strjoin({
'function [at_out, x_pr, y_pr, st, psi_pr] = Wp1Prep(x_n, y_n, psi, u, v, mode, bay_k, bay_src, at_end, st_prev, rl_dock_from, wp1_rl, wp1_wait, hold_pts, Ts, wp1_aim, bay_east, dock_pl_n, cam_hfov_deg, wp1_aim_mg)'
'%#codegen'
'%  RL 도킹을 WP1 에서 바로 (rl_dock_from = 2, 2026-11-30).'
'%  ToDock(3) 을 LOS 대신 "RL 출발점에 북향으로 서기" 로 쓴다. 위치유지 판정은 설정 베이 쪽 출발점에서 이미 끝났다.'
'%    카메라가 베이를 확정하면 (bay_src = 1) — 또는 wp1_wait 초를 기다려도 안 되면 설정 베이로 —'
'%    베이 1 · 2 → 서쪽 출발점, 베이 3 → 동쪽 출발점. 지금 있는 쪽이면 그대로,'
'%    반대쪽이면 부표 남쪽 (북 wp1_rl(3,1)) 을 돌아서 (12-01: 위치유지를 설정 베이 쪽에서 하게 바꾸며 양방향으로).'
'%    (원 가장 남쪽에서 곧장 가면 WP1 부표가 정면 — 부표가 옆으로 지나가게 출발점을 비킨다)'
'%  출발점 0.6 m 안 · 0.2 m/s 아래 · 선수 2° 안이 2 s 이어지면 at_out = 1 → 차트가 Dock 으로 → RL.'
'%  rl_dock_from = 1 이거나 다른 모드면 at_end 를 그대로 넘긴다.'
'%  st = [경유 순번; 모드 시간; mode_prev; 출발 쪽 (0 기다림 · 1 서 · 2 동); 출발 조건 이어진 시간]'
'%  psi_pr — WP1 위치유지 (2) · ToDock (3) 의 선수각. wp1_aim = 1 이면 서는 점에서 목표 베이 표식 (북 dock_pl_n · 동 bay_east(bay_k))'
'%           쪽으로 (베이 3 약 +14° · 베이 1 약 −14°, 2026-12-02 사용자 "목표 도형 방향으로 헤딩을 돌리고 위치유지 후 도킹"). 0 이면 북향'
'%           bay_k 는 카메라 확정 전엔 설정 베이 — 확정되면 그 베이로'
'%           단 표식 셋이 모두 카메라 화면 (화각 cam_hfov_deg) 가장자리에서 wp1_aim_mg 도 안쪽에 남는 만큼만 돌린다'
'%           (12-02 사용자 "표식 셋이 다 카메라 안에" — 서쪽 점에서 베이 1 쪽 −14° 로 돌면 베이 3 표식이 +44° 로 화면 밖)'
'%           → 위치유지 (2) · 베이 확정 전 ToDock 은 ±5.3°. 베이가 정해진 ToDock (side > 0) 에서만 표식 쪽으로 다 (±13.9°) 돌리고 RL 출발'
'%           (12-02 가제보: 끝까지 ±5.3° 면 베이 1 벽 여유 0.28 / 0.17 / −0.28 m — 사용자 "유지는 ±5°, 출발 직전에만 더")'
'k = st_prev(1);  t = st_prev(2);  mp = st_prev(3);  side = st_prev(4);  t_ok = st_prev(5);'
'm = round(mode);'
'at_out = at_end;  x_pr = x_n;  y_pr = y_n;  psi_pr = 0;'
'bk = min(max(round(bay_k), 1), numel(bay_east));'
'%  HoldWP1(2) — 위치유지 점 (설정 베이 쪽 출발점). 게이트에서 나와 옆으로 많이 가야 하면 (동쪽 출발점)'
'%  북 wp1_rl(3,1) 아래에서 먼저 옆으로 간 뒤 올라간다 — 곧장 가면 선수가 WP1 부표를 스침 (12-01 오프라인 −0.50 m)'
'if rl_dock_from > 1.5 && m == 2'
'    x_pr = hold_pts(1, 1);  y_pr = hold_pts(1, 2);'
'    if abs(y_n - y_pr) > 1.0'
'        x_pr = min(x_pr, wp1_rl(3, 1));'
'    elseif wp1_aim > 0.5'
'        %  옆으로 다 간 뒤에만 선수를 돌린다 — 부표 남쪽을 지나며 돌리면 뱃머리가 부표 쪽으로 (오프라인 여유 0.55 → 0.20 m)'
'        psi_pr = aimPsi(x_pr, y_pr, bk, bay_east, dock_pl_n, cam_hfov_deg, wp1_aim_mg, 1);'
'    end'
'end'
'if rl_dock_from < 1.5 || m ~= 3'
'    st = [0; 0; m; 0; 0];'
'    return'
'end'
'if mp ~= 3'
'    k = 0;  t = 0;  side = 0;  t_ok = 0;'
'end'
't = t + Ts;'
'xw = wp1_rl(1,1);  yw = wp1_rl(1,2);  xe = wp1_rl(2,1);  ye = wp1_rl(2,2);  xs = wp1_rl(3,1);'
'if side < 0.5 && (bay_src > 0.5 || t > wp1_wait)'
'    if bay_k > 2.5'
'        side = 2;'
'    else'
'        side = 1;'
'    end'
'    if (side > 1.5) == (y_n > 0)'
'        k = 3;'
'    else'
'        k = 1;'
'    end'
'end'
'if side > 1.5'
'    xt = xe;  yt = ye;  y0 = yw;'
'else'
'    xt = xw;  yt = yw;  y0 = ye;'
'end'
'if side < 0.5'
'    if y_n > 0'
'        x_pr = xe;  y_pr = ye;'
'    else'
'        x_pr = xw;  y_pr = yw;'
'    end'
'elseif k < 1.5'
'    x_pr = xs;  y_pr = y0;'
'elseif k < 2.5'
'    x_pr = xs;  y_pr = yt;'
'else'
'    x_pr = xt;  y_pr = yt;'
'end'
'd = sqrt((x_pr - x_n)^2 + (y_pr - y_n)^2);'
'if wp1_aim > 0.5'
'    if side > 0.5'
'        psi_pr = aimPsi(xt, yt, bk, bay_east, dock_pl_n, cam_hfov_deg, wp1_aim_mg, 0);   % 베이가 정해졌으니 표식 쪽으로 다 (RL 출발 선수)'
'    else'
'        psi_pr = aimPsi(x_pr, y_pr, bk, bay_east, dock_pl_n, cam_hfov_deg, wp1_aim_mg, 1);'
'    end'
'end'
'e = atan2(sin(psi_pr - psi), cos(psi_pr - psi));'
'if side > 0.5 && k > 2.5 && d < 0.6 && sqrt(u*u + v*v) < 0.2 && abs(e) < 2*pi/180'
'    t_ok = t_ok + Ts;'
'else'
'    t_ok = 0;'
'end'
'at_out = double(t_ok >= 2.0);   % 2 s 이어져야 — 돌던 중에 RL 이 출발하지 않게 (12-02 가제보: −2.9°/s 로 돌며 출발 → 베이 1 벽 여유 0.17 m)'
'if side > 0.5 && k < 2.5 && d < 0.8'
'    k = k + 1;'
'end'
'st = [k; t; m; side; t_ok];'
''
'function psi = aimPsi(xs, ys, bk, bay_east, dock_pl_n, cam_hfov_deg, mg, clip)'
'%  (xs, ys) 에서 목표 표식 bay_east(bk) 쪽 선수각 — clip = 1 이면 표식 셋의 방위가 모두 ±(화각/2 − mg) 안에 들도록 자른다'
'b = atan2(bay_east - ys, dock_pl_n - xs);'
'half = (cam_hfov_deg/2 - mg) * pi/180;'
'lo = max(b) - half;  hi = min(b) + half;'
'psi = b(bk);'
'if clip < 0.5'
'    return'
'end'
'if lo <= hi'
'    psi = min(max(psi, lo), hi);'
'else'
'    psi = 0.5 * (lo + hi);   % 셋이 다 들 수 없으면 가운데로'
'end'
}, newline);
end

function c = dockJudgeCode()
c = strjoin({
'function [dock_done, inbay, st] = DockJudge(x_n, y_n, psi, u, v, mode, yb, done_ref, st_prev, dock_judge_T, Ts)'
'%#codegen'
'%  도킹 성공 판정 (P4) — 선체 네 모서리 (4.9 x 2.46 m) 가 고른 베이 안 (북 22.5 ~ 29.8, 동 yb ± 4)'
'%  이고 대지속력 0.1 m/s 이하가 dock_judge_T 초 이어지면 끝. 위치제어 접안(BerthRef)의 판정도 그대로 받는다.'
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

function c = searchDirCode()
c = strjoin({
'function [dir, src, seen_c, st] = SearchDir(x_n, y_n, psi, mode, blob, st_prev, search_c, search_dir, blob_tol_deg, blob_max_dist, blob_min_area, blob_min_ratio, Ts)'
'%#codegen'
'%  탐색 선회 방향을 카메라 색 판정으로 정한다 (P2, 규정 5.2(6): 빨강·초록 우현 · 노랑 좌현 — search_dir 표, LLM 지시가 있으면 그것).'
'%  blob = [새 메시지; 색 코드 1빨강 2초록 3노랑; 상대방위 deg (우현 +); 면적 px]'
'%  목표 부표(모드 6·7 빨강 · 8 초록 · 9 노랑)의 지도 방위와 관측 방위가 blob_tol_deg 안이고'
'%  가깝고(blob_max_dist) 충분히 크면(blob_min_area, 그리고 거리에서 기대한 크기의 blob_min_ratio 배 이상) 그 색을 확정한다.'
'%  기대 크기 7497·(8/d)^2 px 는 가제보 실측(요구조건 7-2).'
'%  확정 전에는 search_dir 표 값 (src = 0). 확정 뒤에는 색에서 정한 방향 (src = 1).'
'%  나이가 1 s 를 넘은 관측은 쓰지 않는다 (9주차 이음새와 같은 생각).'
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
'    dir = search_dir(min(max(round(lat(kk)), 1), 3));   % 확정한 색 (1 빨강 · 2 초록 · 3 노랑) 의 방향 — 기본은 규정 [+1 +1 -1], LLM 지시가 있으면 그것 (2026-12-08)'
'    src = 1;'
'else'
'    dir = search_dir(kk);'
'    src = 0;'
'end'
'st = [lat; age];'
}, newline);
end

function c = dockSelCode()
c = strjoin({
'function [yb, bay_k, src, st] = DockSel(x_n, y_n, psi, mode, pl, st_prev, bay_east, dock_bay, dock_pl_n, dock_sel_tol, dock_sel_n, rl_dock_from, Ts)'
'%#codegen'
'%  목표 베이 고르기 (P4, 요구조건 A4 "베이 선택 일치"). 표식 색 · 모양 판정은 placard_judge.py 가 했다.'
'%  pl = [새 메시지; 일치 (1 색·모양 · 2 색만); 상대방위 deg; 고각 deg]'
'%  ToDock · Dock 모드에서 표식 방위로 동쪽 좌표 E = y + (dock_pl_n - x) tan(psi + beta) 를 내고,'
'%  가장 가까운 베이 중심과 dock_sel_tol 안이면 후보. 같은 후보가 dock_sel_n 번 이어지면 확정 (이후 고정).'
'%  rl_dock_from = 2 (WP1 에서 바로 RL) 이면 WP1 위치유지(2) 중에도 판정 — 출발점(서 · 동)을 고르려고.'
'%  확정 전에는 dock_bay 표 값 (src = 0). st = [확정 베이; 후보; 연속 수; 나이]'
'sel = st_prev(1);  cand = st_prev(2);  cnt = st_prev(3);  age = st_prev(4);'
'if pl(1) > 0.5'
'    age = 0;'
'else'
'    age = age + Ts;'
'end'
'm = round(mode);'
'if (m == 3 || m == 4 || (m == 2 && rl_dock_from > 1.5)) && sel < 0.5 && pl(1) > 0.5 && pl(2) > 0.5'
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

function c = simCamCode()
c = strjoin({
'function blob = SimCam(x_n, y_n, psi, search_c, cam_hfov_deg, cam_range)'
'%#codegen'
'%  오프라인 전용 — 카메라 대신, 탐색 부표 셋 중 화각·사거리 안에서 가장 크게 보일 것을 낸다.'
'%  면적은 가제보 실측(노랑 7497 px @ 약 8 m, 요구조건 7-2)에 거리 제곱 반비례로 맞춤.'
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
