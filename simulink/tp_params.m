% TP_PARAMS  텀프로젝트 설정 — base workspace 에 모든 값을 올린다.
%
%   >> tp_params
%
%   좌표는 전부 NED, 월드 원점(위도 35.1862095, 경도 128.5665903) 기준 [m].
%   x = 북, y = 동. 가제보 ENU (동, 북) 를 맞바꾼 값이다.
%
%   출처
%     게인·배분·운동모델      W06 · W08 강의자료 (W08_dock_setup.m, W06_setup.m)
%     월드 좌표               텀프로젝트_요구조건.md 3 장
%     장애물 구간 지그재그     TP_manual/TP_mission.m 의 mission_route() — 2026-11-19
%                             가제보 버튼 주행으로 접촉 0 건 확인된 경로 (임시, P6 에서 회피기로 교체)

%% ---------------------------------------------------------------------
%  0. 사용자 설정 — 실행할 때는 모델 맨 위 '설정' 블록 값이 이긴다
%     (Simulink 재생 버튼 → InitFcn → tp_init 이 설정 블록을 읽어 tp_user 로 넘김.
%      tp_run 도 같은 블록을 읽고, 그 위에 ovr 를 덮는다.) 여기 값은 블록이 없을 때의 기본값
%     2026-12-01 사용자 설정 화면 값을 기본으로 (베이 3 · 도킹 감시 끔 · 게인 배수 · WP1 시작 · 500 s)
% ----------------------------------------------------------------------
dock_bay      = 3;        % 도킹 목표 베이 — 1 서쪽 파랑 네모 · 2 가운데 초록 원형 · 3 동쪽 빨강 삼각형
rl_mode       = 2;        % 0 끔 · 1 개루프 (RL 지령은 기록만, 주행은 LOS) · 2 폐루프 (RL 이 몬다)
rl_use        = [1 1];    % RL 을 쓸 구간 [게이트 도킹] (1 켬 · 0 끔)
rl_dock_T     = 90;       % RL 도킹 시간 한계 [s] — 넘으면 위치제어 도킹(DockRef)이 이어받음
dock_guard_on = 0;        % RL 도킹 충돌 감시 (1 켬 — 벽에 가까워지면 위치제어로 넘김 · 0 끔)
dock_in_on    = 1;        % RL 도킹: 선체가 베이 안에 다 들어가면 (선미가 입구선 넘음) 위치제어로 넘겨 정지점 (뒷벽에서 띄움) 에서 재정렬 (1 켬 · 0 끔, 2026-12-01 사용자)
gate_guard_on = 1;        % G6 충돌 감시 — G6 부표에 부딪힐 것 같을 때만 LOS 가 넘겨받음 (1 켬 · 0 끔 = 게이트 전부 순수 RL)
rl_recover    = 1;        % 빨강 잃으면 제자리 선회 — 게이트에서 빨강이 화각 밖으로 사라지면 기억한 쪽으로 제자리 선회 → 빨강 · 초록 보이면 RL (1 켬 · 0 끔, /rl/recover 로 rl_pilot.py 에 보냄, 2026-12-01)
gate_psi_k    = 2.5;        % 게이트 헤딩 게인 배수 — 게이트에서만 헤딩 PD 출력 × 이 값 (1 = 지금, 2026-11-30)
gate_u_k      = 1.5;        % 게이트 속도 게인 배수 — 게이트에서만 속도 PI (Kp_u · Ki_u) 입력 오차 × 이 값 (1 = 지금, 2026-12-01)
dock_psi_k    = 7;        % 도킹 (4 Dock · 5 DockExit) 헤딩 게인 배수        — 구간별 배수 (2026-12-01, 사용자)
dock_u_k      = 0.5;        % 도킹 속도 게인 배수
wp_psi_k      = 2;        % 웨이포인트 이동 (3 ToDock · 6 ToSearch · 10 ToWP2 · 12 Avoid) 헤딩 게인 배수
wp_u_k        = 2;        % 웨이포인트 이동 속도 게인 배수
turn_psi_k    = 8;        % 탐색 선회 (7 · 8 · 9) 헤딩 게인 배수
turn_u_k      = 8;        % 탐색 선회 속도 게인 배수
turn_u        = 1.5;      % 탐색 선회 속력 [m/s] — 7 · 8 · 9 의 u_ref. 게인 배수는 이 값을 얼마나 빨리 따라가나일 뿐 (가제보 2026-12-02: 1.0 에 붙어 있었음)
gate_sway     = 1;      % 게이트 옆미끄러짐 잡기 — 게이트에서도 선수추진기 옆걸음 PI (v_cmd 0) 를 켬 (1 켬 · 0 끔, 2026-11-30)
wp1_aim       = 1;        % WP1 위치유지 · RL 도킹 출발 때 선수를 목표 베이 표식 쪽으로 (1 켬 · 0 끔 = 북향, 2026-12-02 사용자 — RL 이 덜 틀어 벽을 스침)
rl_dock_from  = 2;       % RL 도킹 시작 자리 — 1 베이 앞 접근점에서 정렬한 뒤 (P4) · 2 WP1 위치유지 원에서 바로
dock_sway     = 1;        % 옆걸음 마무리 (B3, 2026-12-07 사용자) — RL 이 베이 앞 (북 dock_sw_x − 0.5) 까지 몰고, 위치제어가 북 dock_sw_x 에서
                          %   선수를 서쪽 (dock_sw_psi) 으로 돌린 뒤 선수각을 묶고 순수 옆걸음으로 베이 안 정지점까지. 탈출도 옆걸음 (1 켬 · 0 끔 = 전진 접안)
T_end        = 500;      % 최대 실행 시간 [s] (규정 제한시간 15 분)
start_seg     = 1;        % 시작 구간 — 1 처음부터 (출발선 · 게이트) · 2 장애물부터 (WP2 북쪽에서 ToWP2 → HoldWP2 → Avoid, P6 시험, 2026-12-01)
avoid_on      = 1;        % 장애물 회피기 — Avoid 에서 파이썬 회피 노드 (obs_avoid.py) 의 헤딩 · 속력을 씀 (1 켬 · 0 끔 = 지그재그 LOS, 2026-12-01 P6)
avoid_u       = 1.5;      % 장애물 구간 속력 상한 [m/s] — /tp/avoid/umax 로 obs_avoid.py 에 보냄 (2026-12-02, 전 0.8. 가제보 1.5: 장애물 68 s · 여유 1.12 ~ 1.27 m · 접촉 0)
avoid_sway    = 1;        % 장애물 구간 옆미끄러짐 잡기 — Avoid 에서 선수추진기 옆걸음 PI (v_cmd 0) 를 켬 (1 켬 · 0 끔). 가제보: 끄면 막대 끝 선회 때 옆 속도 0.42 m/s (2026-12-01 P6)
gcs_on        = 1;        % GCS 창 (위성지도 · 모드 · 실시간 플롯 D4~D7, 모니터링 전용) — 1 켬 · 0 끔 (2026-12-07 P5)
gcs_every     = 0.5;      % GCS 다시 그리는 간격 [s] (기록은 매 스텝) — 줄이면 부드럽지만 그리기 부하가 늘어 동기 k 가 틀어질 수 있음
gcs_window    = 60;       % GCS 실시간 플롯이 보여 주는 최근 시간 [s]
vrx_teleport  = 1;        % VRX: 시작 전 배를 출발선 (북 −32, 동 0, 북향) 으로 순간이동 (1 켬 · 0 끔)
llm_on        = 0;        % 가산 F1 — 출발 전 자연어 임무 지시를 LLM (Gemini API) 으로 해석 (1 켬 · 0 끔). AI=1 bash run_all.sh + 키 (tools/ai/gemini.env) 일 때만 됨, 아니면 경고 후 설정값 그대로
llm_text      = '';       % LLM 임무 지시문 (설정 블록 글 칸) — 예: '도킹은 빨간 세모 베이에 하고 탐색은 규정대로'
llm_model     = '';       % Gemini 모델 — '' 이면 tools/ai/gemini.py 기본 (GEMINI_MODEL, 2026-12-15 Ollama 에서 바꿈)
tpu_ = struct();
if exist('tp_user', 'var') && isstruct(tp_user), tpu_ = tp_user; end
for f_ = fieldnames(tpu_).', eval([f_{1} ' = tpu_.(f_{1});']); end
bay_mark = {'파랑','네모'; '초록','원형'; '빨강','삼각형'};   % 해양누리 도크의 베이별 표식 (서 → 동)
if llm_on > 0.5                 % 가산 F1 — 지시에 있는 칸만 설정값 위에 얹는다 (tp_llm.m, 로그 results/f1_runs)
    tpu_ = tp_llm(tpu_, llm_text, bay_mark, llm_model);
    for f_ = fieldnames(tpu_).', eval([f_{1} ' = tpu_.(f_{1});']); end
end
if ~isfield(tpu_, 'dock_color'), dock_color = bay_mark{dock_bay,1}; end
if ~isfield(tpu_, 'dock_shape'), dock_shape = bay_mark{dock_bay,2}; end
llm_dir_ = [];                  % LLM 이 지시한 선회 방향 [빨강 초록 노랑] — 아래 search_dir 규정값보다 우선 (2026-12-08 사용자)
if isfield(tpu_, 'search_dir'), llm_dir_ = tpu_.search_dir; end
clear tp_user tpu_ f_  % 한 번 쓰고 지운다 (나중에 손으로 tp_params 를 돌릴 때 묵은 값이 끼지 않게)

%% ---------------------------------------------------------------------
%  1. 시간
% ----------------------------------------------------------------------
Ts       = 0.05;         % 제어 주기 [s]
Ts_tp    = Ts;           % TP_manual 에서 복사한 블록이 쓰는 이름
T_end_tp = T_end;

%% ---------------------------------------------------------------------
%  2. 항법 · 배 (TP_manual_setup 과 같은 값)
% ----------------------------------------------------------------------
lat0_tp = 35.1862095;   lon0_tp = 128.5665903;
d_gps   = 0.85;                          % GPS 안테나가 선체 중심 뒤로 [m]
half_beam = 1.027135;   l_bow = 0.75;
F_max     = 500;        F_bow_max = 250;
alloc_prm = [half_beam; l_bow; F_max; F_bow_max];
m_usv = 226.5;  Izz = 653;
Xu = 100;  Xuu = 150;  Yv = 100;  Yvv = 100;  Nr = 800;  Nrr = 800;
usv_p = [m_usv; Izz; Xu; Xuu; Yv; Yvv; Nr; Nrr; half_beam; l_bow];
x0_tp = [0; 0; 0; -32; 0; 0];            % [u v r 북 동 psi] — 출발선, 북향
start_pose = [-32 0 0; -2 -20 -90];     % 시작 구간별 출발 자세 [북 동 선수각 deg] — 1 출발선 · 2 WP2 북쪽 12 m 서향 (장애물 진입 게이트 동쪽)
start_seg  = min(max(round(start_seg), 1), size(start_pose, 1));
x0_tp(4:6) = [start_pose(start_seg, 1:2) deg2rad(start_pose(start_seg, 3))].';   % 오프라인 운동모델 초기 자세 (VRX 는 tp_init 이 그 자리로 순간이동)

%% ---------------------------------------------------------------------
%  3. 제어 게인 — 강의자료 그대로 (W06 · W08)
% ----------------------------------------------------------------------
%  헤딩 P-D (요각속도 되먹임) — 구조는 강의 그대로, 게인만 W04_pole_place 식으로 다시 잡음
%    강의 값 400/200 (wn 0.78) 으로는 게이트 S 자(간격 5.5 m · 좌우 2.6 m)를 늦게 따라가
%    선체-부표 여유가 -0.74 m (2026-11-26 오프라인, tools/tune_gate.m). wn 1.5 · zeta 0.9 로 올림
Kp_psi = 1469;  Kd_psi = 963;            % = 1.5^2*653,  2*0.9*sqrt(1469*653) - 800
N_max  = 2*F_max*half_beam + F_bow_max*l_bow;
Kp_u   = 300;   Ki_u   = 100;            % 전후 속도 PI
Kp_v   = 300;   Ki_v   = 100;            % 횡 속도 PI
Kb     = Ki_u / Kp_u;                    % 역계산 anti-windup
Kp_x   = 0.4;   Kp_y   = 0.4;            % 위치 P (바깥 고리)
u_max  = 1.5;   v_max  = 0.6;            % 바깥 고리 속도 지령 포화

%% ---------------------------------------------------------------------
%  4. 미션 상태 — Stateflow 의 mode 번호
% ----------------------------------------------------------------------
%   1 Gate        게이트 6쌍 (LOS · 나중에 RL)
%   2 HoldWP1     WP1 위치유지 (위치제어)
%   3 ToDock      도크 접근점까지 (LOS)
%   4 Dock        전진 도킹 (기준선: 위치제어 · 나중에 RL)
%   5 DockExit    선수 북쪽 유지한 채 후진 탈출 → 그 자리에서 좌현으로 ToSearch 점 쪽 선회 (위치제어, 2026-12-02)
%   6 ToSearch    도크 서쪽 모서리 남쪽 (북 16 · 동 −16) 까지 곧게 (LOS)
%   7 SearchRed   빨강 우현(시계) 1바퀴 (로이터)
%   8 SearchGreen 초록 우현(시계) 1바퀴
%   9 SearchYellow 노랑 좌현(반시계) 1바퀴
%  10 ToWP2       경유점 (북 −2, 동 −26) 을 거쳐 WP2 앞으로 (LOS) — 장애물 진입 게이트 부표를 피함
%  11 HoldWP2     WP2 위치유지
%  12 Avoid       장애물 구간 (지금은 지그재그 LOS · P6 에서 회피기)
%  13 Finish      종료 게이트 뒤 위치유지
n_mode = 13;
mode_name = {'Gate','HoldWP1','ToDock','Dock','DockExit','ToSearch', ...
             'SearchRed','SearchGreen','SearchYellow','ToWP2','HoldWP2','Avoid','Finish'};

%   모드별 평상 속력 u_ref [m/s] 과 LOS lookahead Δ [m]
uref_tab  = [0.8  0  1.2  0  0  1.2  1.0  1.0  1.0  1.0  0  0.8  0];
uref_tab(7:9) = turn_u;                  % 탐색 선회 속력 — 설정 블록
delta_tab = [3    5  6    5  5  6    5    5    5    6    5  4    5];

%   모드별 게인 배수 — InnerLoop 의 헤딩 PD 출력 (PsiGain) · 속도 PI 입력 (UGain) 에 곱함. 위치유지 (2 · 11 · 13) 는 1
grp_gate = 1;  grp_dock = [4 5];  grp_wp = [3 6 10 12];  grp_turn = [7 8 9];
psi_k_tab = ones(1, n_mode);  u_k_tab = ones(1, n_mode);
psi_k_tab(grp_gate) = gate_psi_k;  psi_k_tab(grp_dock) = dock_psi_k;  psi_k_tab(grp_wp) = wp_psi_k;  psi_k_tab(grp_turn) = turn_psi_k;
u_k_tab(grp_gate)   = gate_u_k;    u_k_tab(grp_dock)   = dock_u_k;    u_k_tab(grp_wp)   = wp_u_k;    u_k_tab(grp_turn)   = turn_u_k;

%% ---------------------------------------------------------------------
%  5. 웨이포인트 — LOS 를 쓰는 모드(1·3·6·10·12)만. 첫 구간은 모드에 들어온 자리에서 시작
%     열: 북 · 동 · 전환거리 R (남은 진행거리 d − x_e < R 이면 다음 점으로, W05 sw_mode 1)
% ----------------------------------------------------------------------
gate_c = [-26.0 0.0; -20.5 2.6; -15.0 2.6; -9.5 0.0; -4.0 -2.6; 1.5 -2.6];
%  P4 — 지정 표식 (dock_color · dock_shape) 은 0 장에서 dock_bay 로 정한다.
%  VRX 모델은 이것을 /tp/dock/target (std_msgs/Int32, 10·색 + 모양) 으로 발행 →
%  placard_judge.py · rl_pilot.py 가 받아서 따라 바꾼다 (띄울 때 준 --color/--shape 는 첫 값일 뿐)
dock_colors = {'빨강','초록','파랑','노랑','주황'};   % placard_judge.py 의 COLORS 순서
dock_shapes = {'삼각형','원형','네모'};               % placard_judge.py 의 SHAPES 순서
dock_target = 10*find(strcmp(dock_colors, dock_color)) + find(strcmp(dock_shapes, dock_shape));
dock_view = [17 0];       % ToDock 끝점 (북, 동) — 표식 셋이 한 화면에, 표식까지 약 12 m (요구조건 7-2: 12 m 안에서 모양 판정)
dock_pl_n  = 28.4;         % 표식 방위 → 동쪽 좌표 환산에 쓰는 표식 북 좌표 (goto dock 정지 시험 세 방위에 맞춘 값)
dock_sel_tol = 3.0;        % 베이 중심과의 허용 [m] (베이 간격 8.6 m 의 1/3)
dock_sel_n   = 5;          % 같은 베이가 이만큼 이어지면 확정 (5 Hz 에서 1 s)
dock_judge_T = 3;          % 베이 안 정지 유지 [s]
%  게이트 감시 — G6 만 (2026-11-30 사용자 "G6 에서만, 부딪힐 것 같을 때만 LOS"). 값은 11-27 게이트 감시 2차 (가제보 3판 6/6 · 접촉 0) 그대로
gate_guard   = [1.0 0.5 0.2 3.0 3.0 6.0 0.3];   % [예측 s, 부표 여유 m, 멈춤 속력 m/s, 멈춤 시간 s, 게이트 지나 다시 RL 까지 북 m, 앞보기 m, 앞보기 옆 여유 m]
if gate_guard_on, gate_guard_k = 6; else, gate_guard_k = 0; end   % 감시할 게이트 번호 (0 = 없음, 순수 RL)
dock_in_m    = 0.3;               % 선미가 베이 입구선 (북 22.5) 을 이만큼 넘으면 '다 들어감' [m] — 이때 뱃머리는 뒷벽 (29.8) 에서 약 2.1 m
dock_guard   = [1.0 0.6 0.8 dock_in_on dock_in_m];   % RL 도킹 충돌 감시 [예측 시간 s, 옆벽·칸막이 끝 여유 m, 뒷벽 여유 m, 다 들어가면 넘김 1/0, 그 입구선 여유 m] — 밑돌면 위치제어로
if ~dock_guard_on, dock_guard(2:3) = -99; end   % 감시 끔 — 여유 문턱을 없앤다 (벽 여유는 기록만)
%  옆걸음 마무리 (dock_sway) — RL 을 되도록 길게 (2026-12-07 사용자 "RL 비율을 더 늘려").
%   한계 = 돌기 전 선수가 입구선 (북 22.5) 을 넘지 않음: 선회점 19.8 → 선수 22.25.
%   제자리 선회 휩쓸 반경 2.74 m 와 입구 벽 끝 (북 22.5 · 동 yb ± 4) 사이: 좌우 어긋남 0 이면 2.1 m · 1 m 면 1.3 m
%   (좌우 1 m 넘게 어긋나면 BerthRef 가 먼저 베이 중심 줄로 옮긴 뒤 돌림)
dock_sw_x   = 19.8;              % 선회 · 옆걸음 시작점의 북 [m] (동 = 고른 베이 중심)
dock_sw_psi = deg2rad(-90);      % 옆걸음 선수각 — 서향 (우현이 북 → 베이 쪽으로 +v). 탈출 뒤 ToSearch 쪽과 거의 같은 방향
dock_sw_u   = 0.4;               % 옆걸음 기준점이 북으로 나아가는 빠르기 [m/s] (B3: |v| > 0.3 이 2 s 이상)
dock_sw_r   = 0.4;               % 선회점 도착 허용 [m]
dock_guard  = [dock_guard, dock_sway * (rl_use(2) > 0.5), dock_sw_x - 0.5];   % 6 옆걸음 마무리 · 7 RL 을 넘겨받는 북 [m] (19.3 — 선수-입구 0.75 m)
bay_east   = [-8.6 0 8.6];
dock_q_x   = 26.0;                       % 베이 안 정지점의 북 [m] (입구 북 22.5 · 뒷벽 29.8)
dock_L_app = 9.0;                        % 접근점 = 정지점에서 남쪽으로 [m] → 북 17
y_bay      = bay_east(dock_bay);

zz = [-25.59 -15.00; -28.59 -15.00; -31.42 -15.40; -34.02 -16.37; -36.61 -17.36; -38.57 -19.40
      -39.27 -22.11; -39.22 -25.06; -39.11 -28.02; -39.10 -31.01; -39.42 -33.88; -41.11 -36.15
      -43.68 -37.17; -46.46 -36.68; -48.50 -34.74; -49.26 -32.05; -49.24 -29.10; -49.19 -26.12
      -49.12 -23.15; -49.38 -20.27; -50.98 -17.95; -53.52 -16.84; -56.32 -17.25; -58.42 -19.13
      -59.26 -21.78; -59.25 -24.74; -59.19 -27.72; -59.05 -30.66; -59.23 -33.54; -60.73 -35.92
      -63.22 -37.13; -65.95 -37.80; -68.51 -38.85; -71.45 -39.00];   % (동, 북) — TP_mission 그대로
zz_ne = [zz(:,2) zz(:,1)];                                         % → (북, 동)

%  게이트 경로 — 중심을 꺾은선으로 이으면 꺾이는 곳마다 늦게 따라가 부표에 닿는다
%  (2026-11-26 오프라인: 꺾은선 · u 1.0 · Δ 5 → 선체-부표 여유 −0.61 m).
%  출발선 · 게이트 중심 6 · G6 뒤 한 점을 pchip 곡선으로 잇고 북쪽 1.5 m 간격으로 찍는다.
%  규정은 중심이 아니라 두 부표 "사이" 통과 — 좌우 진폭을 gate_amp 배로 줄여 선회를 덜 요구한다
if exist('gate_amp_ovr', 'var'), gate_amp = gate_amp_ovr; else, gate_amp = 0.7; end
gate_knots = [-32 0; gate_c(:,1) gate_amp*gate_c(:,2); 4.5 -2.6*gate_amp];
gate_n_pts = (-30.5:1.5:4.5).';
gate_path  = [gate_n_pts, pchip(gate_knots(:,1), gate_knots(:,2), gate_n_pts)];

%  WP1 위치유지 쪽 (2026-12-01, 사용자 "도킹 스테이션에 따라 WP1 부표를 중심으로 좌 우에") —
%  설정 베이 1 (서) · 2 (가운데) → 부표 서쪽, 베이 3 (동) → 부표 동쪽. 도크 쪽으로 곧게 나갈 수 있게
wp1_sgn = -1 + 2*(dock_bay > 2.5);   % −1 서쪽 · +1 동쪽
route = {
    1,  [gate_path, 0.3*ones(size(gate_path,1),1)]       % 게이트 곡선 (G6 뒤 3 m 까지)
    3,  [12.0 4.5*wp1_sgn 1.5; dock_view 2.0]   % WP1 부표를 위치유지 한 쪽 (서 · 동) 으로 돌아, 표식 셋이 다 보이는 자리로 (P4)
    6,  [16.0 -16.0 2.0]                                 % 도크 서쪽 모서리 남쪽으로 곧게 — DockExit 가 후진 뒤 제자리에서 이쪽으로 선수를 돌려 둔다
                                                        %   (2026-12-02 사용자: 전에는 (15, −5) 를 먼저 찍어 베이 1 에서 오른쪽으로 270° 돌았음)
    10, [-2.0 -26.0 2.0; -9.0 -24.5 1.5]                 % 노랑 → WP2: 진입 게이트 빨강 부표(−10, −30)·경계 로프(북 −8) 동쪽으로
    12, [zz_ne, [1.5*ones(33,1); 1.0]]                   % 지그재그 (임시)
};
wp_tab = zeros(0,3);  wp_first = ones(1, n_mode);  wp_cnt = zeros(1, n_mode);
for rr_ = 1:size(route,1)
    mm_ = route{rr_,1};  ww_ = route{rr_,2};
    wp_first(mm_) = size(wp_tab,1) + 1;   wp_cnt(mm_) = size(ww_,1);
    wp_tab = [wp_tab; ww_]; %#ok<AGROW>
end
wp_xy = wp_tab(:,1:2);   wp_R = wp_tab(:,3);
clear rr_ mm_ ww_   % 반복 변수를 base 에 남기지 않는다 (부르는 쪽 변수를 덮어쓰지 않게)

%% ---------------------------------------------------------------------
%  6. 위치유지 · 도킹 · 탐색
% ----------------------------------------------------------------------
hold_pts   = [7.5 -2.0; -12.5 -23.5; -39.0 -74.5];   % WP1 정지점 · WP2 정지점 · 종료점
%  정지 선수각 — 부표가 선체 **정횡**에 오게 (선수·선미 쪽이면 반길이 2.45 m 때문에 닿는다.
%  2026-11-26 오프라인: 진입 선수각을 그대로 쓰자 WP2 부표와 −0.51 m)
hold_psi   = deg2rad([-51 -157 -90]);
hold_buoys = [10 0; -14 -20];                        % 판정 기준 (부표 중심)
if wp1_sgn > 0                                       % 베이 3 — WP1 정지점을 부표 동쪽 대칭으로 (부표는 좌현 정횡)
    hold_pts(1,:) = [7.5 2.0];   hold_psi(1) = deg2rad(51);
end
hold_R = 5.0;   hold_V = 0.1;   hold_T = 5.0;        % 규정: 5 m 안 · 0.1 m/s 이하 · 5 s

%  RL 도킹을 WP1 에서 바로 (rl_dock_from = 2, 2026-11-30 사용자 제안)
%   WP1 원 (부표 북 10 · 동 0, 반경 5) 안에서 도크와 먼 남쪽에 북향으로 서서 위치유지 판정 →
%   카메라가 확정한 베이에 따라 출발점을 고름 → Dock 에 들어가자마자 RL.
%   원 가장 남쪽은 도크로 가는 길에 부표가 정면이라 부표가 옆으로 지나가게 서쪽 · 동쪽으로 비킨다.
%     서쪽 출발점 (베이 1 · 2): 부표에서 4.28 m (원 여유 0.72 m), 베이 2 입구로 곧게 가면 부표와 여유 ~1.0 m
%     동쪽 출발점 (베이 3)    : 대칭. 위치유지는 설정 베이 쪽에서 (12-01), 카메라가 다른 쪽 베이를 확정하면 부표 남쪽 북 5.9 를 돌아서
%       (선체 앞 끝 ↔ WP1 부표 1.15 m, 뒤 끝 ↔ G6 빨강 부표 (북 1.5 · 동 1.9) 1.2 m —
%        오프라인 1차 북 5.0 은 G6 부표와 0.22 m 였음)
wp1_rl = [7.4 -3.4; 7.4 3.4; 5.9 0];   % [서쪽 출발점; 동쪽 출발점; 돌아가는 북 (둘째 칸 안 씀)]
wp1_wait = 10;                          % 베이 확정을 기다리는 최대 시간 [s] — 넘으면 설정 베이 값으로
wp1_aim_mg = 5;                         % wp1_aim 선수를 돌려도 표식 셋이 카메라 화면 가장자리에서 이만큼 [deg] 안쪽에 (판 반폭 ~2.3° + 위치유지 흔들림)
wp1_guard_r = 0.5;                      % WP1 부표 반지름 [m] (make_haeyang_world.py sphere_buoy 0.5) — 도킹 감시에 넣음
if rl_dock_from > 1.5
    hold_pts(1,:) = wp1_rl(1 + (wp1_sgn > 0), :);   hold_psi(1) = 0;   % 설정 베이 쪽 출발점에서 북향으로 버팀 (표식 셋이 화면에)
end

%  DockRef 묶음 q
%   [정지점 북; 정지점 동; 접안 선수각; 접근 거리; R_dock; R_stop; U_berth; R_brake; T_hold; R_exit; Ts; rl_dock_from; 다 들어가면 버팀; 입구선 여유;
%    탈출 뒤 선수 돌릴 점 북; 동; 그 선회 끝 허용]
dock_q = [dock_q_x; y_bay; 0; dock_L_app; 2.0; 1.0; 0.2; 6.0; 5.0; 1.5; Ts; rl_dock_from; ...
          dock_in_on * (rl_use(2) > 0.5) * (rl_mode >= 2); dock_in_m; ...   % 13 다 들어가면 바로 정지점 버팀 (RL 도킹일 때만) · 14 입구선 여유
          wp_xy(wp_first(6), :).'; deg2rad(10); ...   % 15 · 16 탈출 뒤 선수를 돌릴 점 (ToSearch 첫 점) · 17 선회 끝 허용 [rad]
          dock_sway; dock_sw_x; dock_sw_psi; dock_sw_u; dock_sw_r];   % 18 옆걸음 마무리 · 19 선회점 북 · 20 옆걸음 선수각 · 21 옆걸음 빠르기 · 22 선회점 허용

search_c   = [28 -31; 23 -57; 7 -42];   % 빨강 · 초록 · 노랑 부표 중심
search_dir = [+1 +1 -1];                % +1 시계(우현선회) · −1 반시계(좌현선회) — 규정 5.2(6). [빨강 초록 노랑] = 카메라 색 코드 1 · 2 · 3 순서
if ~isempty(llm_dir_), search_dir = llm_dir_; end   % LLM 임무 지시가 방향을 주면 그것 (규정과 다르면 tp_llm 이 경고)
clear llm_dir_
search_rd  = 5.0;                       % 선회 반경 [m]
search_pc  = 0.313;                     % |p_c| (W07 · W08 값)
search_turns = 1.05;                    % 1 바퀴 + 여유

%  P2 — 카메라 색 판정 (SearchDir · SimCam)
cam_hfov_deg  = 80;     % 카메라 수평 화각 [deg] (요구조건 7-1)
cam_range     = 40;     % SimCam 이 보는 최대 거리 [m]
blob_tol_deg  = 8;      % 관측 방위와 목표 부표 지도 방위의 허용 차 [deg]
blob_max_dist = 30;     % 이 거리 안의 관측만 색 확정에 씀 [m]
blob_min_area = 150;    % 덩어리 최소 면적 [px] (search_color.py --min-area 와 같게)
%  P3 — RL 게이트 (RlSeam). 정책 노드는 rl/rl_pilot.py
%  rl_mode · rl_use 는 0 장 (설정 블록). 노드가 없으면 RlSeam 이 LOS 로 돌아감
rl_age_max = 1.5;    % 이보다 오래된 RL 지령은 버림 [s] — 결정 주기보다 길게: 게이트 0.46 s (τ 4.6) · 도킹 1.06 s (τ 10.6)
                     % (1.0 이면 도킹 중 1 s 마다 0.05 s 씩 RL 이 꺼졌다 켜짐 — 가제보 2026-11-27)
rl_e_max   = 0.6;    % 적분 선수각 지령이 실제 선수각에서 벌어질 수 있는 최대 [rad]
rl_lead    = 0;      % RateToPsi 앞당김 [s] — 선수각 고리 지연 보상 (연결부 조정, 0 = 끔)
rl_st0     = [99; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0];   % RlSeam [나이; u; w; active; 적분 선수각; 직전 fresh; RL 도킹 시간; 준비; 도킹 감시; 게이트 감시; 넘겨준 게이트 북; 멈춤 시간]
ds_st0     = [0; 0; 0; 99];          % DockSel [확정 베이; 후보; 연속 수; 나이]
dj_st0     = [0; 0];                 % DockJudge [유지 시간; mode_prev]
blob_min_ratio = 0.3;   % 거리에서 기대한 면적의 이 배 이상이어야 확정 (P2 VRX 1회차 오확정 대책)

%% ---------------------------------------------------------------------
%  7. 기억(단위지연) 초기값 — 함수 출력 st 를 한 스텝 늦춰 되먹인다
% ----------------------------------------------------------------------
pl_st0 = [1; -32; 0; 0; 0; 0];   % Planner  [idx; x0; y0; mode_prev; done; psi0]
tc_st0 = [0; 0; 0; 0];           % TurnCount [th_prev; acc; armed; mode_prev]
dk_st0 = [0; 0; 0; 0; 0];        % DockRef  [phase; t_hold; mode_prev; RL 없이 지난 시간; 옆걸음 기준점 북]
wr_st0 = [0; 0; 0; 0; 0];        % Wp1Prep  [경유 순번; 모드 시간; mode_prev; 출발 쪽 1 서 · 2 동; 출발 조건 이어진 시간 s]
hj_st0 = [0; 0];                 % HoldJudge [t; mode_prev]
sd_st0 = [0; 0; 0; 99];          % SearchDir [색 빨강·초록·노랑 자리; 나이]

%% ---------------------------------------------------------------------
%  8. 로그 — Core 안 To Workspace 'tp_log' 의 열 순서
% ----------------------------------------------------------------------
log_cols = {'t','mode','x_n','y_n','psi','u','v','r','psi_ref','u_cmd','v_cmd', ...
            'x_ref','y_ref','FL','FR','FB','wp_idx','turns','dock_phase','hold_t','y_e', ...
            'blob_c','blob_b','blob_a','search_dir_cmd','dir_src','seen_c', ...
            'rl_ok','rl_u','rl_w','rl_active', ...
            'yb_sel','bay_sel','bay_src','inbay','pl_match','pl_bear', ...
            'rl_guard','dock_clr','oa'};   % oa = AvoidSeam 이 회피기 지령을 씀 (P6)

%% ---------------------------------------------------------------------
%  9. ROS · 실행
% ----------------------------------------------------------------------
ros_domain_id = '7';

%% ---------------------------------------------------------------------
%  10. 강의 모델에서 가져온 블록이 쓰는 이름 (build_tp_lecture — W08 · W09 블록을 복사해 쓴다)
% ----------------------------------------------------------------------
%  강의 모델 위치는 build_tp_lecture 가 다시 지을 때만 tp_course 로 찾는다 (절대경로를 두지 않는다)
Ts_ctrl  = Ts;                         % W08 · W09 블록의 표본시간 이름
wp_north = wp_xy(:,1);  wp_east = wp_xy(:,2);   % 경로표 (W08 WpManager · W09 GoalPublisher 의 상수 블록)
wp_rng   = [wp_first; wp_cnt];         % 모드 m 의 점 = wp_rng(1,m) 번부터 wp_rng(2,m) 개
oa_timeout = 0.5;                      % W09 AvoidSeam — 회피 지령이 끊겼다고 볼 시간 [s]
avoid_exit_e = -72.5;                  % Avoid 끝 — 선체 중심이 동 이 값보다 서쪽 (선미까지 종료 게이트 동 −70 을 지남, P6)
origin_north = 0;  origin_east = 0;    % W09 GoalPublisher — 텀프로젝트 NED 는 월드 원점 기준이라 0
stop_hold  = 10;                       % W09 AutoStop — 항법이 이만큼 끊기면 멈춤 [s]
animate = 0;  animate_every = 0.5;   % TP_manual 블록 호환 (GCS 는 P5)

rl_from_txt = {'접근점', 'WP1'};
seg_txt = {'처음부터', '장애물부터 (WP2 앞)'};
fprintf(['tp_params: 모드 %d 개, 웨이포인트 %d 개, 목표 베이 %d (%s %s, 동 %+.1f m) · 시작 %s\n' ...
         '           RL 모드 %d · 게이트 %d (G6 감시 %d · 옆미끄러짐 잡기 %d · 빨강 잃으면 제자리 선회 %d) · 도킹 %d (한계 %g s, 감시 %d, 다 들어가면 위치제어 %d, 시작 %s) · 실행 %g s · 순간이동 %d · 회피기 %d (옆미끄러짐 잡기 %d)\n' ...
         '           속력 — 탐색 선회 %g m/s · 장애물 구간 상한 %g m/s\n'], ...
        n_mode, size(wp_xy,1), dock_bay, dock_color, dock_shape, y_bay, seg_txt{start_seg}, ...
        rl_mode, rl_use(1), gate_guard_on, gate_sway, rl_recover, rl_use(2), rl_dock_T, dock_guard_on, dock_in_on, ...
        rl_from_txt{1 + (rl_dock_from > 1.5)}, T_end, vrx_teleport, avoid_on, avoid_sway, turn_u, avoid_u);
fprintf('           게인 배수 헤딩 / 속도 — 게이트 %g / %g · 도킹 %g / %g · 웨이포인트 %g / %g · 선회 %g / %g\n', ...
        gate_psi_k, gate_u_k, dock_psi_k, dock_u_k, wp_psi_k, wp_u_k, turn_psi_k, turn_u_k);
