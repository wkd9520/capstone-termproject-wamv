function out = tp_gcs(v, mdl)
% TP_GCS  텀프로젝트 GCS — 위성지도 위 실시간 항적 · 선체 선수방향 · 현재 모드 (D1~D3)
%         + 실시간 플롯 D4~D7 (명령 대비 실제, 주행 중 RMS). **모니터링 전용**
%
%   tp_gcs('init', mdl)   실행 전 창을 세운다 — tp_init (InitFcn) 이 부른다. gcs_on = 0 이면 세우지 않는다
%   tp_gcs(v)             모델 GCS 블록 (MATLAB Function, coder.extrinsic) 이 제어 주기마다 부른다
%                         v = 로그 한 줄 — tp_log 와 같은 열 (tp_params 의 log_cols 순서)
%   tp_gcs('final')       끝난 뒤 마지막 화면 + RMS 를 명령 창에 — tp_stop 이 부른다
%   S = tp_gcs('result')  주행 중 센 RMS · 그리기 시간 (검증용)
%   f = tp_gcs()          그림 핸들
%
%   모니터링 전용 (규정 4.2(12)) — 버튼 · 키 · 지도 클릭 콜백이 하나도 없다. 명령은 Simulink 만 낸다.
%   바탕: 강의 TP_manual/TP_gcs.m (위성지도 · 항적 · 선체 모양 · 그래프 · 위경도 환산식) — 조종 부분을 빼고 다시 씀
%
%   화면
%     맨 위      현재 모드 (Stateflow 상태 이름 = mode_name) · RL 표시 (주황 = RL 정책이 배를 모는 중) · 지령 쪽
%     왼쪽       위성지도 — 코스 (게이트 · WP 부표 · 도크 · 탐색 부표 · 장애물 구간), 노랑 항적, 하늘색 선체, 빨강 선수방향
%     왼쪽 아래  지금 도는 로직 — 판단 (Stateflow 목표 · 다음 모드 조건) · 유도 (RL / LOS / 로이터 / 위치제어 / VFH)
%                · 제어 (Simulink PID → 배분) · 인지 (어느 ROS 노드) · 진행. 그 아래 현재값 (위경도 · 선수각 · 속력 · 추력)
%     선체 색    지령 쪽 — 주황 RL · 자홍 회피기 · 초록 위치제어 · 하늘 LOS
%     오른쪽     D4 ψ vs ψref · D5 u vs u_cmd · D6 v vs v_cmd · D7 x·y vs x_ref·y_ref — 제목에 주행 중 RMS (tp_rms 와 같은 정의)
%   부하: 기록은 매 스텝, 그리기는 gcs_every [s] 마다 (기본 0.5). 한 번 그리는 시간을 재서 result 에 남긴다
persistent G
out = 0;
if nargin == 0
    out = [];
    if ~isempty(G) && isfield(G, 'fig') && isvalid(G.fig), out = G.fig; end
    return
end
if ischar(v) || isstring(v)
    switch char(v)
        case 'init'
            G = build(char(mdl));
        case 'final'
            if ~isempty(G) && G.on && G.n > 0
                draw(G);  drawnow;
                fprintf('[GCS] 실시간 플롯 RMS (주행 중 센 값) — %s\n', rmsLine(G));
                fprintf('[GCS] 그리기 %d 번, 한 번 평균 %.0f ms · 최대 %.0f ms (간격 %.2f s)\n', ...
                        G.nDraw, 1e3 * G.drawSum / max(G.nDraw, 1), 1e3 * G.drawMax, G.every);
            end
        case 'result'
            out = result(G);
    end
    return
end
if isempty(G) || ~G.on
    return
end
G = record(G, double(v(:)).');
if G.t - G.tDraw >= G.every && isvalid(G.fig)
    G.tDraw = G.t;
    w = tic;
    draw(G);
    drawnow limitrate
    dt = toc(w);
    G.nDraw = G.nDraw + 1;  G.drawSum = G.drawSum + dt;  G.drawMax = max(G.drawMax, dt);
end
end

% =====================================================================
function G = build(mdl)
B = @(nm, def) base_or(nm, def);
G.on = B('gcs_on', 1) > 0.5;
old = findall(0, 'Type', 'figure', 'Tag', 'TP_gcs');
delete(old);
if ~G.on
    return
end
G.mdl   = mdl;
G.every = B('gcs_every', 0.5);
G.win   = B('gcs_window', 60);
G.Ts    = B('Ts', 0.05);
G.nw    = round(3 / G.Ts);                       % 정상상태 창 3 s (tp_rms 와 같음)
G.lat0  = B('lat0_tp', 35.1862095);
G.lon0  = B('lon0_tp', 128.5665903);
[G.dLat, G.dLon] = deg_per_m(G.lat0);
G.names = B('mode_name', {});
col = B('log_cols', {});
for n = {'t','mode','x_n','y_n','psi','u','v','r','psi_ref','u_cmd','v_cmd','x_ref','y_ref', ...
         'FL','FR','FB','rl_ok','oa','bay_sel','turns', ...
         'rl_active','rl_u','rl_w','rl_guard','hold_t','search_dir_cmd','dir_src','dock_phase'}
    G.c.(n{1}) = find(strcmp(col, n{1}));
end
%  기록 — [t mode x y psi u v psiref(펼친 값) ucmd vcmd xref yref]
G.D = zeros(round(B('T_end', 500) / G.Ts) + 400, 12);
G.n = 0;  G.t = 0;  G.tDraw = -inf;  G.prRaw = NaN;  G.prU = 0;
G.last = zeros(1, numel(col));
G.sq = zeros(1, 4);  G.cnt = zeros(1, 4);  G.in7 = [false false];
G.nDraw = 0;  G.drawSum = 0;  G.drawMax = 0;  G.w0 = [];
G.crit = [5 0.2 0.15 1.0];
G.refModes = [2 3 4 5 11 13];                  % 위치 목표점 (x_ref · y_ref) 을 쓰는 모드 — 위치유지 · 도킹 · 탈출 · 끝
G.holdT = B('hold_T', 5);  G.req = B('search_turns', 1.05);  G.rd = B('search_rd', 5);   % 로직 칸의 진행 표시
G.sway = B('dock_sway', 0) > 0.5;             % 옆걸음 마무리 — D6 은 옆걸음 단계 (dock_phase 7) 만 (tp_rms 와 같음)
G.dockC = B('dock_color', '');  G.dockS = B('dock_shape', '');

scr = get(0, 'ScreenSize');
w = min(1600, scr(3) - 40);  h = min(900, scr(4) - 100);
G.fig = figure('Name', sprintf('TP GCS — %s (모니터링 전용)', mdl), 'NumberTitle', 'off', 'Tag', 'TP_gcs', ...
               'Color', 'w', 'Position', [20, max(scr(4) - h - 60, 40), w, h], 'MenuBar', 'none', 'ToolBar', 'none');
set(G.fig, 'DefaultAxesFontName', 'Malgun Gothic', 'DefaultTextFontName', 'Malgun Gothic', ...
           'DefaultLegendFontName', 'Malgun Gothic');

% --- 맨 위 띠: 모드 · 지령 -------------------------------------------------
axB = axes('Parent', G.fig, 'Position', [0 0.925 1 0.075], 'XLim', [0 1], 'YLim', [0 1], 'Visible', 'off');
patch(axB, [0 1 1 0], [0 0 1 1], [0.10 0.16 0.28], 'EdgeColor', 'none');
G.hMode = text(axB, 0.012, 0.5, 'Run 을 누르면 시작', 'Color', [1 0.82 0.2], 'FontSize', 20, 'FontWeight', 'bold', ...
               'VerticalAlignment', 'middle', 'Interpreter', 'none');
%  RL 표시 — RL 정책이 실제로 배를 모는 동안 주황으로 켜진다
G.hBadge = patch(axB, [0.245 0.505 0.505 0.245], [0.14 0.14 0.86 0.86], [0.30 0.33 0.38], ...
                 'EdgeColor', [0.55 0.58 0.62], 'LineWidth', 1.2);
G.hBadgeT = text(axB, 0.375, 0.5, 'RL 안 씀', 'Color', [0.85 0.87 0.9], 'FontSize', 13, 'FontWeight', 'bold', ...
                 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', 'Interpreter', 'none');
G.hDrv  = text(axB, 0.52, 0.5, '', 'Color', 'w', 'FontSize', 13, 'VerticalAlignment', 'middle', 'Interpreter', 'none');
G.hClk  = text(axB, 0.988, 0.5, '', 'Color', 'w', 'FontSize', 12, 'VerticalAlignment', 'middle', ...
               'HorizontalAlignment', 'right', 'Interpreter', 'none');

% --- 위성지도 --------------------------------------------------------------
G.gx = geoaxes(G.fig, 'Position', [0.06 0.37 0.445 0.525], 'FontName', 'Malgun Gothic');
G.basemap = 'none';
for b = {'satellite', 'topographic', 'streets-light', 'none'}
    try
        geobasemap(G.gx, b{1});  drawnow
        G.basemap = b{1};
        break
    catch
    end
end
hold(G.gx, 'on');
[la, lo] = ll(G, [-50 37], [-80 18]);
geolimits(G.gx, la, lo);
G.gx.LatitudeLabel.String = '';  G.gx.LongitudeLabel.String = '';
course(G, B);
G.hTrail = geoplot(G.gx, NaN, NaN, '-', 'Color', [1.00 0.92 0.10], 'LineWidth', 2.0);
G.hRef   = geoplot(G.gx, NaN, NaN, '+', 'Color', [1 1 1], 'MarkerSize', 10, 'LineWidth', 1.5);
G.hHull  = geoplot(G.gx, NaN, NaN, '-', 'Color', [0.10 0.95 1.00], 'LineWidth', 2.4);
G.hHead  = geoplot(G.gx, NaN, NaN, '-', 'Color', [1.00 0.15 0.15], 'LineWidth', 2.4);
title(G.gx, sprintf(['위성지도 (%s) — 노랑 항적 · 빨강 선수방향 · 흰 + 목표점 · 선체 색 = 지령 쪽 ' ...
      '(주황 RL · 자홍 회피기 · 초록 위치제어 · 하늘 LOS)'], G.basemap), 'FontSize', 9);
G.tr = nan(ceil(size(G.D, 1) / 5), 2);  G.ntr = 0;   % 항적 — 0.25 s 마다 한 점

% --- 지금 도는 로직 -----------------------------------------------------------
axL = axes('Parent', G.fig, 'Position', [0.045 0.112 0.46 0.222], 'XLim', [0 1], 'YLim', [0 1], ...
           'XTick', [], 'YTick', [], 'Box', 'on', 'Color', [1.00 0.98 0.93], ...
           'XColor', [0.85 0.78 0.6], 'YColor', [0.85 0.78 0.6]);
G.logic = text(axL, 0.012, 0.965, {'지금 도는 로직 — Run 을 누르면 나온다'}, ...
               'FontSize', 10.5, 'Interpreter', 'none', 'VerticalAlignment', 'top');

% --- 현재값 ------------------------------------------------------------------
axT = axes('Parent', G.fig, 'Position', [0.045 0.012 0.46 0.09], 'XLim', [0 1], 'YLim', [0 1], ...
           'XTick', [], 'YTick', [], 'Box', 'on', 'Color', [0.97 0.98 1.00], ...
           'XColor', [0.8 0.84 0.88], 'YColor', [0.8 0.84 0.88]);
G.txt = text(axT, 0.012, 0.93, {'모니터링 전용 — 이 창에는 조종 입력이 없다 (명령은 Simulink 가 낸다)'}, ...
             'FontSize', 9, 'Interpreter', 'none', 'VerticalAlignment', 'top');

% --- 실시간 플롯 D4 ~ D7 ---------------------------------------------------
x0 = 0.565;  wd = 0.415;  ht = 0.175;  yb = [0.715 0.49 0.265 0.045];
ylab = {'\psi [deg]', 'u [m/s]', 'v [m/s]', '위치 [m]'};
for k = 1:4
    G.ax(k) = axes('Parent', G.fig, 'Position', [x0 yb(k) wd ht]); %#ok<LAXES>
    hold(G.ax(k), 'on');  grid(G.ax(k), 'on');  box(G.ax(k), 'on');
    ylabel(G.ax(k), ylab{k});
    G.hT(k) = title(G.ax(k), '', 'FontSize', 10, 'FontWeight', 'bold', 'Interpreter', 'tex');
end
xlabel(G.ax(4), '시간 [s]');
red = [0.86 0.08 0.08];  blk = [0.15 0.15 0.15];
G.hL(1) = plot(G.ax(1), NaN, NaN, '--', 'Color', blk, 'LineWidth', 1.3);
G.hL(2) = plot(G.ax(1), NaN, NaN, '-',  'Color', red, 'LineWidth', 1.4);
legend(G.ax(1), {'\psi_{ref} 명령', '\psi 실제'}, 'Location', 'northwest', 'FontSize', 8);
set(G.ax(1), 'YLim', [-200 200], 'YTick', -180:90:180);
G.hL(3) = plot(G.ax(2), NaN, NaN, '--', 'Color', blk, 'LineWidth', 1.3);
G.hL(4) = plot(G.ax(2), NaN, NaN, '-',  'Color', red, 'LineWidth', 1.4);
legend(G.ax(2), {'u_{cmd}', 'u'}, 'Location', 'northwest', 'FontSize', 8);
G.hL(5) = plot(G.ax(3), NaN, NaN, '--', 'Color', blk, 'LineWidth', 1.3);
G.hL(6) = plot(G.ax(3), NaN, NaN, '-',  'Color', red, 'LineWidth', 1.4);
legend(G.ax(3), {'v_{cmd}', 'v'}, 'Location', 'northwest', 'FontSize', 8);
G.hL(7) = plot(G.ax(4), NaN, NaN, '--', 'Color', [0.11 0.31 0.85], 'LineWidth', 1.2);
G.hL(8) = plot(G.ax(4), NaN, NaN, '-',  'Color', [0.11 0.31 0.85], 'LineWidth', 1.5);
G.hL(9) = plot(G.ax(4), NaN, NaN, '--', 'Color', [0.05 0.58 0.53], 'LineWidth', 1.2);
G.hL(10) = plot(G.ax(4), NaN, NaN, '-', 'Color', [0.05 0.58 0.53], 'LineWidth', 1.5);
legend(G.ax(4), {'x_{ref} 북', 'x', 'y_{ref} 동', 'y'}, 'Location', 'northwest', 'FontSize', 8, 'NumColumns', 2);
G = titles(G);
drawnow
end

% =====================================================================
function course(G, B)
%  코스 — tp_params 의 같은 좌표 (게이트 · WP 부표 · 도크 · 탐색 부표) 와 장애물 구간 (tp_eval 과 같은 표)
gx = G.gx;  th = linspace(0, 2*pi, 61);
gc = B('gate_c', zeros(0, 2));
[a, o] = ll(G, gc(:, 1), gc(:, 2) + 4.5);  geoplot(gx, a, o, 'o', 'MarkerSize', 6, 'Color', 'w', 'MarkerFaceColor', [0.95 0.1 0.1]);
[a, o] = ll(G, gc(:, 1), gc(:, 2) - 4.5);  geoplot(gx, a, o, 'o', 'MarkerSize', 6, 'Color', 'w', 'MarkerFaceColor', [0.1 0.8 0.2]);
hb = B('hold_buoys', zeros(0, 2));
for k = 1:size(hb, 1)
    [a, o] = ll(G, hb(k, 1) + 5*cos(th), hb(k, 2) + 5*sin(th));  geoplot(gx, a, o, ':', 'Color', [1 0.6 0.1], 'LineWidth', 1.5);
    [a, o] = ll(G, hb(k, 1), hb(k, 2));  geoplot(gx, a, o, 'o', 'MarkerSize', 7, 'Color', 'w', 'MarkerFaceColor', [1 0.55 0.1]);
    text(gx, a, o + 3*G.dLon, sprintf('WP%d', k), 'Color', 'w', 'FontWeight', 'bold', 'FontSize', 10);
end
be = B('bay_east', [-8.6 0 8.6]);  yb = B('y_bay', NaN);
for k = 1:numel(be)
    [a, o] = ll(G, [22.5 29.8 29.8 22.5], be(k) + [-4 -4 4 4]);
    if abs(be(k) - yb) < 0.1
        geoplot(gx, a, o, '-', 'Color', [1 0.9 0.1], 'LineWidth', 2.6);
    else
        geoplot(gx, a, o, '-', 'Color', [0.35 0.55 1.0], 'LineWidth', 1.4);
    end
end
[a, o] = ll(G, 32.5, be(1) - 4);  text(gx, a, o, '도크 (노랑 = 목표 베이)', 'Color', 'w', 'FontSize', 9);
sc = B('search_c', zeros(0, 2));  rd = B('search_rd', 5);  cc = [0.95 0.1 0.1; 0.1 0.8 0.2; 1 0.9 0.1];
for k = 1:min(3, size(sc, 1))
    [a, o] = ll(G, sc(k, 1) + rd*cos(th), sc(k, 2) + rd*sin(th));  geoplot(gx, a, o, '--', 'Color', cc(k, :), 'LineWidth', 1.0);
    [a, o] = ll(G, sc(k, 1), sc(k, 2));  geoplot(gx, a, o, 'o', 'MarkerSize', 8, 'Color', 'w', 'MarkerFaceColor', cc(k, :));
end
[a, o] = ll(G, [-8 -8 -46 -46 -8], [-30 -70 -70 -30 -30]);  geoplot(gx, a, o, '-', 'Color', [1 0.3 1], 'LineWidth', 1.4);
[a, o] = ll(G, -6, -69);  text(gx, a, o, '장애물 구간', 'Color', [1 0.6 1], 'FontSize', 9);
bar = [-34 -33.5 1.59174; -44 -20.5 1.54636; -54 -33.5 1.59872; -64 -20.5 1.54985];   % (동, 북, ENU yaw) 22 m 막대
for b = 1:size(bar, 1)
    c = cos(bar(b, 3));  s = sin(bar(b, 3));
    [a, o] = ll(G, bar(b, 2) + s*[-11 11], bar(b, 1) + c*[-11 11]);
    geoplot(gx, a, o, '-', 'Color', [0.95 0.95 0.95], 'LineWidth', 3);
end
cir = [-34 -11; -44 -43; -54 -11; -64 -43; -31.8 -26; -31.8 -40; -49 -44.8; -59 -10.2; -67.5 -14; ...
       -39 -8.6; -59 -45.4; -67 -8.6; -30 -10; -30 -20; -70 -34; -70 -44];         % 돔 · 기둥 · 진입/종료 부표 (동, 북)
[a, o] = ll(G, cir(:, 2), cir(:, 1));  geoplot(gx, a, o, 'o', 'MarkerSize', 5, 'Color', [0.95 0.95 0.95], 'MarkerFaceColor', [0.6 0.6 0.6]);
[a, o] = ll(G, -32, 0);  geoplot(gx, a, o, 's', 'MarkerSize', 9, 'Color', 'w', 'LineWidth', 1.5);
text(gx, a, o + 3*G.dLon, '출발', 'Color', 'w', 'FontWeight', 'bold', 'FontSize', 10);
end

% =====================================================================
function G = record(G, v)
c = G.c;
G.last = v;
if isempty(G.w0), G.w0 = tic; end
G.t = v(c.t);
md = round(v(c.mode));
pr = v(c.psi_ref);
if isnan(G.prRaw), G.prU = pr; else, G.prU = G.prU + angle(exp(1i*(pr - G.prRaw))); end
G.prRaw = pr;
G.n = G.n + 1;
if G.n > size(G.D, 1), G.D(end + 2000, 1) = 0; end
n = G.n;
G.D(n, :) = [G.t md v(c.x_n) v(c.y_n) v(c.psi) v(c.u) v(c.v) G.prU v(c.u_cmd) v(c.v_cmd) v(c.x_ref) v(c.y_ref)];
if mod(n, 5) == 1                                     % 항적 0.25 s 마다
    G.ntr = G.ntr + 1;
    if G.ntr > size(G.tr, 1), G.tr(end + 500, :) = NaN; end
    G.tr(G.ntr, :) = [v(c.x_n) v(c.y_n)];
end
%  RMS 표본 — tp_rms 와 같은 정의를 표본마다 이어서 센다
run = md >= 1 && md <= 12;
if run && n > G.nw
    seg = G.D(n - G.nw:n, 8);
    if max(seg) - min(seg) < deg2rad(5)
        e = rad2deg(angle(exp(1i*(pr - v(c.psi)))));  G.sq(1) = G.sq(1) + e^2;  G.cnt(1) = G.cnt(1) + 1;
    end
    seg = G.D(n - G.nw:n, 9);
    if max(seg) - min(seg) < 0.05
        e = v(c.u_cmd) - v(c.u);  G.sq(2) = G.sq(2) + e^2;  G.cnt(2) = G.cnt(2) + 1;
    end
end
if md == 4 && (~G.sway || round(v(c.dock_phase)) == 7)
    e = v(c.v_cmd) - v(c.v);  G.sq(3) = G.sq(3) + e^2;  G.cnt(3) = G.cnt(3) + 1;
end
k7 = find([2 11] == md);
if ~isempty(k7)
    d = hypot(v(c.x_ref) - v(c.x_n), v(c.y_ref) - v(c.y_n));
    if d < 2.0, G.in7(k7) = true; end
    if G.in7(k7)
        G.sq(4) = G.sq(4) + d^2;  G.cnt(4) = G.cnt(4) + 1;
    end
end
end

% =====================================================================
function draw(G)
c = G.c;  v = G.last;  t = G.t;
md = round(v(c.mode));
nm = '-';
if md >= 1 && md <= numel(G.names), nm = G.names{md}; end
%  지금 지령을 내는 쪽 — DriverView 와 같은 규칙 (RL 이 고름 > 회피기 > 위치제어 모드 > LOS)
%    rl_ok     = RlSeam 이 RL 지령을 실제로 골랐다 (배를 RL 이 몬다)
%    rl_active = rl_pilot.py 가 지령을 내는 중 (골랐는지와 별개 — 감시 · 인계로 안 쓸 수 있음)
rlUse = v(c.rl_ok) > 0.5;  rlOn = v(c.rl_active) > 0.5;
pol = '';
if md == 1, pol = '게이트 정책 GateNavigation'; elseif md == 4, pol = '도킹 정책 UGVDocking'; end
if rlUse,                           drv = 'RL 정책';               hc = [1.00 0.55 0.00];
elseif v(c.oa) > 0.5,               drv = '장애물 회피기 (VFH)';   hc = [1.00 0.30 1.00];
elseif any(md == [2 4 5 11 13]),    drv = '위치제어';             hc = [0.20 0.95 0.35];
else,                               drv = 'LOS · 헤딩 추종';       hc = [0.10 0.95 1.00];
end
set(G.hMode, 'String', sprintf('모드 %d  %s', md, nm));
set(G.hDrv,  'String', ['지령: ' drv]);
if rlUse
    set(G.hBadge, 'FaceColor', [0.95 0.50 0.05], 'EdgeColor', [1 0.85 0.4]);
    set(G.hBadgeT, 'String', ['RL 사용 중 · ' pol], 'Color', 'w');
elseif rlOn && any(md == [1 4])
    set(G.hBadge, 'FaceColor', [0.45 0.33 0.12], 'EdgeColor', [0.95 0.6 0.2]);
    set(G.hBadgeT, 'String', 'RL 넘김 → 고전 제어 (감시 · 인계)', 'Color', [1 0.85 0.6]);
else
    set(G.hBadge, 'FaceColor', [0.30 0.33 0.38], 'EdgeColor', [0.55 0.58 0.62]);
    set(G.hBadgeT, 'String', 'RL 안 씀', 'Color', [0.85 0.87 0.9]);
end
set(G.hHull, 'Color', hc);
set(G.logic, 'String', logicText(G, v, md, rlUse, rlOn, pol));
wall = toc(G.w0);
set(G.hClk,  'String', sprintf('t = %6.1f s   (벽시계 %5.1f s · 실시간 비 %.2f)', t, wall, t / max(wall, eps)));

%  지도
if G.ntr > 0
    [a, o] = ll(G, [G.tr(1:G.ntr, 1); v(c.x_n)], [G.tr(1:G.ntr, 2); v(c.y_n)]);
    set(G.hTrail, 'LatitudeData', a, 'LongitudeData', o);
end
L = 2.45*2.0;  Bh = 1.23*2.0;                          % 선체 모양 (WAM-V 4.9 × 2.46 m) 을 2 배로 — 지도에서 보이게
bx = L*[-1 -1 0.45 1 0.45 -1];  by = Bh*[1 -1 -1 0 1 1];
cs = cos(v(c.psi));  sn = sin(v(c.psi));
[a, o] = ll(G, v(c.x_n) + bx*cs - by*sn, v(c.y_n) + bx*sn + by*cs);
set(G.hHull, 'LatitudeData', a, 'LongitudeData', o);
[a, o] = ll(G, v(c.x_n) + [0 3*L]*cs, v(c.y_n) + [0 3*L]*sn);
set(G.hHead, 'LatitudeData', a, 'LongitudeData', o);
if any(md == G.refModes)                               % 목표점은 위치제어를 쓰는 모드에서만 (나머지 모드의 x_ref · y_ref 는 0)
    [a, o] = ll(G, v(c.x_ref), v(c.y_ref));
else
    a = NaN;  o = NaN;
end
set(G.hRef, 'LatitudeData', a, 'LongitudeData', o);

%  현재값
[la, lo] = ll(G, v(c.x_n), v(c.y_n));
psd = rad2deg(angle(exp(1i*v(c.psi))));
set(G.txt, 'String', { ...
    sprintf('위도 %.7f°  경도 %.7f°  (GPS → 북 %+.2f · 동 %+.2f m)    선수각 %+6.1f°  속력 %4.2f m/s', ...
            la, lo, v(c.x_n), v(c.y_n), psd, hypot(v(c.u), v(c.v))), ...
    sprintf('추력  좌 %+5.0f   우 %+5.0f   선수 %+5.0f N      모니터링 전용 — 이 창에는 조종 입력이 없다', ...
            v(c.FL), v(c.FR), v(c.FB))});

%  실시간 플롯 — 최근 gcs_window 초
D = G.D(1:G.n, :);
i0 = find(D(:, 1) >= t - G.win, 1);
E = D(i0:end, :);  T = E(:, 1);
pr = rad2deg(angle(exp(1i*E(:, 8))));  ps = rad2deg(angle(exp(1i*E(:, 5))));
pr([false; abs(diff(pr)) > 180]) = NaN;  ps([false; abs(diff(ps)) > 180]) = NaN;   % ±180 건너뛰는 곳은 끊음
set(G.hL(1), 'XData', T, 'YData', pr);      set(G.hL(2), 'XData', T, 'YData', ps);
set(G.hL(3), 'XData', T, 'YData', E(:, 9)); set(G.hL(4), 'XData', T, 'YData', E(:, 6));
set(G.hL(5), 'XData', T, 'YData', E(:, 10)); set(G.hL(6), 'XData', T, 'YData', E(:, 7));
use = ismember(E(:, 2), G.refModes);  xr = E(:, 11);  yr = E(:, 12);  xr(~use) = NaN;  yr(~use) = NaN;
set(G.hL(7), 'XData', T, 'YData', xr); set(G.hL(8), 'XData', T, 'YData', E(:, 3));
set(G.hL(9), 'XData', T, 'YData', yr); set(G.hL(10), 'XData', T, 'YData', E(:, 4));
te = 10*ceil(max(t, 1)/10);  xl = [max(0, te - G.win), max(te, G.win)];
if ~isequal(get(G.ax(1), 'XLim'), xl), set(G.ax, 'XLim', xl); end
pad_y(G.ax(2), E(:, [6 9]), 0.5);
pad_y(G.ax(3), E(:, [7 10]), 0.2);
pad_y(G.ax(4), [E(:, 3); E(:, 4); xr; yr], 10);
titles(G);
end

function s = logicText(G, v, md, rlUse, rlOn, pol)
%  지금 도는 로직 — 판단 (Stateflow) · 유도 · 제어 (Simulink) · 인지 (ROS 2) · 진행. 모드 표는 MissionFSM 차트와 같은 전이
c = G.c;
if md < 1 || md > 13
    s = {'지금 도는 로직 — 시작 전'};
    return
end
%        목표                                     다음 모드로 넘어가는 조건
M = {'게이트 6 쌍을 순서대로 통과',             '마지막 게이트 경로점 도달 (at_end)'
     'WP1 위치유지 — 5 m 안 · 0.1 m/s 이하 5 s', '위치유지 판정 성공 (hold_ok)'
     '도크 앞 접근점으로 — 표식으로 베이 확정',  '접근점 도달 (at_end)'
     '지정 표식 베이로 진입 · 베이 안 정지',     '베이 안 정지 판정 (dock_done)'
     '도크에서 빠져나옴 (후진 · 옆걸음)',        '도크 밖 지점 도달 (exit_done)'
     '탐색 구역 (빨강 부표) 으로',               '경로 끝 (at_end)'
     '빨강 부표 둘레 선회',                      '선회 바퀴 ≥ 요구 바퀴 (turns)'
     '초록 부표 둘레 선회',                      '선회 바퀴 ≥ 요구 바퀴 (turns)'
     '노랑 부표 둘레 선회',                      '선회 바퀴 ≥ 요구 바퀴 (turns)'
     'WP2 로',                                   '경로 끝 (at_end)'
     'WP2 위치유지 — 5 m 안 · 0.1 m/s 이하 5 s', '위치유지 판정 성공 (hold_ok)'
     '장애물 구간을 지나 종료 게이트로',         '종료 게이트 (동 −70) 지남 (at_end)'
     '완주 — 제자리 유지',                       '(마지막 모드)'};
if md < 13, nx = G.names{md + 1}; else, nx = '-'; end
%  유도 (무엇이 헤딩 · 속도 기준을 만드나) · 인지 (무엇을 보나)
switch md
    case 1
        if rlUse
            gd = {sprintf('RL 정책 GateNavigation.onnx (rl_pilot.py) → 지령 u %.2f m/s · 선회율 %+.2f rad/s', v(c.rl_u), v(c.rl_w)), ...
                  '      → Simulink RlSeam 이 받아 헤딩 · 속도 기준으로 (PID · 배분은 Simulink)'};
        elseif rlOn
            gd = {'RL 지령은 오지만 감시가 LOS 로 넘김 (G6 부표 충돌 예측) — 게이트 중앙 경로 LOS'};
        else
            gd = {'LOS — 게이트 중앙 경로 추종 (RL 꺼짐)'};
        end
        pc = '라이다 띠 스캔 101 레이 (cloud_band_scan) + 카메라 빨강 · 초록 부표 → RL 관측';
    case {2, 11}
        gd = {'위치 P 제어 (OuterLoop) — 목표점 (흰 +) 에 고정, 선수추진기로 옆걸음'};
        pc = 'GPS · IMU 위치 · 선수각';
        if md == 2, pc = [pc ' / 카메라 표식 판정 (placard_judge) 으로 베이 고르기']; end
    case 3
        gd = {'LOS → 도크 접근점, 표식 셋이 화면에 들도록 선수 맞춤'};
        pc = '카메라 표식 판정 (placard_judge) → 지정 색 + 모양 베이 확정 (DockSel)';
    case 4
        if rlUse
            gd = {sprintf('RL 정책 UGVDocking.onnx (rl_pilot.py) → 지령 u %.2f m/s · 선회율 %+.2f rad/s', v(c.rl_u), v(c.rl_w)), ...
                  '      → Simulink RlSeam 이 받아 헤딩 · 속도 기준으로 (PID · 배분은 Simulink)'};
        elseif G.sway && round(v(c.dock_phase)) == 6
            gd = {'옆걸음 마무리 6 — RL 이 베이 앞까지 몰고 넘김 → 선회점에 버티며 선수를 서향 (−90°) 으로'};
        elseif G.sway && round(v(c.dock_phase)) == 7
            gd = {sprintf('옆걸음 마무리 7 — 선수각 고정, 순수 옆걸음으로 베이 안으로 (v_cmd %+.2f · v %+.2f m/s · u %+.2f)', ...
                          v(c.v_cmd), v(c.v), v(c.u))};
        elseif G.sway && round(v(c.dock_phase)) == 3
            gd = {'옆걸음 마무리 3 — 베이 안 정지점에서 서향으로 버팀 (정지 판정)'};
        elseif rlOn
            gd = {'RL 이 넘김 → 위치제어로 베이 정지점에 재정렬 (베이 안에 다 들어감 · 감시)'};
        else
            gd = {'위치제어 — 접근점 → 베이 정지점 (RL 꺼짐)'};
        end
        pc = '카메라 표식 방위 · 고각 (placard_judge) + 라이다 띠 스캔 → RL 관측';
    case 5
        if G.sway
            gd = {'위치제어 — 서향 그대로 옆걸음으로 도크를 빠져나와 탐색 쪽으로 선수'};
        else
            gd = {'위치제어 — 후진으로 도크를 빠져나와 서쪽으로'};
        end
        pc = 'GPS · IMU';
    case {6, 10}
        gd = {'LOS — 경로점 따라 헤딩 추종'};
        pc = 'GPS · IMU';
        if md == 6, pc = [pc ' / 카메라 부표 색 (search_color) 미리 봄']; end
    case {7, 8, 9}
        if v(c.dir_src) > 0.5, src = '카메라로 확정한 색'; else, src = '아직 표 값 (카메라 확정 전)'; end
        if v(c.search_dir_cmd) >= 0, dn = '시계 (우현)'; else, dn = '반시계 (좌현)'; end
        gd = {sprintf('로이터 벡터장 — 반경 %g m 원을 %s 으로 돎', G.rd, dn), ['      방향 근거: ' src]};
        pc = '카메라 부표 색 · 방위 (search_color) → SearchDir (빨강·초록 시계, 노랑 반시계)';
    case 12
        if v(c.oa) > 0.5
            gd = {'VFH 회피기 (obs_avoid.py) — 막힌 방위를 피해 헤딩 · 속력 지령 → AvoidSeam'};
        else
            gd = {'LOS 지그재그 경로 (회피기 지령 없음 · 꺼짐)'};
        end
        pc = '라이다 띠 스캔 (롤 · 피치 수평 보정) + 격자 기억 + 구간 경계 가상벽';
    otherwise
        gd = {'위치 P 제어 — 제자리 유지'};
        pc = 'GPS · IMU';
end
eh = rad2deg(angle(exp(1i*(v(c.psi_ref) - v(c.psi)))));
ctl = sprintf('Simulink 헤딩 PD (오차 %+.1f°) · 속도 PI (오차 %+.2f m/s) · 옆걸음 PI → 추력배분 3 개', ...
              eh, v(c.u_cmd) - v(c.u));
%  진행
switch md
    case {2, 11}, pg = sprintf('위치유지 %.1f / %g s 연속', v(c.hold_t), G.holdT);
    case {7, 8, 9}, pg = sprintf('선회 %.2f / %.2f 바퀴', abs(v(c.turns)), G.req);
    case {3, 4, 5}, pg = sprintf('베이 확정 %d (목표 %s %s)', round(v(c.bay_sel)), G.dockC, G.dockS);
    otherwise, pg = '';
end
s = [{sprintf('지금 도는 로직  —  모드 %d %s', md, G.names{md})}, ...
     {['판단   Stateflow: ' M{md, 1}]}, ...
     {sprintf('          다음 → %s : %s', nx, M{md, 2})}, ...
     strcat({'유도   '}, gd(1)), gd(2:end), ...
     {['제어   ' ctl]}, ...
     {['인지   ' pc]}];
if ~isempty(pg), s{end + 1} = ['진행   ' pg]; end
end

function G = titles(G)
lab = {'D4 헤딩 \psi vs \psi_{ref}', 'D5 전진속도 u vs u_{cmd}', 'D6 횡속도 v vs v_{cmd} (옆걸음 도킹)', 'D7 위치 x·y vs 목표 (위치유지)'};
unit = {'°', ' m/s', ' m/s', ' m'};
fmt = {'%.2f', '%.3f', '%.3f', '%.2f'};
for k = 1:4
    if G.cnt(k) > 0
        r = sqrt(G.sq(k) / G.cnt(k));
        okk = r <= G.crit(k);
        s = sprintf(['%s — RMS ' fmt{k} '%s (기준 ≤ %g%s) %s'], lab{k}, r, unit{k}, G.crit(k), unit{k}, ternary(okk, '충족', '넘음'));
        set(G.hT(k), 'String', s, 'Color', ternary(okk, [0.1 0.45 0.15], [0.75 0.1 0.1]));
    else
        set(G.hT(k), 'String', sprintf('%s — RMS 표본 아직 없음', lab{k}), 'Color', [0.3 0.3 0.3]);
    end
end
end

function s = rmsLine(G)
nm = {'D4 헤딩', 'D5 전진', 'D6 횡 (도킹)', 'D7 위치'};  unit = {'°', ' m/s', ' m/s', ' m'};
p = cell(1, 4);
for k = 1:4
    p{k} = sprintf('%s %.3g%s (n %d)', nm{k}, sqrt(G.sq(k) / max(G.cnt(k), 1)), unit{k}, G.cnt(k));
end
s = strjoin(p, ' · ');
end

function S = result(G)
S = struct('n', 0);
if isempty(G) || ~G.on, return; end
S.n = G.n;  S.rms = sqrt(G.sq ./ max(G.cnt, 1));  S.cnt = G.cnt;
S.nDraw = G.nDraw;  S.draw_mean = G.drawSum / max(G.nDraw, 1);  S.draw_max = G.drawMax;
S.basemap = G.basemap;
end

% =====================================================================
function [lat, lon] = ll(G, x_n, y_n)
%  월드 원점 기준 북 · 동 [m] → 위도 · 경도 [deg] (강의 TP_gcs · haeyang_points 와 같은 식)
lat = G.lat0 + x_n*G.dLat;
lon = G.lon0 + y_n*G.dLon;
end

function [dLat, dLon] = deg_per_m(lat0)
a = 6378137.0;  f = 1/298.257223563;  e2 = f*(2 - f);
W = 1 - e2*sind(lat0)^2;
M = a*(1 - e2)/W^1.5;  N = a/sqrt(W);
dLat = rad2deg(1/M);  dLon = rad2deg(1/(N*cosd(lat0)));
end

function val = base_or(nm, def)
val = def;
try
    if evalin('base', sprintf('exist(''%s'',''var'')', nm)) == 1
        val = evalin('base', nm);
    end
catch
end
end

function pad_y(ax, D, step)
%  세로축은 넘칠 때만 바꾼다 (매번 바꾸면 눈금을 다시 잡느라 느림 — 강의 TP_gcs 실측)
lo = min(D(:));  hi = max(D(:));
if ~isfinite(lo) || ~isfinite(hi), return; end
yl = [step*floor((lo - 0.05*step)/step), step*ceil((hi + 0.05*step)/step)];
if yl(2) <= yl(1), yl(2) = yl(1) + step; end
if ~isequal(get(ax, 'YLim'), yl), set(ax, 'YLim', yl); end
end

function r = ternary(c, a, b)
if c, r = a; else, r = b; end
end
