function S = tp_eval(out, label, outdir)
% TP_EVAL  한 주행의 로그(tp_log)를 요구조건 기준으로 판정하고 그림·CSV 를 남긴다.
%
%   S = tp_eval(out)                    % 판정 표만
%   S = tp_eval(out, 'offline', 'results')   % results/ 에 PNG · CSV 저장
%
%   판정은 컨트롤러 안의 판정 블록과 **따로** 로그에서 다시 계산한다 (검산).
%     게이트   게이트 북 좌표를 넘는 순간의 동쪽 위치가 두 부표 사이인가, 순서대로인가
%     위치유지 부표 5 m 안 · 대지속력 0.1 m/s 이하가 연속 5 s
%     도킹     도킹 완료 시각에 선체 사각형이 지정 베이 안에 있는가
%     탐색     색마다 부표 둘레를 규정 방향으로 1 바퀴 이상 돌았는가
%     회피     장애물 구간 안에서 가상경계선(북 −46~−8)을 넘지 않았는가
%   접촉(장애물과의 실제 여유)은 가제보 /vrx/contacts 와 TP_haeyang/passable.py --track 으로 본다.
if nargin < 2 || isempty(label),  label  = 'run';  end
if nargin < 3,                    outdir = '';     end
P   = @(v) evalin('base', v);
col = P('log_cols');
D   = out.tp_log;
c   = @(n) D(:, strcmp(col, n));
t = c('t');  md = round(c('mode'));  x = c('x_n');  y = c('y_n');  psi = c('psi');
u = c('u');  v = c('v');  spd = hypot(u, v);
names = P('mode_name');
S = struct('label', label, 'T', t(end));

fprintf('\n===== tp_eval — %s (%.1f s, %d 점) =====\n', label, t(end), numel(t));

%% 1. 모드 전이
ch = [1; find(diff(md) ~= 0) + 1];
fprintf('\n[모드 전이]\n');
S.mode_t = nan(1, numel(names));
for k = 1:numel(ch)
    i = ch(k);
    if k < numel(ch), dur = t(ch(k+1)) - t(i); else, dur = t(end) - t(i); end
    fprintf('  %6.1f s  %-13s (%5.1f s)\n', t(i), names{md(i)}, dur);
    if isnan(S.mode_t(md(i))), S.mode_t(md(i)) = t(i); end
end
S.finished = ~isnan(S.mode_t(end));

%% 2. 게이트
G = P('gate_c');
fprintf('\n[게이트 6쌍]  (빨강 동 +4.5 · 초록 동 −4.5, 선체 반폭 1.23 m)\n');
S.gate_ok = false(1, 6);  S.gate_off = nan(1, 6);  tg = nan(1, 6);
for k = 1:6
    i = find(x(1:end-1) < G(k,1) & x(2:end) >= G(k,1), 1);
    if isempty(i), fprintf('  G%d  통과 안 함\n', k); continue; end
    a = (G(k,1) - x(i)) / (x(i+1) - x(i));
    ye = y(i) + a*(y(i+1) - y(i));
    tg(k) = t(i) + a*(t(i+1) - t(i));
    S.gate_off(k) = ye - G(k,2);
    S.gate_ok(k)  = abs(S.gate_off(k)) <= 4.5 - 1.23;
    fprintf('  G%d  t = %6.1f s   중심에서 %+5.2f m   %s\n', k, tg(k), S.gate_off(k), ok(S.gate_ok(k)));
end
inorder = all(diff(tg(~isnan(tg))) > 0);
S.gate_n = sum(S.gate_ok) * inorder;
fprintf('  → 순서대로 통과 %d / 6\n', S.gate_n);

%% 2-1. 선체 표면 ↔ 부표 표면 최소 여유 (선체 4.9 × 2.46 m 사각형, 부표 반지름 0.75 m 가정)
%     오프라인 운동모델에는 부표가 없다 — 이 값이 0 아래면 가제보에서는 부딪힌다
Bu0 = P('hold_buoys');  C0 = P('search_c');
groups = {'게이트', [G(:,1) G(:,2)+4.5; G(:,1) G(:,2)-4.5];
          'WP 부표', Bu0;
          '탐색 부표', C0;
          '장애물 진입·종료 게이트', [-10 -30; -20 -30; -34 -70; -44 -70]};
fprintf('\n[선체 ↔ 부표 최소 여유]  (부표 반지름 0.75 m 가정)\n');
S.clear = struct();
for g = 1:size(groups, 1)
    Bk = groups{g, 2};
    best = inf;  bt = NaN;
    for b = 1:size(Bk, 1)
        dN = Bk(b,1) - x;  dE = Bk(b,2) - y;
        fx =  cos(psi).*dN + sin(psi).*dE;
        fy = -sin(psi).*dN + cos(psi).*dE;
        dd = hypot(max(abs(fx) - 2.45, 0), max(abs(fy) - 1.23, 0)) - 0.75;
        [mn, i] = min(dd);
        if mn < best, best = mn; bt = t(i); end
    end
    S.clear.(sprintf('g%d', g)) = best;
    fprintf('  %-22s %+6.2f m  (t = %.1f s)%s\n', groups{g,1}, best, bt, warnIf(best < 0.5));
end

%% 3. 위치유지
Bu = P('hold_buoys');  Rh = P('hold_R');  Vh = P('hold_V');  Th = P('hold_T');
fprintf('\n[위치유지]  (부표 %g m 안 · %.1f m/s 이하 · %g s 연속)\n', Rh, Vh, Th);
S.hold_t = nan(1, 2);
for k = 1:2
    in = hypot(x - Bu(k,1), y - Bu(k,2)) <= Rh & spd <= Vh;
    run = 0;
    for i = 2:numel(t)
        if in(i), run = run + (t(i) - t(i-1)); else, run = 0; end
        if run >= Th, S.hold_t(k) = t(i); break; end
    end
    dmin = min(hypot(x - Bu(k,1), y - Bu(k,2)));
    if isnan(S.hold_t(k))
        fprintf('  WP%d  실패 (부표 최근접 %.2f m)\n', k, dmin);
    else
        fprintf('  WP%d  성공 t = %.1f s (부표 최근접 %.2f m)\n', k, S.hold_t(k), dmin);
    end
end

%% 4. 도킹
be = P('bay_east');  yb = be(P('dock_bay'));   % 지정 베이 (규정의 정답) — 배가 고른 베이가 아님
i5 = find(md == 5, 1);
fprintf('\n[도킹]  지정 베이 동 %+.1f m (북 22.5 ~ 29.5, 폭 8 m)\n', yb);
S.dock_in = false;  S.dock_margin = NaN;
if isempty(i5)
    fprintf('  도킹 완료에 이르지 못함\n');
else
    i = i5 - 1;
    [hx, hy] = hull(x(i), y(i), psi(i));
    mrg = min([hx - 22.5, 29.5 - hx, hy - (yb - 4), (yb + 4) - hy]);
    S.dock_in = mrg > 0;  S.dock_margin = mrg;
    fprintf('  t = %.1f s  선체 중심 (%.2f, %.2f), 선수각 %.1f°, 속력 %.2f m/s — 베이 안 %s (최소 여유 %.2f m)\n', ...
            t(i), x(i), y(i), rad2deg(psi(i)), spd(i), ok(S.dock_in), mrg);
    i4 = find(md == 4);
    S.dock_time = t(i5) - t(i4(1));
end

%% 4-1. 순수 옆걸음 (B3) — 옆걸음 단계 (mode 4 · dock_phase 7) 에서
%      자세오차 ≤ 5° (2점) · 최대 |u| ≤ 0.25 m/s (2점) · |v| > 0.3 m/s 가 2 s 이상 연속 (2점)
S.b3 = [NaN NaN NaN];  S.b3_pts = 0;
if any(strcmp(col, 'dock_phase'))
    jw = md == 4 & round(c('dock_phase')) == 7;
    fprintf('\n[순수 옆걸음 B3]  (옆걸음 단계 %.1f s)\n', sum(jw) * median(diff(t)));
    if any(jw)
        epsi = max(abs(rad2deg(angle(exp(1i*(c('psi_ref') - psi))))) .* jw);
        umax = max(abs(u) .* jw);
        fast = jw & abs(v) > 0.3;
        run_ = 0;  best = 0;  dt = median(diff(t));
        for i = 1:numel(fast)
            if fast(i), run_ = run_ + dt; else, run_ = 0; end
            best = max(best, run_);
        end
        S.b3 = [epsi umax best];
        p3 = [epsi <= 5, umax <= 0.25, best >= 2];
        S.b3_pts = 2 * sum(p3);
        fprintf('  자세오차 최대 %.2f° %s · 최대 |u| %.3f m/s %s · |v|>0.3 연속 %.1f s %s → %d / 6 점\n', ...
                epsi, ok(p3(1)), umax, ok(p3(2)), best, ok(p3(3)), S.b3_pts);
    else
        fprintf('  옆걸음 단계 없음 (전진 접안) → 0 / 6 점\n');
    end
end

%% 5. 탐색
C = P('search_c');  dir = [1 1 -1];  cn = {'빨강', '초록', '노랑'};   % 규정 5.2(6) — 표 값이 아니라 규정과 비교
fprintf('\n[탐색 선회]  (반경 %g m, 빨강·초록 시계 · 노랑 반시계)\n', P('search_rd'));
S.search_turns = zeros(1, 3);  S.search_ok = false(1, 3);
for k = 1:3
    j = find(md == 6 + k);
    if isempty(j), fprintf('  %s  모드에 들어가지 않음\n', cn{k}); continue; end
    th = unwrap(atan2(y(j) - C(k,2), x(j) - C(k,1)));
    turns = (th(end) - th(1)) / (2*pi);          % 양수 = 시계 (북→동 증가)
    r = hypot(x(j) - C(k,1), y(j) - C(k,2));
    S.search_turns(k) = turns;
    S.search_ok(k) = turns * dir(k) >= 1.0;
    fprintf('  %s  %+5.2f 바퀴  반경 %.1f ~ %.1f m  %s\n', cn{k}, turns, min(r), max(r), ok(S.search_ok(k)));
end

%% 5-1. 카메라 색 판정 (P2) — 목표 부표마다 카메라가 색을 확정했는가, 그 색이 맞는가
if any(strcmp(col, 'seen_c'))
    seen = round(c('seen_c'));  src = c('dir_src');  dcmd = c('search_dir_cmd');
    tgt = zeros(size(md));  tgt(md == 6 | md == 7) = 1;  tgt(md == 8) = 2;  tgt(md == 9) = 3;
    fprintf('\n[카메라 색 판정]  (방위 일치 관측으로 색 확정 → 선회 방향)\n');
    S.cam_ok = false(1, 3);  S.cam_first = nan(1, 3);
    for k = 1:3
        j = find(tgt == k);
        if isempty(j), continue; end
        hit = j(seen(j) > 0);
        if isempty(hit)
            fprintf('  %s  확정 못 함 — 표 값으로 돎\n', cn{k});
            continue
        end
        vals = seen(hit);
        S.cam_first(k) = t(hit(1));
        S.cam_ok(k) = all(vals == k);
        jl = j(md(j) == 6 + k);
        camfrac = 100 * mean(src(jl) > 0.5);
        fprintf('  %s  첫 확정 t = %.1f s, 관측 %d 회, 색 %s, 선회 방향 %+d (선회 구간의 %.0f %% 를 카메라 방향으로)\n', ...
                cn{k}, S.cam_first(k), numel(hit), ok(S.cam_ok(k)), round(median(dcmd(jl))), camfrac);
    end
end

%% 5-2. RL 게이트 (P3) — 게이트 모드에서 RL 지령이 얼마나 살아 있었고 실제로 쓰였나
if any(strcmp(col, 'rl_ok'))
    j = find(md == 1);
    ra = c('rl_active');  rk = c('rl_ok');
    S.rl_active = 100 * mean(ra(j) > 0.5);
    S.rl_used   = 100 * mean(rk(j) > 0.5);
    fprintf('\n[RL 게이트]  rl_mode = %g — 게이트 구간에서 RL active %.0f %%, 실제 사용 %.0f %%\n', ...
            P('rl_mode'), S.rl_active, S.rl_used);
    if ~isempty(j)
        w = c('rl_w');  ru = c('rl_u');  rr = c('r');
        fprintf('  RL 지령 선회율 평균 |%.3f| rad/s (실제 |%.3f|), 속도 지령 평균 %.2f m/s\n', ...
                mean(abs(w(j))), mean(abs(rr(j))), mean(ru(j)));
        if any(strcmp(col, 'rl_guard'))
            gd = c('rl_guard') > 0.5;  cl = c('dock_clr');  gj = gd(j);
            kon = find(diff([0; gj]) > 0);  koff = find(diff([gj; 0]) < 0);
            S.gate_guard_n = numel(kon);
            fprintf('  게이트 감시 → LOS 넘김 %d 번', S.gate_guard_n);
            for q = 1:numel(kon)
                fprintf('  [t %.1f ~ %.1f s, 북 %.1f, 여유 %.2f m]', t(j(kon(q))), t(j(koff(q))), x(j(kon(q))), cl(j(kon(q))));
            end
            jr = j(rk(j) > 0.5);
            if ~isempty(jr), fprintf('\n  RL 이 몬 동안 부표 최소 여유 (예측 포함) %.2f m\n', min(cl(jr))); else, fprintf('\n'); end
        end
    end
end

%% 5-3. 도킹 베이 선택 · RL 도킹 (P4)
if any(strcmp(col, 'bay_sel'))
    bs = round(c('bay_sel'));  bsrc = c('bay_src');  pm = c('pl_match');  rk = c('rl_ok');
    j3 = find(md == 3 | md == 4);
    jf = find(bsrc > 0.5, 1);
    S.bay_sel = bs(end);  S.bay_ok = S.bay_sel == P('dock_bay');
    fprintf('\n[도킹 베이 선택]  지정 표식 %s %s (베이 %d)\n', P('dock_color'), P('dock_shape'), P('dock_bay'));
    if isempty(jf)
        fprintf('  카메라로 확정 못 함 — 표 값 베이 %d 로 감\n', S.bay_sel);
    else
        fprintf('  t = %.1f s (모드 %d) 에 베이 %d 확정 %s, 표식 일치 관측 %d 회 (ToDock·Dock 중)\n', ...
                t(jf), md(jf), S.bay_sel, ok(S.bay_ok), sum(pm(j3) > 0.5));
    end
    j4 = find(md == 4);
    if ~isempty(j4)
        S.rl_dock_used = 100 * mean(rk(j4) > 0.5);
        r4 = rk(j4) > 0.5;
        k0 = find(r4, 1);
        fprintf('  Dock 모드 %.1f s 중 RL 이 %.0f %% 를 몲', t(j4(end)) - t(j4(1)), S.rl_dock_used);
        if ~isempty(k0)
            k1 = find(~r4 & (1:numel(j4))' > k0, 1);
            fprintf(' (t = %.1f s 부터', t(j4(k0)));
            if ~isempty(k1)
                fprintf(', t = %.1f s 에 위치제어가 이어받음)\n', t(j4(k1)));
            else
                fprintf(', 끝까지 RL)\n');
            end
        else
            fprintf('\n');
        end
        if any(strcmp(col, 'rl_guard'))
            gd = c('rl_guard');  cl = c('dock_clr');
            kg = find(gd(j4) > 0.5, 1);
            S.rl_guard = ~isempty(kg);
            if S.rl_guard
                fprintf('  충돌 감시 작동  t = %.1f s, 그때 (예측 포함) 최소 여유 %.2f m\n', t(j4(kg)), cl(j4(kg)));
            else
                fprintf('  충돌 감시 작동 안 함\n');
            end
            jr = j4(r4);
            if ~isempty(jr)
                fprintf('  RL 이 몬 동안 최소 여유 (예측 포함) %.2f m\n', min(cl(jr)));
            end
        end
    end
end

%% 6. 장애물 구간 — 가상경계선
j = find(md == 12 & y < -30 & y > -70);
S.boundary_ok = true;
if ~isempty(j)
    viol = x(j) < -46 | x(j) > -8;
    S.boundary_ok = ~any(viol);
    fprintf('\n[장애물 구간]  구간 안 %.1f s, 북 %.1f ~ %.1f m (경계 −46 ~ −8) — %s\n', ...
            t(j(end)) - t(j(1)), min(x(j)), max(x(j)), ok(S.boundary_ok));
end
%  장애물 (월드 파일 그대로 — 막대 22 × 0.9 m 넷 · 돔 · 기둥 · 진입/종료 부표) 과 선체 사각형의 최소 여유 (2026-12-01 P6)
S.obs_clear = NaN;
if ~isempty(j)
    [S.obs_clear, ti, nm] = obsClear(t(j), x(j), y(j), psi(j));
    fprintf('  장애물 최소 여유 %+.2f m (%s, t = %.1f s)%s\n', S.obs_clear, nm, ti, warnIf(S.obs_clear < 0.5));
end
S.oa_used = NaN;
ja = md == 12;
if any(strcmp(col, 'oa')) && any(ja)     % 2026-12-01 P6 — AvoidSeam 이 회피기 지령을 쓴 비율
    oa = c('oa');
    S.oa_used = 100 * mean(oa(ja) > 0.5);
    fprintf('  Avoid %.1f s 중 회피기가 몬 비율 %.0f %%\n', sum(ja) * median(diff(t)), S.oa_used);
end
k = find(y < -70, 1);
if ~isempty(k)
    S.t_exit = t(k);
    fprintf('  종료 게이트(동 −70) 통과 t = %.1f s\n', t(k));
else
    S.t_exit = NaN;
end

%% 6-2. 실시간 플롯 RMS (D4~D7) — GCS 화면과 같은 정의 (tp_rms)
if all(ismember({'psi_ref','u_cmd','v_cmd','x_ref','y_ref'}, col))
    R = tp_rms(D, col, median(diff(t)));
    S.rms = R.val;  S.rms_n = R.n;
    fprintf('\n[실시간 플롯 RMS]  (정의: tp_rms — GCS 화면 제목과 같은 값)\n');
    for q = 1:4
        fprintf('  %-22s %7.3f  (기준 ≤ %g, 표본 %d)  %s\n', R.name{q}, R.val(q), R.crit(q), R.n(q), ok(R.ok(q)));
    end
end

%% 7. 동기 점검 (W09 syncCheck) — 위치(가제보 GPS)로 잰 길이 ÷ 속도(오도메트리) 적분
%     1 이면 모델과 가제보가 같은 박자. 1.08 을 넘으면 모델이 뒤처진 것 — 그 주행 숫자는 쓰지 않는다
s_path = sum(hypot(diff(x), diff(y)));
s_int  = trapz(t, spd);
S.k_sync = s_path / max(s_int, eps);
fprintf('\n[동기 점검]  이동 거리 %.1f m / 속도 적분 %.1f m → k = %.3f  (0.9 ~ 1.08 정상)\n', ...
        s_path, s_int, S.k_sync);

%% 8. 저장
if ~isempty(outdir)
    if ~isfolder(outdir), mkdir(outdir); end
    stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    base  = fullfile(outdir, sprintf('%s_%s', label, stamp));
    fid = fopen([base '.csv'], 'w');
    fprintf(fid, 't,x_n,y_n,psi\n');
    fprintf(fid, '%.2f,%.3f,%.3f,%.4f\n', [t x y psi].');
    fclose(fid);
    S.fig = drawRun(t, x, y, psi, md, D, col, label);
    exportgraphics(S.fig, [base '.png'], 'Resolution', 110);
    save([base '.mat'], 'D', 'col', 'S');
    S.files = base;
    fprintf('\n  저장: %s.{csv,png,mat}\n', base);
end
end

% =====================================================================
function s = ok(b)
if b, s = '성공'; else, s = '실패'; end
end


function s = warnIf(b)
if b, s = '   ← 0.5 m 미만'; else, s = ''; end
end

function [hx, hy] = hull(x, y, psi)
a = [2.45 2.45 -2.45 -2.45];  b = [1.23 -1.23 -1.23 1.23];
hx = x + a*cos(psi) - b*sin(psi);
hy = y + a*sin(psi) + b*cos(psi);
end

function f = drawRun(t, x, y, psi, md, D, col, label)
P = @(v) evalin('base', v);
f = figure('Visible', 'off', 'Color', 'w', 'Position', [50 50 1500 820]);
set(f, 'DefaultAxesFontName', 'Malgun Gothic', 'DefaultTextFontName', 'Malgun Gothic', ...
       'DefaultLegendFontName', 'Malgun Gothic');
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact');
title(tl, sprintf('텀프로젝트 %s — %.0f s', label, t(end)), 'FontWeight', 'bold', ...
      'Interpreter', 'none', 'FontName', 'Malgun Gothic');

ax = nexttile(tl, 1, [3 1]);  hold(ax, 'on');  axis(ax, 'equal');  grid(ax, 'on');
G = P('gate_c');
plot(ax, G(:,2) + 4.5, G(:,1), 'ro', 'MarkerFaceColor', 'r');
plot(ax, G(:,2) - 4.5, G(:,1), 'go', 'MarkerFaceColor', 'g');
Bu = P('hold_buoys');  th = linspace(0, 2*pi, 90);
for k = 1:2, plot(ax, Bu(k,2) + 5*sin(th), Bu(k,1) + 5*cos(th), ':', 'Color', [1 .5 0]); end
C = P('search_c');  cc = [1 0 0; 0 .6 0; .9 .8 0];
for k = 1:3
    plot(ax, C(k,2), C(k,1), 'o', 'Color', cc(k,:), 'MarkerFaceColor', cc(k,:));
    plot(ax, C(k,2) + P('search_rd')*sin(th), C(k,1) + P('search_rd')*cos(th), '--', 'Color', cc(k,:));
end
for yb = P('bay_east')
    plot(ax, [yb-4 yb-4 yb+4 yb+4], [22.5 29.5 29.5 22.5], 'b-', 'LineWidth', 1.2);
end
plot(ax, [-30 -70 -70 -30 -30], [-8 -8 -46 -46 -8], 'm-');
Pob = obsGeom();  plot(ax, Pob(:,2), Pob(:,1), '.', 'Color', [0.45 0.3 0.1], 'MarkerSize', 3);   % 장애물 (P6)
W = P('wp_xy');  plot(ax, W(:,2), W(:,1), 'k.', 'MarkerSize', 6);
cm = lines(13);
for m = unique(md).'
    j = md == m;
    plot(ax, y(j), x(j), '.', 'Color', cm(m,:), 'MarkerSize', 4);
end
xlabel(ax, '동 y [m]');  ylabel(ax, '북 x [m]');  title(ax, '항적 (색 = 모드)');

c = @(n) D(:, strcmp(col, n));
ax2 = nexttile(tl, 2);  plot(ax2, t, rad2deg(c('psi_ref')), t, rad2deg(psi));
ylabel(ax2, '헤딩 [deg]');  legend(ax2, '\psi_{ref}', '\psi');  grid(ax2, 'on');
ax3 = nexttile(tl, 4);  plot(ax3, t, c('u_cmd'), t, c('u'), t, c('v_cmd'), t, c('v'));
ylabel(ax3, '속도 [m/s]');  legend(ax3, 'u_{cmd}', 'u', 'v_{cmd}', 'v');  grid(ax3, 'on');
ax4 = nexttile(tl, 6);  stairs(ax4, t, md, 'k');  ylim(ax4, [0 14]);  yticks(ax4, 1:13);
ylabel(ax4, 'mode');  xlabel(ax4, '시간 [s]');  grid(ax4, 'on');
end

function [P, lab] = obsGeom()
%  장애물 겉면 점 (북, 동) — 월드 파일 (haeyangnuri) 값, tools/avoid_sim.py 와 같은 표. lab = 점마다 이름
bar = [-34 -33.5 1.59174; -44 -20.5 1.54636; -54 -33.5 1.59872; -64 -20.5 1.54985];   % (동, 북, ENU yaw) 22 × 0.9 m
cir = [-34 -11 .9; -44 -43 .9; -54 -11 .9; -64 -43 .9; -31.8 -26 .9; -31.8 -40 .9; -49 -44.8 .9; -59 -10.2 .9; ...
       -67.5 -14 .9; -39 -8.6 .7; -59 -45.4 .7; -67 -8.6 .7; -30 -10 .75; -30 -20 .75; -70 -34 .75; -70 -44 .75];
cname = [repmat({'돔'}, 1, 9), repmat({'기둥'}, 1, 3), repmat({'진입·종료 부표'}, 1, 4)];
P = zeros(0, 2);  lab = {};
for b = 1:size(bar, 1)
    a = (-11:0.2:11).';  w = [-0.45; 0.45];
    loc = [a, -0.45*ones(size(a)); a, 0.45*ones(size(a)); 11*ones(2,1), w; -11*ones(2,1), w];
    c = cos(bar(b,3));  s = sin(bar(b,3));
    E = bar(b,1) + c*loc(:,1) - s*loc(:,2);  N = bar(b,2) + s*loc(:,1) + c*loc(:,2);
    P = [P; N E]; %#ok<AGROW>
    lab = [lab; repmat({sprintf('막대 %d', b)}, numel(N), 1)]; %#ok<AGROW>
end
for k = 1:size(cir, 1)
    th = (0:10:350).' * pi/180;
    P = [P; cir(k,2) + cir(k,3)*sin(th), cir(k,1) + cir(k,3)*cos(th)]; %#ok<AGROW>
    lab = [lab; repmat(cname(k), numel(th), 1)]; %#ok<AGROW>
end
end

function [best, tb, nm] = obsClear(t, x, y, psi)
%  선체 사각형 (반길이 2.45 · 반폭 1.23) 과 장애물 겉면 점의 최소 거리 [m]
[P, lab] = obsGeom();
best = inf;  tb = NaN;  nm = '';
for i = 1:numel(t)
    dN = P(:,1) - x(i);  dE = P(:,2) - y(i);
    fx =  cos(psi(i))*dN + sin(psi(i))*dE;
    fy = -sin(psi(i))*dN + cos(psi(i))*dE;
    [d, k] = min(hypot(max(abs(fx) - 2.45, 0), max(abs(fy) - 1.23, 0)));
    if d < best, best = d;  tb = t(i);  nm = lab{k}; end
end
end
