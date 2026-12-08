function R = tp_rms(D, col, Ts)
% TP_RMS  실시간 플롯 D4~D7 의 RMS — 판정 (tp_eval) 과 GCS 화면 (tp_gcs) 이 같은 정의를 쓴다.
%
%   R = tp_rms(D, col, Ts)     D = tp_log 행렬, col = log_cols, Ts = 제어 주기 [s]
%   R.val = [D4 D5 D6 D7],  R.n = 표본 수,  R.ok = 기준 안,  R.crit = 기준
%
%   정의 (요구조건 4-D4~D7 — "명령 대비 실제", 정상상태 오차)
%     구간   mode 1 ~ 12 (Finish 13 제외)
%     D4 헤딩       ψref 가 3 s 동안 5° 안에서 머문 표본 (선회 시작 과도 제외) — e = wrap(ψref − ψ) [deg]   기준 ≤ 5°
%     D5 전진속도   u_cmd 가 3 s 동안 0.05 m/s 안에서 머문 표본                — e = u_cmd − u [m/s]       기준 ≤ 0.2
%     D6 횡속도     옆걸음 도킹 (mode 4 · dock_phase 7). 옆걸음 단계가 없으면 (전진 접안) mode 4 전체 — e = v_cmd − v [m/s]  기준 ≤ 0.15
%     D7 위치       위치유지 (mode 2 HoldWP1 · 11 HoldWP2) 에서 목표점 2 m 안에 처음 든 뒤 — e = |ref − 위치| [m]  기준 ≤ 1.0
%   tp_gcs 는 같은 식을 표본마다 이어서 센다 (주행 중 화면 숫자 = 끝난 뒤 이 숫자)
c  = @(n) D(:, strcmp(col, n));
md = round(c('mode'));
run = md >= 1 & md <= 12;
nw = round(3 / Ts);
pr = unwrap(c('psi_ref'));
s4 = run & steady(pr, deg2rad(5), nw);
e4 = rad2deg(angle(exp(1i * (c('psi_ref') - c('psi')))));
s5 = run & steady(c('u_cmd'), 0.05, nw);
e5 = c('u_cmd') - c('u');
s6 = md == 4;
if any(strcmp(col, 'dock_phase'))
    s7w = s6 & round(c('dock_phase')) == 7;      % 옆걸음 단계 (B3, 2026-12-07)
    if any(s7w), s6 = s7w; end
end
e6 = c('v_cmd') - c('v');
d  = hypot(c('x_ref') - c('x_n'), c('y_ref') - c('y_n'));
s7 = false(size(md));
for mm = [2 11]
    idx = find(md == mm);
    k = idx(find(d(idx) < 2.0, 1));
    if ~isempty(k)
        s7(k:idx(end)) = true;
    end
end
S = {s4, s5, s6, s7};  E = {e4, e5, e6, d};
R.crit = [5 0.2 0.15 1.0];
R.name = {'D4 헤딩 [deg]', 'D5 전진속도 [m/s]', 'D6 횡속도 (옆걸음 도킹) [m/s]', 'D7 위치 (위치유지) [m]'};
R.val = nan(1, 4);  R.n = zeros(1, 4);
for k = 1:4
    e = E{k}(S{k});
    R.n(k) = numel(e);
    if R.n(k) > 0
        R.val(k) = sqrt(mean(e.^2));
    end
end
R.ok = R.val <= R.crit;
end

function ok = steady(ref, tol, nw)
%  명령이 nw 표본 (3 s) 동안 tol 안에서 머문 표본 — i 번째 = ref(i−nw : i) 의 폭 < tol
ok = false(size(ref));
for i = nw + 1:numel(ref)
    seg = ref(i - nw:i);
    ok(i) = (max(seg) - min(seg)) < tol;
end
end
