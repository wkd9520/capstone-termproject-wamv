% 게이트 한 판 (가제보 새로 띄운 뒤) — tools/gate_fresh.sh 가 부른다. 70 s, 설정 블록 기본값 위에 gate_ovr
%   새 MATLAB batch 의 ROS 발견이 늦어 tp:notopic 이 나면 20 s 뒤 한 번 더
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
if ~exist('gate_ovr', 'var'), gate_ovr = struct(); end
if ~exist('gate_tag', 'var'), gate_tag = 'gate'; end
ovr = gate_ovr;  ovr.rl_mode = 2;  ovr.vrx_teleport = 0;
for tr = 1:2
    try
        S = tp_run('vrx', 70, ovr, gate_tag);
        break
    catch e
        fprintf('실행 실패 (%d 번째): %s\n', tr, e.message);
        if tr == 2, rethrow(e); end
        pause(20);
    end
end
Z = load([S.files '.mat']);  D = Z.D;  col = Z.col;  G = @(c) D(:, strcmp(col, c));
md = G('mode');  t = G('t');  v = G('v');  u = G('u');  rl = G('rl_ok');  gr = G('rl_guard');
j = md == 1 & t > 3 & abs(v) < 5 & u > 0.3;
fprintf('\n===== 결과 %s  게이트 %d/6 %s  RL %.0f %%  감시 작동 %d 번  |v| %.3f  k %.3f\n', gate_tag, sum(S.gate_ok), ...
        mat2str(round(S.gate_off, 2)), 100 * mean(rl(md == 1)), sum(diff([0; gr(md == 1)]) > 0.5), mean(abs(v(j))), S.k_sync);
%  G4 ~ G6 부표별 선체 여유 (반지름 0.75 가정) · G4→G5 최대 왼쪽 선수각 · 감시 중 최대 선회율
x = G('x_n');  y = G('y_n');  p = G('psi');  r = G('r');  gc = P_gate_c();  c = cos(p);  s = sin(p);  nm = 'RG';
txt = '';
for k = 4:6
    for q = [1 -1]
        be = gc(k,2) + 4.5*q;  bx = c.*(gc(k,1) - x) + s.*(be - y);  by = -s.*(gc(k,1) - x) + c.*(be - y);
        d = hypot(max(abs(bx) - 2.45, 0), max(abs(by) - 1.23, 0)) - 0.75;
        txt = [txt sprintf('G%d%s %.2f  ', k, nm((q < 0) + 1), min(d(md == 1)))]; %#ok<AGROW>
    end
end
jl = md == 1 & x > -9.5 & x < -4;
gg = md == 1 & gr > 0.5;
fprintf('  여유 %s\n  G4→G5 최소 선수각 %.0f°  감시 중 최대 선회율 %.0f °/s\n', txt, rad2deg(min(p(jl))), rad2deg(max([0; abs(r(gg))])));

function gc = P_gate_c()
gc = evalin('base', 'gate_c');
end
