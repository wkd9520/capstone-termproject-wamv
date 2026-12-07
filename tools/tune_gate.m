% 게이트 구간 튜닝 — 오프라인 60 s 만 돌려 (진폭, u_ref, Δ, 헤딩 게인) 조합별 부표 여유를 비교
%   헤딩 게인은 W04_pole_place 식: Kp = wn^2 Iz,  Kd = 2 zeta sqrt(Kp Iz) - Nr  (Iz 653, Nr 800)
root = fileparts(fileparts(mfilename('fullpath')));
cd(root);
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
Iz = 653;  Nr = 800;
pp = @(wn, z) [wn^2*Iz, 2*z*sqrt(wn^2*Iz*Iz) - Nr];
g0 = [400 200];  g1 = pp(1.0, 0.9);  g2 = pp(1.2, 0.9);  g3 = pp(1.5, 0.9);
g4 = pp(2.0, 0.9);
%         amp  u_ref  Δ   Kp     Kd
combos = [0.6  1.0   3   g3
          0.7  1.0   3   g3
          0.8  1.0   3   g3
          0.7  0.8   3   g3
          0.7  0.8   4   g3
          0.7  1.0   3   g4
          0.6  0.8   3   g4
          0.8  0.8   3   g4];
load_system(fullfile(root, 'simulink', 'TP_offline.slx'));
R = nan(size(combos, 1), 4);
for ii = 1:size(combos, 1)
    assignin('base', 'gate_amp_ovr', combos(ii, 1));
    evalin('base', 'tp_params');
    ut = evalin('base', 'uref_tab');  dt = evalin('base', 'delta_tab');
    ut(1) = combos(ii, 2);  dt(1) = combos(ii, 3);
    assignin('base', 'uref_tab', ut);  assignin('base', 'delta_tab', dt);
    assignin('base', 'Kp_psi', combos(ii, 4));  assignin('base', 'Kd_psi', combos(ii, 5));
    setappdata(0, 'TP_skip_setup', true);
    in = Simulink.SimulationInput('TP_offline');
    in = in.setModelParameter('StopTime', '60', 'EnablePacing', 'off');
    out = sim(in);
    evalc('S = tp_eval(out, ''tune'');');
    R(ii, :) = [max(abs(S.gate_off)), S.clear.g1, S.gate_n, S.mode_t(2)];
end
evalin('base', 'clear gate_amp_ovr');
setappdata(0, 'TP_skip_setup', false);
fprintf('\n  진폭  u_ref   Δ     Kp     Kd    최대이탈[m]  부표여유[m]  통과  게이트구간[s]\n');
for ii = 1:size(combos, 1)
    fprintf('  %4.1f  %4.1f  %4.1f  %5.0f  %5.0f   %8.2f    %8.2f      %d     %6.1f\n', combos(ii,:), R(ii,:));
end
