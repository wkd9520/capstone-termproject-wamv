% P4 — 게이트는 LOS, 도킹만 RL (가운데 초록 원형) — 도킹 충돌 감시만 따로 확인
rl_use_run = [0 1];  dock_run = {2, '초록', '원형'};  T_run = 200;
run(fullfile(fileparts(mfilename('fullpath')), 'run_p4_vrx.m'));
