% P4 — 게이트는 LOS, 도킹만 RL (서쪽 파랑 네모) — 도킹 충돌 감시만 따로 확인
rl_use_run = [0 1];  dock_run = {1, '파랑', '네모'};  T_run = 200;
run(fullfile(fileparts(mfilename('fullpath')), 'run_p4_vrx.m'));
