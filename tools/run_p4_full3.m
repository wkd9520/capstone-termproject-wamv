% P4 — 게이트 RL · 도킹 RL (충돌 감시 → 위치제어), 동쪽 빨강 삼각형, 탈출까지 보려고 220 s
rl_use_run = [1 1];  dock_run = {3, '빨강', '삼각형'};  T_run = 220;
run(fullfile(fileparts(mfilename('fullpath')), 'run_p4_vrx.m'));
