% 연결부 조정 — 게이트 구간만 순수 RL (rl_mode 2), 느린 u_max 에서 게이트가 길어지므로 100 s
rl_mode_run = 2;  T_run = 100;
run(fullfile(fileparts(mfilename('fullpath')), 'run_p3_vrx.m'));
