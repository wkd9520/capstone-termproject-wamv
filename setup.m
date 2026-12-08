% SETUP  텀프로젝트 경로와 설정을 한 번에 올린다 (요구조건 8-1 제출물 2).
%
%   >> setup
%   >> open_system('TP_offline')   % 가제보 없이
%   >> open_system('TP_vrx')       % 가제보 연동 (먼저 저장소 맨 위에서 bash run_all.sh)
%
%   모델이 없으면 build_tp_lecture 가 만든다 (9주차 W09_1_vrx 를 복사해 상자를 끼움 — 강의 저장소 필요, tp_course).
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
%  오래 켜 둔 MATLAB 에 다른 모델이 만든 ROS 2 버스 정의 (SL_Bus_*) 가 남아 있으면 구독 블록이
%  "bus type whose number of fields does not match" 로 멈춘다 — 지우면 Run 때 다시 만든다 (2026-12-08)
clear -regexp ^SL_Bus_
tp_params;
if ~isfile(fullfile(root, 'simulink', 'TP_offline.slx')) || ~isfile(fullfile(root, 'simulink', 'TP_vrx.slx'))
    build_tp_lecture;
    cd(root);
end
