% SETUP  텀프로젝트 경로와 설정을 한 번에 올린다 (요구조건 8-1 제출물 2).
%
%   >> setup
%   >> open_system('TP_offline')   % 가제보 없이
%   >> open_system('TP_vrx')       % 가제보 연동 (먼저 저장소 맨 위에서 bash run_all.sh)
%
%   모델이 없으면 build_tp_lecture 가 만든다 (9주차 W09_1_vrx 를 복사해 상자를 끼움 — 강의 저장소 필요, tp_course).
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'simulink'), fullfile(root, 'simulink', 'base'));
tp_params;
if ~isfile(fullfile(root, 'simulink', 'TP_offline.slx')) || ~isfile(fullfile(root, 'simulink', 'TP_vrx.slx'))
    build_tp_lecture;
    cd(root);
end
