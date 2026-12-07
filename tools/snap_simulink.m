% SNAP_SIMULINK  제출물 7 — Simulink 화면 캡처 (최상위 · 유도 · 제어 · 추력배분 · Stateflow 차트) 를 docs/simulink 에 다시 만든다.
%   >> run tools/snap_simulink.m        (가제보 없이 됨. 모델을 저장하지 않는다)
root = fileparts(fileparts(mfilename('fullpath')));
run(fullfile(root, 'setup.m'));
out = fullfile(root, 'docs', 'simulink');
if ~isfolder(out), mkdir(out); end
load_system('TP_vrx');
S = {'TP_vrx',                '01_최상위'
     'TP_vrx/Guidance',       '02_유도_Guidance'
     'TP_vrx/Mission',        '03_미션_Mission'
     'TP_vrx/OuterLoop',      '05_제어_위치_OuterLoop'
     'TP_vrx/InnerLoop',      '06_제어_헤딩속도_InnerLoop'
     'TP_vrx/InnerLoop/Alloc','07_추력배분_Alloc'
     'TP_vrx/RlSeam',         '08_RL이음새_RlSeam'
     'TP_vrx/AvoidSeam',      '09_회피이음새_AvoidSeam'
     'TP_vrx/GCS',            '10_GCS'};
for i = 1:size(S, 1)
    fn = fullfile(out, [S{i, 2} '.png']);
    print(['-s' S{i, 1}], '-dpng', '-r200', fn);
    fprintf('OK %s\n', fn);
end
fn = fullfile(out, '04_Stateflow_MissionFSM.png');
sfprint('TP_vrx/Mission/MissionFSM', 'png', fn, 1);              % 차트 안 (상태 · 전이)
fprintf('OK %s\n', fn);
%  추력배분은 MATLAB Function 블록 — 그림은 상자뿐이라 코드를 같이 남긴다
ef = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', 'TP_vrx/InnerLoop/Alloc');
fn = fullfile(out, '07_추력배분_Alloc_코드.m');
fid = fopen(fn, 'w', 'n', 'UTF-8');
fprintf(fid, '%% TP_vrx/InnerLoop/Alloc (MATLAB Function 블록) 코드 — tools/snap_simulink.m 이 뽑음\n%s\n', ef.Script);
fclose(fid);
fprintf('OK %s\n', fn);
close_system('TP_vrx', 0);
