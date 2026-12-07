function p = tp_course(sub)
% TP_COURSE  강의 저장소의 1_2026-2학기_강의자료 폴더 (Windows 에서 보는 경로).
%   모델을 다시 지을 때 (build_tp_lecture) 와 개발 도구만 쓴다. 평소 실행 (setup → Run) 에는 필요 없다.
%
%   p = tp_course('10-주차별-강의자료')
%
%   찾는 차례  1) 환경변수 TP_COURSE_DIR (1_2026-2학기_강의자료 폴더를 직접 지정)
%             2) WSL 의 ~/Capstone-Design  →  \\wsl.localhost\<배포판>\home\<사용자>\Capstone-Design\...
%                (강의 설치 절차의 자리. 배포판은 TP_WSL_DISTRO, 기본 Ubuntu-22.04)
if nargin < 1
    sub = '';
end
p = getenv('TP_COURSE_DIR');
if isempty(p)
    d = getenv('TP_WSL_DISTRO');
    if isempty(d)
        d = 'Ubuntu-22.04';
    end
    [st, h] = tp_wsl('echo TPHOME=$HOME');
    tk = regexp(h, 'TPHOME=(\S+)', 'tokens', 'once');
    assert(st == 0 && ~isempty(tk), 'tp:course', 'WSL 홈을 못 읽었다 (%s): %s', d, h);
    p = ['\\wsl.localhost\' d strrep(tk{1}, '/', '\') '\Capstone-Design\1_2026-2학기_강의자료'];
end
p = fullfile(p, sub);
assert(isfolder(p), 'tp:course', ['강의 저장소 폴더가 없다: %s\n' ...
       '  WSL 에서 git clone https://github.com/wkyouncnu/Capstone-Design ~/Capstone-Design  ' ...
       '또는 setenv(''TP_COURSE_DIR'', ''...\\1_2026-2학기_강의자료'')'], p);
end
