function [st, out] = tp_wsl(cmd)
% TP_WSL  WSL 쪽 bash 로 명령을 돌린다 — 배포판 · 사용자 이름을 박지 않는다 (요구조건 4-E2).
%
%   [st, out] = tp_wsl('bash ~/tp_tools/teleport_start.sh start')
%
%   배포판   환경변수 TP_WSL_DISTRO (기본 Ubuntu-22.04 — 강의 설치와 같음)
%   ~ · $HOME 은 WSL 쪽 bash 가 푼다 (사용자 이름을 몰라도 된다)
%   주의     MATLAB system() 은 한글 · 공백이 든 인자를 깨뜨리므로 cmd 는 ASCII 로만 쓴다.
%            그래서 저장소 안 스크립트는 run_all.sh 가 ~/tp_tools 에 복사해 둔 사본을 부른다.
assert(~contains(cmd, '"'), 'tp_wsl: cmd 에 큰따옴표를 쓰지 않는다 (작은따옴표를 쓴다)');
[st, out] = system(sprintf('wsl.exe -d %s -e bash -lc "%s"', tp_distro(), cmd));
end

function d = tp_distro()
d = getenv('TP_WSL_DISTRO');
if isempty(d)
    d = 'Ubuntu-22.04';
end
end
