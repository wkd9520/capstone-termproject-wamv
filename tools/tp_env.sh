# tp_env.sh — 실행 스크립트가 함께 쓰는 환경 (run_all.sh · stop.sh · tools/*.sh 가 source 한다)
#
#   어디서 돌리든 같은 값을 쓰게 한다 — 절대경로를 박지 않는다 (요구조건 4-E2)
#     Git Bash (Windows)   → ROS 2 · 가제보 명령을 wsl.exe 로 WSL 에 넘긴다
#     WSL 터미널 · 리눅스   → 그 자리에서 바로 돌린다
#
#   바꿀 수 있는 값 (환경변수)
#     TP_WSL_DISTRO  WSL 배포판 이름            기본 Ubuntu-22.04   (Git Bash 에서만 씀)
#     CAPSTONE_DIR   강의 저장소 (WSL 쪽 경로)   기본 $HOME/Capstone-Design
#
#   내보내는 이름
#     TP_ROOT  이 저장소 (지금 셸 기준)       W    이 저장소 (WSL 기준 경로)
#     VRX      강의 60-텀프로젝트 폴더 (WSL)  TP_DOMAIN · TP_PARTITION   ROS_DOMAIN_ID · GZ_PARTITION
#     tp_sh "명령"   WSL(리눅스) 쪽 bash -lc 로 명령을 돌린다

TP_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
TP_DISTRO=${TP_WSL_DISTRO:-Ubuntu-22.04}
TP_DOMAIN=7
TP_PARTITION=hy1
CAPSTONE_DIR=${CAPSTONE_DIR:-'$HOME/Capstone-Design'}   # 작은따옴표 — $HOME 은 WSL 쪽 bash 가 푼다
VRX="$CAPSTONE_DIR/1_2026-2학기_강의자료/60-텀프로젝트"

case "$(uname -s)" in
  MINGW*|MSYS*|CYGWIN*)
    TP_HOST=msys
    export MSYS_NO_PATHCONV=1
    #  C:/Users/... → /mnt/c/Users/...  (WSL 이 보는 같은 폴더)
    #  cygpath -u 는 쓰지 않는다 — Git Bash 는 %TEMP% 를 /tmp 로 보여 주므로 WSL 경로가 틀어진다
    W=$(cygpath -m "$TP_ROOT" | sed -E 's|^([a-zA-Z]):/|/mnt/\L\1/|')
    case "$W" in
      /mnt/*) ;;
      *) echo "저장소 경로를 WSL 경로로 못 바꿈: $(cygpath -m "$TP_ROOT") — 드라이브 문자 경로 (C:\\...) 에 clone 할 것" >&2 ;;
    esac
    ;;
  *)
    TP_HOST=linux
    W="$TP_ROOT"
    ;;
esac

tp_sh() {
  if [ "$TP_HOST" = msys ]; then
    wsl.exe -d "$TP_DISTRO" -e bash -lc "$1"   # -e: 기본 셸을 거치지 않음 ($ · 따옴표가 한 번만 풀림)
  else
    bash -lc "$1"
  fi
}

#  WSL 쪽 명령 앞에 붙이는 공통 머리 — ROS 2 환경 · 도메인 · 칸 · 강의 저장소 위치
TP_PRE="source /opt/ros/humble/setup.bash >/dev/null 2>&1; export ROS_DOMAIN_ID=$TP_DOMAIN GZ_PARTITION=$TP_PARTITION CAPSTONE_DIR=\"$CAPSTONE_DIR\""
