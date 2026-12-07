#!/usr/bin/env bash
# preflight.sh — run_all.sh 가 띄우기 전에 WSL 쪽 준비를 확인한다 (빠진 것을 한 번에 알려 주고 멈춤)
#   bash tools/preflight.sh        (WSL 에서. CAPSTONE_DIR 기본 ~/Capstone-Design)
HERE=$(cd "$(dirname "$0")/.." && pwd)
CAP=${CAPSTONE_DIR:-$HOME/Capstone-Design}
VRX="$CAP/1_2026-2학기_강의자료/60-텀프로젝트"
bad=0
ok()   { echo "  [ok] $1"; }
fail() { echo "  [없음] $1"; echo "         → $2"; bad=1; }

echo "준비 확인 (WSL $(lsb_release -rs 2>/dev/null) · 사용자 $(whoami))"
[ -f /opt/ros/humble/setup.bash ] && ok "ROS 2 Humble" \
  || fail "ROS 2 Humble (/opt/ros/humble)" "강의 1~3주차 설치 절차"
source /opt/ros/humble/setup.bash >/dev/null 2>&1
command -v gz >/dev/null && ok "Gazebo (gz)" \
  || fail "Gazebo (gz 명령)" "강의 1~3주차 설치 절차"
[ -f "$VRX/TP_haeyang/run_haeyang.sh" ] && ok "강의 저장소 $VRX" \
  || fail "강의 저장소 (TP_haeyang/run_haeyang.sh)" "git clone https://github.com/wkyouncnu/Capstone-Design ~/Capstone-Design  (다른 곳이면 CAPSTONE_DIR=경로)"
[ -f "$VRX/TP_vrx_lite/tp_percep.py" ] && ok "강의 제공 tp_percep.py" \
  || fail "TP_vrx_lite/tp_percep.py" "강의 저장소를 git pull"
for m in GateNavigation UGVDocking-499959; do
  [ -s "$HERE/rl/models/$m.onnx" ] && ok "RL 정책 rl/models/$m.onnx" \
    || fail "rl/models/$m.onnx" "저장소를 다시 clone (ONNX 는 저장소에 들어 있음)"
done
for p in rclpy cv_bridge sensor_msgs_py ros_gz_interfaces numpy cv2 onnxruntime; do
  python3 -c "import $p" >/dev/null 2>&1 && ok "python3 $p" \
    || fail "python3 모듈 $p" "pip3 install --user -r requirements.txt  ·  ROS 쪽은 sudo apt install ros-humble-cv-bridge ros-humble-sensor-msgs-py"
done
python3 -c "import numpy, sys; sys.exit(int(numpy.__version__.split('.')[0]) >= 2)" 2>/dev/null \
  || fail "numpy 1.x (2.x 는 ROS Humble cv_bridge 와 충돌)" "pip3 install --user 'numpy<2'"
if [ $bad -ne 0 ]; then
  echo "준비가 덜 됐다 — 위 [없음] 을 채운 뒤 다시 bash run_all.sh"
  exit 1
fi
echo "준비 확인 끝"
