#!/usr/bin/env bash
# 판 사이 — 배를 출발선 (동 0 · 북 -32 · 북쪽) 으로 순간이동 (강의자료 TP_haeyang/goto.sh start 와 같은 set_pose)
#   set_pose 는 속도를 0 으로 만들지 않으므로 두 번 옮기고 가라앉힌다. 접촉 기록을 판별로 나누려고 그때 가제보 시각을 MARK 파일에 적는다
#   MATLAB system() 이 한글 경로를 못 넘기므로 ~/tp_tools 에 복사해 두고 부른다
source /opt/ros/humble/setup.bash >/dev/null 2>&1
export GZ_PARTITION=hy1
#   인자: start (기본 — 출발선 북향) · wp2 (장애물부터 — 동 -20 · 북 -2, 서향 = WP2 부표 북쪽 12 m · tp_params start_pose 2 와 같은 자리)
case "${1:-start}" in
  wp2) POSE='position: {x: -20, y: -2, z: 0}, orientation: {z: 1, w: 0}' ;;
  *)   POSE='position: {x: 0, y: -32, z: 0}, orientation: {z: 0.707106781, w: 0.707106781}' ;;
esac
TP() { gz service -s /world/haeyangnuri/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
       --req "name: \"wamv\", $POSE" >/dev/null; }
sleep 4; TP; sleep 3; TP; sleep 4
if [ -n "$MARK" ]; then
  gz topic -e -t /clock -n 1 2>/dev/null | python3 -c "
import sys,re; s=sys.stdin.read(); m=re.search(r'sec: (\d+)\s+nsec: (\d+)', s); print('%.2f' % (int(m.group(1))+int(m.group(2))*1e-9) if m else 'nan')" >> "$MARK"
fi
echo "teleported ${1:-start}"
