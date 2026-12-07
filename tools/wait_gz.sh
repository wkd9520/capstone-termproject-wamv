#!/usr/bin/env bash
# Gazebo 가 실제로 GPS 를 내기 시작할 때까지 기다림 (WSL 에서, 최대 약 150 s)
#   토픽 목록만 보면 ros2 데몬에 남은 이전 목록 때문에 바로 통과하므로 메시지 하나를 받아 본다
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7
for i in $(seq 1 30); do
  timeout 5 ros2 topic echo --once /wamv/sensors/gps/gps/fix > /dev/null 2>&1 && break
done
sleep 5
