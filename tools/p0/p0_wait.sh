#!/usr/bin/env bash
# wait until the haeyangnuri lidar topic is published (max 5 min)
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7
for i in $(seq 1 60); do
  if ros2 topic list 2>/dev/null | grep -q lidar_wamv_sensor; then
    echo "READY after $((i*5)) s"
    exit 0
  fi
  if [ "$i" -gt 6 ] && ! pgrep -f "gz sim" >/dev/null; then
    echo "GZ NOT RUNNING"
    tail -20 /tmp/p0_gz.log
    exit 1
  fi
  sleep 5
done
echo "TIMEOUT"
tail -20 /tmp/p0_gz.log
exit 1
