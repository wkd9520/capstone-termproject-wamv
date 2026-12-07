#!/usr/bin/env bash
# P0: topic inventory + rates for the term-project boat
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1
echo "== topics (with types)"
ros2 topic list -t 2>/dev/null | sort
echo
echo "== scan-type topics"
ros2 topic list -t 2>/dev/null | grep -E "LaserScan|PointCloud2" || echo "(none)"
echo
for t in /wamv/sensors/lidars/lidar_wamv_sensor/scan \
         /wamv/sensors/lidars/lidar_wamv_sensor/points \
         /wamv/sensors/cameras/front_camera_sensor/image_raw \
         /wamv/sensors/gps/gps/fix \
         /wamv/sensors/position/ground_truth_odometry; do
  if ros2 topic list 2>/dev/null | grep -qx "$t"; then
    r=$(timeout 8 ros2 topic hz "$t" 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
    echo "HZ $t = ${r:-no data in 8 s}"
  else
    echo "HZ $t = (topic missing)"
  fi
done
echo
S=/wamv/sensors/lidars/lidar_wamv_sensor/scan
if ros2 topic list 2>/dev/null | grep -qx "$S"; then
  echo "== one LaserScan header"
  timeout 8 ros2 topic echo --once --no-arr "$S" 2>/dev/null | grep -E "angle_min|angle_max|angle_increment|range_min|range_max|frame_id"
fi
