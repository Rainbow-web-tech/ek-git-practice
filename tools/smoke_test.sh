#!/usr/bin/env bash
# Cartographer 连通性冒烟测试：起无界面仿真 -> 起 cartographer -> 检查话题/TF -> 全部清理
source /opt/ros/humble/setup.bash
source "$HOME/rc2027_carto_ws/install/setup.bash"

cleanup() {
  pkill -f cartographer_node 2>/dev/null
  pkill -f cartographer_occupancy_grid_node 2>/dev/null
  pkill -f exam_sim.launch.py 2>/dev/null
  pkill -f gzserver 2>/dev/null
  pkill -f robot_state_publisher 2>/dev/null
  pkill -f spawn_entity 2>/dev/null
  sleep 2
}
trap cleanup EXIT
cleanup

echo "########## 1. 起仿真（无 GUI，cube 关闭）##########"
nohup ros2 launch rc2027_exam exam_sim.launch.py \
  track:=lidar sensor_profile:=student lidar_type:=cpu lidar_dim:=2d \
  cube_preset:=absent gui:=false rviz:=false teleop:=false \
  > /tmp/sim.log 2>&1 &
echo "PID=$!"

echo "等待 /exam/scan 出现（最多 60 秒）"
for i in $(seq 1 60); do
  if ros2 topic list 2>/dev/null | grep -qx "/exam/scan"; then
    echo "  -> /exam/scan 出现，用时 ${i}s"
    break
  fi
  sleep 1
done
sleep 3

echo
echo "########## 2. 起 Cartographer ##########"
nohup ros2 launch rc2027_exam student_carto_slam.launch.py > /tmp/carto.log 2>&1 &
echo "PID=$!"
sleep 15

echo
echo "########## 3. /exam/scan 频率 ##########"
timeout 6 ros2 topic hz /exam/scan 2>&1 | head -3

echo
echo "########## 4. 运行中的节点 ##########"
ros2 node list 2>&1

echo
echo "########## 5. 地图相关话题 ##########"
ros2 topic list 2>&1 | grep -E "map|submap"

echo
echo "########## 6a. TF: map -> exam_odom ##########"
timeout 5 ros2 run tf2_ros tf2_echo map exam_odom 2>&1 | head -6

echo
echo "########## 6b. TF: map -> exam_base_footprint ##########"
timeout 5 ros2 run tf2_ros tf2_echo map exam_base_footprint 2>&1 | head -8

echo
echo "########## 6c. TF 树全貌 ##########"
timeout 5 ros2 run tf2_tools view_frames 2>&1 | grep -E "frames|Broadcaster" | head -10
ls -l /tmp/frames.gv 2>/dev/null && grep -oE '"[a-z_/]+"' /tmp/frames.gv | sort -u | head -20

echo
echo "########## 7. /map 是否有数据 ##########"
timeout 8 ros2 topic echo /map --once --field info 2>&1 | head -12

echo
echo "########## 8. cartographer 日志（尾 40 行）##########"
tail -40 /tmp/carto.log

echo
echo "########## 9. 仿真日志（尾 8 行）##########"
tail -8 /tmp/sim.log

echo
echo "########## 测试结束 ##########"
