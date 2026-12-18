#!/usr/bin/env bash
# Cartographer 出图方案 B：运行时用 map_saver_cli 订阅 /map 直接存 pgm+yaml
# 绕开 pbstream_to_ros_map 的 cairo 崩溃
source /opt/ros/humble/setup.bash
source "$HOME/rc2027_carto_ws/install/setup.bash"

OUT="$HOME/rc2027_carto_ws/maps_carto"
NAME="${1:-maze_carto_test}"
mkdir -p "$OUT"

cleanup() {
  pkill -f cartographer_node 2>/dev/null
  pkill -f cartographer_occupancy_grid_node 2>/dev/null
  pkill -f exam_sim.launch.py 2>/dev/null
  pkill -f gzserver 2>/dev/null
  pkill -f robot_state_publisher 2>/dev/null
  pkill -f spawn_entity 2>/dev/null
  pkill -f "ros2 topic pub" 2>/dev/null
  sleep 2
}
trap cleanup EXIT
cleanup

CMD="/exam/drive_controller/cmd_vel_unstamped"

echo "########## 1. 起仿真 ##########"
nohup ros2 launch rc2027_exam exam_sim.launch.py \
  track:=lidar sensor_profile:=student lidar_type:=cpu lidar_dim:=2d \
  cube_preset:=absent gui:=false rviz:=false teleop:=false > /tmp/sim.log 2>&1 &
for i in $(seq 1 60); do
  ros2 topic list 2>/dev/null | grep -qx "/exam/scan" && { echo "  scan 就绪 ${i}s"; break; }
  sleep 1
done
sleep 3

echo "########## 2. 起 Cartographer ##########"
nohup ros2 launch rc2027_exam student_carto_slam.launch.py > /tmp/carto.log 2>&1 &
sleep 10

echo "########## 3. 走一段小轨迹 ##########"
timeout 4 ros2 topic pub -r 10 "$CMD" geometry_msgs/msg/Twist "{linear: {x: 0.2}}" > /dev/null 2>&1
sleep 0.6
timeout 2 ros2 topic pub -r 10 "$CMD" geometry_msgs/msg/Twist "{angular: {z: 0.7}}" > /dev/null 2>&1
sleep 0.6
timeout 4 ros2 topic pub -r 10 "$CMD" geometry_msgs/msg/Twist "{linear: {x: 0.2}}" > /dev/null 2>&1
sleep 3

echo "########## 4. 地图状态 ##########"
timeout 6 ros2 topic echo /map --once --field info 2>&1 | grep -E "width|height|resolution"

echo "########## 5. map_saver_cli 存图 ##########"
ros2 run nav2_map_server map_saver_cli \
  -f "$OUT/$NAME" \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=15.0 2>&1 | tail -8

echo "########## 6. 产物 ##########"
ls -l "$OUT/$NAME".* 2>/dev/null || { echo "[FAIL] 没有产物"; exit 1; }
echo "--- yaml ---"
cat "$OUT/$NAME.yaml" 2>/dev/null
echo "--- pgm 头部 ---"
head -c 60 "$OUT/$NAME.pgm" 2>/dev/null | tr '\n' ' '
echo

echo "########## 测试结束 ##########"
