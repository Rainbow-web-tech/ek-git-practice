#!/usr/bin/env bash
# Cartographer 存图（本项目唯一可用路径）
# 用法：bash save_carto.sh 地图名
# 说明：pbstream_to_ros_map 在本版本会因 cairo 表面创建失败而 abort，
#       改用 nav2_map_server 的 map_saver_cli 订阅 /map 直接存 pgm+yaml。
#       阈值 0.45/0.52 是按 Cartographer 实际输出分布（主体 15~75）标定的。

source /opt/ros/humble/setup.bash
source "$HOME/rc2027_carto_ws/install/setup.bash"

NAME="${1:-maze_carto}"
OUT="$HOME/rc2027_carto_ws/maps_carto"
mkdir -p "$OUT"

echo "保存到：$OUT/$NAME.pgm + .yaml"
ros2 run nav2_map_server map_saver_cli \
  -f "$OUT/$NAME" \
  --free 0.45 --occ 0.52 \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=20.0

echo
ls -l "$OUT/$NAME".* 2>/dev/null || echo "[FAIL] 没生成文件"
echo "--- yaml ---"
cat "$OUT/$NAME.yaml" 2>/dev/null
