#!/usr/bin/env bash
# 在虚拟机里执行：从现有工作空间复制出一份独立的 Cartographer 试验工作空间
# 原 ~/rc2027_ws 完全不动（maze.pgm / slam_toolbox 全部保留）
set -e

SRC="$HOME/rc2027_ws"
DST="$HOME/rc2027_carto_ws"
HERE="$(cd "$(dirname "$0")" && pwd)"

if [ ! -d "$SRC/src/rc2027_exam" ]; then
  echo "[FAIL] 找不到 $SRC/src/rc2027_exam"
  exit 1
fi

if [ -d "$DST" ]; then
  echo "[SKIP] $DST 已存在，只更新配置与代码"
else
  echo "[1/5] 复制 $SRC -> $DST"
  cp -a "$SRC" "$DST"
fi

echo "[2/5] 清掉旧编译产物（build/install 里写死了绝对路径，不能复用）"
rm -rf "$DST/build" "$DST/install" "$DST/log"

echo "[3/5] 建独立的地图输出目录"
mkdir -p "$DST/maps_carto"

echo "[4/5] 放入 Cartographer 配置与 launch"
cp "$HERE/maze_2d.lua" "$DST/src/rc2027_exam/config/maze_2d.lua"
cp "$HERE/student_carto_slam.launch.py" "$DST/src/rc2027_exam/launch/student_carto_slam.launch.py"

echo "[5/5] 编译"
cd "$DST"
source /opt/ros/humble/setup.bash
colcon build --symlink-install

echo
echo "完成。新工作空间：$DST"
echo "编译产物里确认 lua 已安装："
ls -l "$DST/install/rc2027_exam/share/rc2027_exam/config/maze_2d.lua"
