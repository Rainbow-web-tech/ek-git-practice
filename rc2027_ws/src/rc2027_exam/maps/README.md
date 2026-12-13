# 地图产物目录

建图完成后把下面三份文件放在这里（同时也拷一份到工作空间根目录的 `maps/`）：

- `maze.yaml` —— 2D 占据栅格地图元数据（resolution 0.05，origin 由 slam_toolbox 保存时写入）
- `maze.pgm`  —— 2D 占据栅格地图图像
- `maze.pcd`  —— 3D 点云地图（做 3D 方案才需要）

`student_lidar_nav.launch.py` 默认读取 `share/rc2027_exam/maps/maze.yaml`，
所以放在本目录后 `colcon build` 会把它们装进 share，直接 `ros2 launch` 就能跑。
