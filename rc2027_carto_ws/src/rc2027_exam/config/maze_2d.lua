-- RC2027 方向A 迷宫建图 —— Cartographer 2D 配置
-- 场景：7.2 x 7.2 m 迷宫，单线 2D 雷达 /exam/scan，10 Hz，量程 0.12~16.0 m
-- 坐标系：map -> exam_odom -> exam_base_footprint（odom->base 由 diff_drive_controller 发布）

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  -- ===== 坐标系 =====
  map_frame          = "map",
  tracking_frame     = "exam_base_footprint",
  -- 关键：published_frame 必须填 exam_odom，让 Cartographer 只发 map->exam_odom。
  -- 若填 exam_base_footprint，会和 diff_drive_controller 发的
  -- exam_odom->exam_base_footprint 抢同一个子节点，TF 树裂成两棵。
  published_frame    = "exam_odom",
  odom_frame         = "exam_odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = false,

  -- ===== 传感器输入 =====
  use_odometry    = true,
  use_nav_sat     = false,
  use_landmarks   = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,

  -- ===== 话题时序 =====
  lookup_transform_timeout_sec   = 0.2,
  submap_publish_period_sec      = 0.3,
  pose_publish_period_sec        = 5e-3,
  trajectory_publish_period_sec  = 30e-3,

  rangefinder_sampling_ratio     = 1.,
  odometry_sampling_ratio        = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio             = 1.,
  landmarks_sampling_ratio       = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

-- ===== 前端：按实际雷达参数改 =====
TRAJECTORY_BUILDER_2D.min_range = 0.12
TRAJECTORY_BUILDER_2D.max_range = 16.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1

-- 子图：默认 90 帧对 7.2 m 迷宫太大，调小让回环约束更密
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 40
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05

-- 扫描匹配：加重旋转项，抑制原地转向的航向漂移
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight    = 40.

-- ===== 后端：位姿图优化与回环 =====
POSE_GRAPH.optimize_every_n_nodes = 20
-- max_constraint_distance 保持默认 15.0（不覆盖）。迷宫对角线 10.2 m，
-- 15 m 已经等于"全图所有子图都是候选"，调大无意义、调小反而漏匹配。
-- 让回环更容易触发要动的是下面这个分数阈值，不是距离。
POSE_GRAPH.constraint_builder.min_score = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.60
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
POSE_GRAPH.optimization_problem.huber_scale = 1e2

return options
