-- 纯定位。键值沿用 n1 mode/localization.lua。
-- 上游 cartographer（ros2 分支 1489fc9）的 Ceres 选项没有
-- occupied_space_robust_scale，那一项不写，否则 lua 加载失败。
include "base.lua"

TRAJECTORY_BUILDER.pure_localization_trimmer = {
  max_submaps_to_keep = 3,
}
options.num_subdivisions_per_laser_scan = 1
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1
POSE_GRAPH.optimize_every_n_nodes = 20
MAP_BUILDER.num_background_threads = 6
POSE_GRAPH.constraint_builder.sampling_ratio = 0.03
POSE_GRAPH.constraint_builder.max_constraint_distance = 8.0
POSE_GRAPH.global_sampling_ratio = 0.03
POSE_GRAPH.global_constraint_search_after_n_seconds = 10.0
POSE_GRAPH.constraint_builder.min_score = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.55
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(30.)
POSE_GRAPH.optimization_problem.huber_scale = 1.0
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1e3
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e3

return options
