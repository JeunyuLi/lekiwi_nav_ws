-- 建图档。前端沿用 base.lua，这里只加建图时的扫描细分和位姿图频率。
include "base.lua"

options.num_subdivisions_per_laser_scan = 5
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 5
MAP_BUILDER.num_background_threads = 6
POSE_GRAPH.optimize_every_n_nodes = 90

return options
