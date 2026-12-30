-- Cartographer 3D SLAM from the depth camera (/depth/points), the 2D lidar (/scan)
-- and the body IMU (/imu). The camera gives the shape of the ground ahead, and the
-- lidar ring gives reference points all around. Smooth ground looks the same after moving
-- forward, so /odometry/filtered (wheels, camera and IMU,
-- see odometry.yaml) supplies the first guess of each movement.
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  -- Cartographer requires the tracking frame to be at the IMU. The map's origin is the
  -- IMU's starting point, 0.275 m above the ground
  tracking_frame = "imu_link",
  -- drive_node publishes a flat odom -> base_footprint, so map -> odom also carries the
  -- rover's height, roll and pitch
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  use_odometry = true,
  publish_frame_projected_to_2d = false,
  -- Stamp map -> odom with the time it was measured. Predicting it forward to now pairs it
  -- with an older odom pose, which turns the map by up to 20 degrees while the rover spins
  use_pose_extrapolator = false,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 1,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 2e-2,
  trajectory_publish_period_sec = 1e-1,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_3d = true
MAP_BUILDER.num_background_threads = 4

-- The lidar sits under the body and sees the rover's own legs and wheels up to 0.4 m away
TRAJECTORY_BUILDER_3D.min_range = 0.45
TRAJECTORY_BUILDER_3D.max_range = 10.
-- Lidar and camera clouds at 10 Hz, so this matches five times a second, with two of both
TRAJECTORY_BUILDER_3D.num_accumulated_range_data = 2
TRAJECTORY_BUILDER_3D.voxel_filter_size = 0.05
TRAJECTORY_BUILDER_3D.high_resolution_adaptive_voxel_filter.max_length = 0.5
TRAJECTORY_BUILDER_3D.high_resolution_adaptive_voxel_filter.min_num_points = 400
TRAJECTORY_BUILDER_3D.high_resolution_adaptive_voxel_filter.max_range = 6.
TRAJECTORY_BUILDER_3D.low_resolution_adaptive_voxel_filter.max_length = 1.
TRAJECTORY_BUILDER_3D.low_resolution_adaptive_voxel_filter.min_num_points = 300
TRAJECTORY_BUILDER_3D.low_resolution_adaptive_voxel_filter.max_range = 12.
TRAJECTORY_BUILDER_3D.submaps.high_resolution = 0.1
TRAJECTORY_BUILDER_3D.submaps.high_resolution_max_range = 6.
TRAJECTORY_BUILDER_3D.submaps.low_resolution = 0.3
-- Pieces of the map of 2 to 4 m at the rover's 0.15 m/s. With shorter ones it drifts more
TRAJECTORY_BUILDER_3D.submaps.num_range_data = 120

-- How strongly to hold on to the odometry's guess. Lower values let the position slide on
-- smooth slopes, higher ones let it run ahead when the wheels slip
TRAJECTORY_BUILDER_3D.ceres_scan_matcher.translation_weight = 30.

POSE_GRAPH.optimize_every_n_nodes = 60
-- Use the odometry only for that guess, not as evidence in the global optimization
POSE_GRAPH.optimization_problem.odometry_translation_weight = 0.
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 0.
-- The IMU's mounting is known exactly (tracking_frame), so do not estimate it. The estimate
-- is a degree or two off, which tilts the whole path and its height
POSE_GRAPH.optimization_problem.use_online_imu_extrinsics_in_3d = false
POSE_GRAPH.constraint_builder.sampling_ratio = 0.1
-- Bare ground looks much the same everywhere, so some places are recognised wrongly, metres
-- off. Search only as far as the position can have drifted, and limit the pull of matches that
-- do not fit the rest. Otherwise the map jumps by up to a metre
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher_3d.linear_xy_search_window = 1.5
POSE_GRAPH.constraint_builder.max_constraint_distance = 4.
POSE_GRAPH.optimization_problem.huber_scale = 1e1

return options
