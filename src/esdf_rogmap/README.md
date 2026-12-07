# MID360 rolling ROG-Map and signed 2D ESDF

ROS 2 Humble `ament_cmake` package for the existing MID360 localization launch. The vendored [`ProbMap`, `SlidingMap`, `RayCaster`, and `ESDFUtils`](vendor/walker_rogmap/UPSTREAM.md) come from Walker152/navi_minco_bit commit `8288b7520ecb635bb27f16b0d49e3cf304f37a72`. The upstream blob manifest, LGPL/GPL terms, repository and utility license notices, and the prototype's sliding-origin patch are retained. This package does not modify the original sensor/segmentation pipeline.

## Direct acquisition-stamped input

The navigation pipeline is FAST-LIO (`blind=0`) → deskewed `/cloud_registered_body` → ground segmentation `/obstacle_points_live` (acquisition stamp retained) → robot self filter → `/cloud_self_filtered`. Set `input_mode=direct_stamped` and `cloud_topic=/cloud_self_filtered`. The mapper subscribes only to the filtered cloud and odometry: **no FOV, geometric trim, live-restamped cloud, registered-cloud witness, DDS source-time window, graph-writer identity or settling delay is required**. The upstream self filter must preserve the original acquisition header, `body` coordinates, XYZI fields and retained point values. The mapper does not apply an angular/FOV crop. Existing finite/range guards, the obstacle height band, ray occupancy and rolling-map bounds remain in force; they are mapping semantics, not the removed upstream geometric/FOV crop.

The direct subscriber uses best-effort volatile keep-last 2 (compatible with best-effort and reliable writers), validates the frame, positive exact acquisition stamp, XYZI FLOAT32 layout, bounded point count and row/point strides, and handles endian conversion, extra fields and organized row padding. Empty/malformed clouds and duplicate acquisition stamps cannot refresh the map watchdog. The newest admitted observation replaces an unintegrated older observation. A source-time rewind clears map and TF/odom history; new source-time poses must become available before integration. Odometry rewind also invalidates the old map epoch.

All transforms are looked up at the **exact filtered header stamp**, never latest TF. The calibrated laser origin and base/odometry interpolation rules below are unchanged. There is no need for `/cloud_registered_body` as a separate input because the filtered header already carries that exact stamp. Planning-grid `info.map_load_time` and visualization headers preserve it, including nanoseconds.

`cloud_max_age` bounds local monotonic elapsed time since receipt, plus the absolute acquisition-domain difference between latest valid `/nav2_odom` and the cloud. This rejects queued old scans and gross future stamps without comparing sensor uptime to host Unix epoch. Odometry may lead/lag the cloud within that bound; without odometry, exact source-time TF remains required and only the local receipt bound applies. Duplicate replay cannot renew receipt age. The mapper is not a cross-host freshness attestation protocol: a valid stamped stream replayed together with matching historical TF/odom is indistinguishable from intentional offline playback. Direct-mode occupancy decay uses local steady time for both observation and evaluation, independent of sensor epoch and ROS clock pauses; ROS evaluation stamps remain on output headers for consumer watchdogs. Planning publication stops when either local or odometry-domain freshness expires; display-only decay continues.

## Acquisition-time transforms and calibrated laser origin

TF is evaluated at the acquisition stamp. `camera_init <- body` transforms endpoints, `camera_init <- base_footprint` centers the rolling grid and sets its height reference; absent base TF can use same-frame `/nav2_odom` at the exact stamp or bounded bracketing interpolation. Its stamp is copied from FAST-LIO `/Odometry`. The laser origin is **not** the IMU origin: FAST-LIO transforms LiDAR coordinates using `R_L_I*p + T_L_I`, and `T_L_I=[-0.011,-0.02329,0.04412]` m (`FAST_LIO/config/mid360.yaml`, fixed factory extrinsic). The integrated launch sets `laser_frame` to its calibrated child of `body`. When that parameter is set, its TF at the scan stamp is required and supplies the translation, with no literal fallback. When empty, standalone operation uses `laser_origin_in_cloud`. Deskewed aggregate/voxelized points do not carry per-beam poses or timestamps; ray origins are the calibrated physical LiDAR at the scan reference pose.

## Outputs

- `/esdf_work/field` and `/esdf_work/visibility`: `nav_msgs/msg/OccupancyGrid`, reliable volatile depth 1, same geometry and identical ROS evaluation stamp. `info.map_load_time` carries the same exact **LiDAR-domain source stamp**, unchanged on timer publications. Pair by matching stamp and geometry. Compare evaluation age to host ROS time, source age only to LiDAR-domain `/nav2_odom`. Once the most recent coherent live source exceeds `cloud_max_age` of local steady elapsed time, planning-grid publications stop. Consumers still need independent receipt watchdogs; the last delivered grid does not expire on its own.
- Field entries are signed Euclidean distance in integer centimeters (negative for occupied columns, positive outside, clamped to ±100 cm), not conventional occupancy costs. ROG-Map's separable exact squared EDT runs for both classes; distances move half a cell towards the interface. Unknown places may have positive distance. Use the paired visibility to determine observed space.
- Visibility is `100` for a column containing an occupied voxel in the height band, `0` if unoccupied and genuinely traversed by a retained ray recently, otherwise `-1`. Hits win within a scan. No ellipsoid clearing, FOV wedge, extra angular gates, synthetic no-return beams, or footprint fill. Rays stop at their measured voxel; projected unknown includes occluded, missing/filtered, never sampled and expired evidence. Genuine free evidence is tracked separately from vendor occupancy decay. The output is sample evidence, not proof that an entire vertical column was seen.
- `/esdf_work/viz/occupied_voxels` publishes actual 3D voxel centers (float `x,y,z`); `/esdf_work/viz/esdf` publishes `x,y,z,distance_m` as float32 at observed grid cells, compatible with the Foxglove `distance_m` color field. Both are in `camera_init`, with the LiDAR-domain source header for TF-aware viewers, and both continue to update on decay when the sensor stops. Empty outputs clear former geometry when evidence expires. Decay uses local steady elapsed time, **not** the sensor epoch.

## Parameters and production build

The defaults are `input_mode=direct_stamped`, `cloud_topic=/cloud_self_filtered`, `odom_topic=/nav2_odom`, `fixed_frame=camera_init`, `cloud_frame=body`, `base_frame=base_footprint`, `laser_frame=""`, `laser_origin_in_cloud=[-0.011,-0.02329,0.04412]`, `cloud_max_age=0.50`, `odom_max_gap=0.12`, `grid_size=8.0`, `resolution=0.05`, `min_range=0.0`, `max_range=20.0` (numerical input guard, above producer range), `min_obstacle_height=0.03`, `max_obstacle_height=0.30`, `visibility_ttl=5.0`, `decay_enable=true`, `decay_keep_time=0.5`, `decay_clear_time=1.2`. Distances, coordinates and lengths are meters; timing limits use seconds. Parameters are read at startup. The only supported input mode is `direct_stamped`; the former witness subscriptions and pairing parameters have been removed.

```sh
source /opt/ros/humble/setup.bash
colcon build --packages-select esdf_rogmap --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

## Nav2 recovery component

This package also builds the fixed-heading ESDF recovery and its BT action plugin.
See [recovery documentation](RECOVERY.md). The mapper is a separate process;
`esdf_forward_recovery/ForwardRecovery` remains the plugin class ID, with
`esdf_forward_recovery_behavior` and `esdf_forward_recovery_bt_node` library names
unchanged. All existing `/esdf_work/*` topics and action names are preserved.
The standalone `esdf_forward_recovery` ROS package has been removed.
When upgrading an existing workspace, use a clean install overlay or remove the
obsolete recovery package's old build/install artifacts before sourcing the new
workspace: otherwise pluginlib may still discover a second copy of the same
behavior class from the retired package.
