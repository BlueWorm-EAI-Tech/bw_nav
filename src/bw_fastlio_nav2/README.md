# MID360 PGO, 3D localization and Nav2

## Mapping

```bash
source install/setup.zsh
ros2 launch bw_fastlio_nav2 mid360_pgo_mapping.launch.py rviz:=true
```

The MID360 profile clips published clouds to **body Z = -0.60 .. 2.50 m**
before PGO receives and saves keyframes. The same filter is used for navigation
scan input. Configure `publish.height_filter_en`, `publish.min_z` and
`publish.max_z` in `fast_lio/config/mid360.yaml`. These coordinates are relative
to the scan's IMU/body origin, not the ground. This height crop is output-only;
FAST-LIO's estimator retains the full height coverage after removing robot
returns. Existing saved PCDs are unchanged; restart FAST-LIO to apply.

Published scans also remove robot returns inside a body-frame box before PGO
receives keyframes: X `[-0.50, 0.17]`, Y `[-0.35, 0.35]`, Z `[-0.25, 0.25]` m.
The XY limits match the live obstacle self filter; the finite Z limits preserve
overhead structures. Configure `publish.self_filter_en` and
`publish.self_min_x` / `self_max_x` (and Y/Z) in the same MID360 YAML. These
limits are relative to the IMU/body origin, not the floor or the map origin.
The same self filter runs on undistorted LiDAR points before voxel averaging,
scan registration and ikd-Tree insertion, preserving LiDAR coordinates and
per-point fields. Restart FAST-LIO for changes to take effect.

PGO pairs `/cloud_registered_body` with `/Odometry` using their exact shared
FAST-LIO timestamp (`sync_tolerance_sec=0`). Messages older than the opposite
queue's head are discarded in either direction and counted in the log. Loop
ICP uses a configurable maximum correspondence distance of **3.0 m**;
override it with the mapping launch argument
`icp_max_correspondence_distance:=VALUE`. This replaces the previous hardcoded
150 m gate; validate loop acceptance on the actual scene when changing it.

The mapping launch keeps a live obstacle preview while FAST-LIO and the PGO
backend build the 3D map:

```text
/cloud_registered_body (10 Hz) -> voxel -> Patchwork++
  -> /ground_points_live + /obstacle_points_live -> /obstacle_grid_live
```

This live output is not baked into the global map. The static map is generated
offline after PGO so transient objects from individual scans do not become
permanent obstacles.

After completing a loop, stop the robot and run the full pose-graph solve:

```bash
ros2 service call /pgo_batch_optimize std_srvs/srv/Trigger '{}'
```

The service finishes in-flight work, processes received input pairs and queued
loop candidates, checks the final keyframe for a loop, and flushes pending
factors into iSAM before taking a graph/keyframe snapshot for batch LM. The
response includes the snapshot keyframe count and unmatched-message counters.
Keep the robot stationary until the response arrives. Both batch poses and the
map are staged before replacing the previous export; failure to write either
output, or a missing source scan, returns `success: false`.

This writes `maps/pgo_session/map_batch.pcd`, the 3D map used by NDT tracking
and global-candidate registration scoring. It retains the height coverage of
the published scans used in this session, without an additional map-Z crop.
Keep the acquisition and localization scan filters consistent. Older sessions
recorded before the publication filter was enabled retain high returns.

Build a height-clipped map for two-dimensional projection from the original
keyframes. A voxel must be
observed by at least two different keyframes, which removes single-frame noise
and most short-lived objects:

```bash
ros2 run bw_fastlio_nav2 rebuild_pgo_consistent_map \
  --scans-directory maps/pgo_session/Scans \
  --poses maps/pgo_session/optimized_poses_batch.txt \
  --output maps/pgo_session/map_consistent.pcd \
  --voxel-size 0.05 --min-observations 2 --max-range 60
```

The defaults bake in the settings that were measured to matter on MID360 data:

| option | default | why |
| --- | --- | --- |
| `--voxel-size` | `0.05` | 0.15 m bins merge 20 observations each and halve the map's surface resolution; 0.05 cuts plane thickness from 22.8 mm to 11.8 mm (p50) |
| `--z-min` / `--z-max` | `-0.60` / `2.50` | drops ceiling returns (the ceiling sits at z≈3.1 m) and stray points below the floor; costs ~27% of raw points and changes nothing inside the band |
| `--min-observations` | `2` | per-voxel count of *distinct keyframes*; on dense data it only trims ~2% of voxels, so it is not the density control |
| `--self-filter` | `true` | removes robot returns in each saved scan's body frame before either reconstruction pass; also works on older recordings |
| `--self-min-x` / `--self-max-x` | `-0.50` / `0.17` | body-frame X bounds of the robot exclusion box, metres |
| `--self-min-y` / `--self-max-y` | `-0.35` / `0.35` | body-frame Y bounds, metres |
| `--self-min-z` / `--self-max-z` | `-0.25` / `0.25` | body-frame Z bounds, metres; structures above the box are retained |
| `--normal-voxel-size` | `0.30` | normals are estimated on a coarser grid than the output voxels so each estimate has enough points |
| `--min-planarity` | `0.55` | `(λ1-λ0)/λ2` gate; cells below it are treated as unconstrained and get weight 1.0 instead of being penalised |
| `--max-incidence-deg` | `88` | grazing returns are discarded above this incidence angle. 88° means "essentially never reject" — measured, hard rejection at 60° gains 6% thickness while losing 9% XY coverage |
| `--full-weight-deg` / `--min-weight` | `60` / `0.10` | incidence weighting inside a voxel; keeps a grazing return's vote at 1/10. Measured effect is small because a 5 cm voxel barely spans any viewing-angle variation |
| `--threads` | `0` (= all cores) | scans are spread over a fixed worker pool with atomic work stealing; output is sorted by (x, y, z) so 1 thread and 16 threads produce byte-identical files |

Both passes over the keyframe directory are parallel, and each worker keeps a
private hash map that is merged afterwards, so the result does not depend on the
scheduling order.

The reconstruction self filter uses the MID360 box above by default. For a
different robot or mount, update both the FAST-LIO YAML and these CLI bounds;
use `--self-filter false` to disable the reconstruction filter. It rejects
points only in the robot box of their own scan; observations from another
robot position are retained. Rebuild `map_consistent.pcd` and regenerate the
two-dimensional maps to clean an existing recording. The raw `Scans/`, poses
and existing `map_batch.pcd` are preserved.

Every pose must have its numbered scan file. Missing keyframes fail the
reconstruction before output is written; they are never silently skipped.
After each new batch PGO export, repeat reconstruction and occupancy generation.
The default launches reject reconstruction/occupancy files older than their
source products, including the PGM image itself. This catches a failed or
skipped reconstruction that would otherwise mix new NDT coordinates with an
old RViz/BBS grid. Custom map pairs outside the default layout are unaffected.

`map_consistent.pcd` uses the `-0.60 .. 2.50 m` height band by default. It is
the input to the occupancy-grid generator, not the default NDT target. Using
this clipped map to score an uncut scan can reject even the correct pose:
on the November 18 recording, the same live scan scored 55.86 against the
clipped map and 0.078 against the full-height batch map. A custom `pcd_map`
override must retain the structures present in the localization scans.

Build the matching two-dimensional maps from the optimized PCD with CSF cloth
simulation filtering:

```bash
ros2 launch bw_fastlio_nav2 generate_nav2_maps.launch.py
```

The launch writes `mid360_pgo_csf` for Nav2 and `mid360_pgo_bbs` for the BBS
relocaliser. Obstacle clustering, trajectory obstacle clearing, free-island
preservation with doorway sealing, and boundary sealing are disabled by default.
The nav map still removes isolated obstacle
components below 20 cells, ray-casts free space from the trajectory with a 4 m
geodesic cap, and leaves space beyond that cap unknown. The
BBS map keeps the raw obstacle layer and uses a 0.08 m euclid free layer.
Wall bridging is off in both maps. The obstacle height band remains
0.25 to 1.80 m above the estimated local ground.

The equivalent single-map CLI invocation is:

```bash
ros2 run bw_fastlio_nav2 pcd_to_nav2_map \
  --input maps/pgo_session/map_consistent.pcd \
  --output-prefix maps/nav2/mid360_pgo_csf \
  --poses maps/pgo_session/optimized_poses_batch.txt \
  --voxel-size 0.08 \
  --cloth-resolution 0.20 --rigidness 3 --iterations 500 \
  --classification-threshold 0.18 --time-step 0.65 \
  --slope-smoothing false \
  --min-height 0.25 --max-height 1.80 \
  --ground-reference-radius 0.75 --ground-reference-neighbors 5 \
  --outlier-radius 0.20 --outlier-min-neighbors 6 \
  --resolution 0.05 --padding 1 --occupied-radius 0 \
  --min-obstacle-neighbors 2 --wall-bridge-length 0 \
  --obstacle-cluster-radius 0.0 --min-obstacle-component-cells 20 \
  --carve-trajectory-radius 0.0 \
  --free-radius 0.4 --free-mode raycast --free-max-range 40 \
  --free-max-offset 4 --free-islands off \
  --min-free-component-cells 100 --seal-mode off --unknown-value 127
```

`--free-islands enclosed` preserves selected regions beyond the trajectory cap
and inserts occupied doorway cells independently of `--seal-mode`. Keep both
`--free-islands off` and `--seal-mode off` to disable both sealing paths.

`--carve-trajectory-radius 0` disables trajectory obstacle clearing and is the
default. `generate_nav2_maps.launch.py` accepts `robot_urdf` and
`carve_trajectory_radius` overrides; a negative radius derives the inscribed
radius from the URDF, and a positive radius enables clearing at that distance.

CSF estimates a terrain surface over the complete PGO cloud, so no fixed
`floor-z` or single global plane is used. `cloth-resolution` controls terrain
detail, while `classification-threshold` is the maximum cloth distance still
classified as ground. Enable `slope-smoothing` for ramps or steep terrain; keep
it disabled for a mostly level indoor floor. Each off-ground point is compared
with nearby CSF ground before the `min-height`/`max-height` obstacle window is
applied.

The offline default starts static obstacles at `0.25 m` above the local CSF
terrain to keep floor residue out of the permanent map. Objects below that
height are still handled online by Patchwork++, whose dynamic threshold remains
`0.10 m`.

## Localization and Nav2

Stop `mid360_pgo_mapping.launch.py` before starting localization. Mapping and
navigation each start CPU-intensive point-cloud components and must not run at
the same time on the robot IPC.

The first run must remain disarmed:

```bash
source install/setup.zsh
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  enable_motion:=false \
  body_to_base_x:=-0.1 body_to_base_y:=0.0 body_to_base_z:=-0.35 \
  body_to_base_roll:=0.0 body_to_base_pitch:=0.0 \
  body_to_base_yaw:=0.0
```

The launch defaults to `maps/pgo_session/map_batch.pcd` for NDT_OMP tracking
and candidate scoring, the corresponding occupancy
map for Nav2 and BBS global search, and FAST-LIO for the live
`camera_init -> body` odometry edge. The required TF tree is:

```text
map -> camera_init -> body -> base_footprint
```

The measured sensor pose is `base_footprint -> body = (0.10, 0.0, 0.35) m`.
The sensor and chassis axes are aligned: `+X` forward, `+Y` left and `+Z` up.
The inverse TF is therefore
`body -> base_footprint = (-0.10, 0.0, -0.35) m` with `yaw=0`.

FAST-LIO publishes pose-only `/Odometry`; its twist is zero. The
`fastlio_planar_odom` node composes the sensor extrinsic, differentiates the
`base_footprint` pose and publishes filtered `/nav2_odom` for navigation.
The chassis relay scales checked translation commands to the chassis throttle
range and forwards yaw commands directly.

Use RViz **2D Pose Estimate** for a known initial pose. With
`auto_relocalization:=true`, startup can also use BBS coarse search followed by
3D NDT scoring; verified poses are saved and checked against the PCD hash before
reuse. Lost tracking raises a guarded global relocalization request.

Check the stationary system before enabling chassis output:

```bash
ros2 topic hz /cloud_registered_body
ros2 topic hz /obstacle_points_live
ros2 topic hz /obstacle_points_fov
ros2 topic echo /localization/pose_with_covariance --once
ros2 run tf2_ros tf2_echo map camera_init
ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic echo /cmd_vel --once
```

The NDT tracker is capped at 5 Hz because registration reached about 0.20
seconds under concurrent mapping load. Poses and `map -> camera_init` keep the
accepted scan timestamp; they are not re-stamped with wall time.

Nav2 uses the CSF occupancy map as its static bottom layer. Patchwork++ runs on
each `/cloud_registered_body` scan and publishes the ground/self-filtered
`/obstacle_points_live`. That cloud is then trimmed by a field-of-view gate and
published as `/obstacle_points_fov`, which feeds both costmaps above their
static layers. The gate keeps elevations -90..20 deg and the full horizontal
field of view by default. Both costmaps use a time-decaying voxel layer out to
8 m. The local 2D obstacle layer marks within 1.2 m and raytraces up to 3.0 m,
so a farther return can clear a near-field mark after a person moves away.
Marks still need a clearing ray. Transient objects never modify the static map.

All gate limits are exposed by `mid360_nav2_localization.launch.py`:
`fov_filter_enabled`, `fov_obstacle_topic`, `fov_min_azimuth_deg`,
`fov_max_azimuth_deg`, `fov_min_elevation_deg`, `fov_max_elevation_deg`,
`fov_min_range`, `fov_max_range` and the limiting-frame orientation
`fov_mount_roll_deg`, `fov_mount_pitch_deg`, `fov_mount_yaw_deg`.
`collision_monitor` keeps consuming the unfiltered
`/obstacle_points_live` (before the field-of-view gate). It uses the scan's
original timestamp. The chassis relay accepts `/cmd_vel_safe` from this monitor
and outputs zero when the command, obstacle cloud or cloud transform is
unavailable. The URDF stop zone defaults to 5 cm around the chassis plus 15 cm
extra in front. Tune those distances with `collision_monitor_polygon_padding`
and `collision_monitor_front_padding`. The directional costmap bumper slows
from 0.90 m and stops translation at 0.45 m, measured from `base_footprint`.

Only after the PCD alignment, TF direction, footprint, global/local costmaps and
planned path are correct:

```bash
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  enable_motion:=true protocol_version:=v3 robot_version:=2.0
```

Smac 2D plans the path, and Regulated Pure Pursuit follows it. In
`config/nav2_omni.yaml`, `approach_velocity_scaling_dist` starts slowing down
with 2.0 m of path remaining, down to a minimum approach speed of 0.15 m/s.
For a single goal, the tree keeps a valid path for the same goal during final
alignment. Once path tracking stops, both trees require 0.5 s of fresh planar
odometry below 0.025 m/s and 0.035 rad/s. They then use fresh TF to check that
the robot is within 0.10 m and 10 degrees of the original goal. When changing
the goal checker tolerances, also set `xy_tolerance` and `yaw_tolerance` on
`SettleAndRetry` in both trees.

If planning or tracking fails with motion enabled, the tree stops for 1 s
before requesting a checked 0.15 m step at up to 0.14 m/s. It prefers moving
away from a blocked side, or backing up for a frontal blockage. The relay
requires fresh LiDAR, costmap and TF data, a clear near-field stop zone, and
observed clearance along the swept chassis. It checks these conditions while
moving and will not step again within 0.40 m of the previous step's start.
After a step, Nav2 waits for braking and replans to the same goal. If
planning or tracking fails and recovery cannot continue, the tree waits
another 0.5 s before retrying. If the stopped goal pose is outside tolerance,
it still waits 2 s. Both costmaps consume each LiDAR obstacle frame once so
the voxel decay timer can expire even if a new frame is delayed.
Canceling navigation also cancels an active recovery action.

Normal tracking commands still pass through the velocity smoother and
collision monitor. The relay requests software power at startup when enabled;
missing commands or stale obstacle data produce zero chassis velocity, and
the serial layer keeps its independent 250 ms command watchdog.

For V3, the serial node requires a valid feedback frame before accepting the
software-power request. It first copies the current pelvis, arm, waist and head
positions into the outgoing command and clears chassis velocity, joint velocity
limits and torque commands so enabling navigation does not command a zero-pose
jump.

The live body-frame Patchwork++ separator uses the configured `0.18 m` sensor
height, a `0.05-15.0 m` processing range, a `0.02 m` patch distance threshold,
and a `0.03-0.30 m` obstacle-height window above the nominal floor, followed by
the field-of-view gate described above. Reflected noise removal is disabled
because MID360 intensity is not on the scale assumed by the upstream default.
Radius filtering defaults to `0.20 m` and two neighbors. If RViz shows real
objects being removed or excessive isolated noise, tune the final radius filter
without rebuilding:

```bash
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  enable_motion:=false \
  live_outlier_radius:=0.20 live_outlier_min_neighbors:=3
```
