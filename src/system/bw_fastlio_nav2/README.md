# MID360 PGO, 3D localization and Nav2

## Mapping

```bash
source install/setup.zsh
ros2 launch bw_fastlio_nav2 mid360_pgo_mapping.launch.py rviz:=true
```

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

Rebuild the optimized 3D map from the original keyframes. A voxel must be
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
| `--normal-voxel-size` | `0.30` | normals are estimated on a coarser grid than the output voxels so each estimate has enough points |
| `--min-planarity` | `0.55` | `(λ1-λ0)/λ2` gate; cells below it are treated as unconstrained and get weight 1.0 instead of being penalised |
| `--max-incidence-deg` | `88` | grazing returns are discarded above this incidence angle. 88° means "essentially never reject" — measured, hard rejection at 60° gains 6% thickness while losing 9% XY coverage |
| `--full-weight-deg` / `--min-weight` | `60` / `0.10` | incidence weighting inside a voxel; keeps a grazing return's vote at 1/10. Measured effect is small because a 5 cm voxel barely spans any viewing-angle variation |
| `--threads` | `0` (= all cores) | scans are spread over a fixed worker pool with atomic work stealing; output is sorted by (x, y, z) so 1 thread and 16 threads produce byte-identical files |

Both passes over the keyframe directory are parallel, and each worker keeps a
private hash map that is merged afterwards, so the result does not depend on the
scheduling order.

Build the matching two-dimensional maps from the optimized PCD with CSF cloth
simulation filtering:

```bash
ros2 launch bw_fastlio_nav2 generate_nav2_maps.launch.py
```

The launch defaults are the tuned production recipe and write two maps:
`mid360_pgo_csf` for Nav2 and `mid360_pgo_bbs` for the BBS relocaliser.  The
nav map first clears the corridor the chassis drove through: every pose in the
trajectory is a place the robot occupied, so obstacle returns inside the
swept footprint can only be CSF floor residue, dynamic objects from another
pass or self returns, and ray casting cannot remove them (rays only paint
free cells).  The cleared radius is the footprint's inscribed radius around
`base_footprint` -- the same number Nav2 calls the robot radius -- derived at
launch time from `std_v6_nav.urdf` / `std_v6.urdf`, the model
`mid360_nav2_localization.launch.py` feeds to both costmaps.  On top of that
the nav map groups each object's returns with a 0.10 m disk closing, removes
isolated blobs below 20 cells, ray-casts free space from the trajectory with a
4 m geodesic cap, keeps wall-enclosed rooms as unreachable free islands and
seals every remaining free/unknown boundary with a wall.  The BBS map keeps the
raw obstacle layer (no clustering, no component filter) and uses a cheap
0.08 m euclid free layer without sealing.  Wall bridging is off in both: on
dense recordings it chains unrelated clutter dots into long thin synthetic
walls instead of repairing real gaps.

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
  --obstacle-cluster-radius 0.10 --min-obstacle-component-cells 20 \
  --carve-trajectory-radius 0.231 \
  --free-radius 0.4 --free-mode raycast --free-max-range 40 \
  --free-max-offset 4 --free-islands enclosed \
  --free-island-wall-ratio 0.4 --free-island-max-area 25 \
  --min-free-component-cells 100 --seal-mode free --unknown-value 127
```

`--carve-trajectory-radius 0.231` is the std_v6 hull's inscribed radius; the
launch file computes it from the URDF instead of hard-coding it, so a chassis
change moves the map and the costmap together.  `0` disables the step;
`generate_nav2_maps.launch.py` accepts `robot_urdf` and
`carve_trajectory_radius` overrides (negative = derive from the URDF).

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

### FreeDOM cleanup for both NDT and PGM

`rebuild_pgo_consistent_map` always runs FreeDOM at the existing 5 cm output
resolution, with no extra flag or extrinsic file. New batch pose exports put
`keyframe_id` before each row-major 3×4 transform in `optimized_poses_batch.txt`.
For example, ID `125` corresponds to `Scans/000125.pcd`. The rebuild uses all
readable matching pairs in increasing ID order, even after gaps. It reports
unpaired scans and poses without changing the archive. Export a new batch
snapshot after capture stops if you need later scans with no batch pose yet.

Legacy 12-column pose files still use implicit, consecutive IDs starting at
zero. They can ignore trailing unposed scans, but missing paired scan files or
blank pose rows are rejected. Such files cannot identify a silently deleted
middle pose row. Use the indexed export for sparse captures. Duplicate IDs and
malformed pose rows are rejected in either input mode as applicable. The PGM
projector and map tuner read both formats; they use the available pose rows as
trajectory seeds.

The rebuild assumes stock MID360 scans in the FAST-LIO IMU/body frame and uses
the fixed LiDAR-to-IMU calibration from
`FAST_LIO/config/mid360.yaml` (identity rotation, translation
`[-0.011, -0.02329, 0.04412]` m). Do not use captures with a different
body-to-LiDAR calibration for this test. Replay happens in pose order from
the LiDAR origin, not from the IMU origin. FreeDOM uses 5 cm subvoxels,
20 cm ray voxels, 10 m ray range, three free observations to remove and
20 observations to revert;
range-image enhancement is off for MID360. Only production voxels observed by
FreeDOM and absent from its final static map can be removed. Untouched points
keep their original weighted XYZ/intensity; unknown or boundary cases are
retained. This does not change the live map or solve the pose graph again.

Generate and test a candidate set without overwriting the deployed maps:

```bash
snapshot="$PWD/maps/pgo_session"
candidate="$PWD/maps/freedom_candidate"
ros2 run bw_fastlio_nav2 rebuild_pgo_consistent_map \
  --scans-directory "$snapshot/Scans" \
  --poses "$snapshot/optimized_poses_batch.txt" \
  --output "$candidate/map_consistent.pcd"
ros2 launch bw_fastlio_nav2 generate_nav2_maps.launch.py \
  pcd_map:="$candidate/map_consistent.pcd" \
  poses:="$snapshot/optimized_poses_batch.txt" \
  output_dir:="$candidate" carve_trajectory_radius:=0.0
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  pcd_map:="$candidate/map_consistent.pcd" \
  map_yaml:="$candidate/mid360_pgo_csf.yaml" \
  relocalization_yaml:="$candidate/mid360_pgo_bbs.yaml" enable_motion:=false
```

Keep all three map arguments on the same snapshot; `pcd_map` is the target
for tracking and the 3D refinement in relocalization. `carve_trajectory_radius:=0.0`
only affects projection and lets you inspect the cleanup without forced clearing
along the path. It is not required for FreeDOM. Validate registration and static
structure retention before promoting the candidate. A less cluttered PGM is
not itself proof of better NDT pose accuracy.

## Localization and Nav2

### MINCO + ROGMap / ESDF

In the existing MID360 launch, `controller_mode` defaults to `minco`, which selects `bw_minco_navigation/MincoController` and activates ROGMap / ESDF; pass `controller_mode:=rpp` to run the legacy RPP controller. Both normal controller modes now use `FAST-LIO /cloud_registered_body -> ground segmentation /obstacle_points_live -> robot_self_filter -> /cloud_self_filtered`. FAST-LIO `preprocess.blind` and the self-filter's `min_sensor_dist` are zero. Costmap observation sources, Collision Monitor, the legacy bridge default and the Foxglove live-cloud display directly consume `/cloud_self_filtered`; ROGMap uses `input_mode=direct_stamped` on the same topic. Old rectangular self removal and FOV point cropping have been removed. Patchwork removes ground first; its non-ground /obstacle_points_live retains the LiDAR acquisition header and is the input to model self-filtering. Ground/grid outputs are diagnostic only. ROGMap still has its own obstacle-height projection band; Costmap height parameters remain their own independent settings.

The self-filter uses each selected URDF link's collision mesh, not the whole navigation footprint. It performs containment-only filtering and preserves every surviving PointCloud2 record, fields and acquisition header. Missing acquisition-time collision TF stops output rather than using an old arm pose. Pro V3 feedback is sampled when `/nav2_odom` advances and is stamped in its LiDAR domain, provided feedback was received within 200 ms. This is bounded receive-time posture alignment, not per-beam arm sensing; calibration, feedback signs/zero and actual motion latency must still be validated. No observations or free rays are fabricated. See the [mapper contract](../../plugins/esdf_rogmap/README.md).

The navigation and RadarStopZone hull is the URDF collision convex hull with links matching `footprint_exclude_links` omitted. The default excludes the Pro arm chains (`L_Shoulder*`, `L_Elbow*`, `L_Wrist*`, `L_Hand*` and the matching `R_*` names), so the folded arms do not add the long forward extension seen in Foxglove. `costmap_footprint_padding` stays `0.0`; no extra footprint extension is added. The self-filter still uses the complete URDF collision links; pass `footprint_exclude_links:=` to include the arms again.

ESDF adds the obstacle-distance objective and its gradient to the existing MINCO fit, and an effective distance threshold to trajectory validation. Normal MINCO uses the distance field alone; it does not require an observed-free cell from the visibility grid or perform an ESDF check on every velocity arc. The original local Costmap footprint and arc guard is unchanged. ControllerServer remains the normal velocity owner; MINCO-specific single- and multi-goal trees use the ported `EsdfForwardRecovery` instead of reverse/spin and still consume the paired visibility grid. Recovery uses a separate stamped lease into the relay, not the legacy escape topic. The relay requires an explicit motion enable for the new mode. Hardware brake, transport timing, and coverage still require verification before driving.

Add `foxglove:=true` to the usual launch arguments to expose the bridge at `ws://127.0.0.1:8765`. The terminal reports the installed [layout](config/mid360_nav2.foxglove.json) path. Use that layout in the existing Foxglove Desktop session: ROGMap shows `/esdf_work/viz/occupied_voxels`, and ESDF uses the float `distance_m` field on `/esdf_work/viz/esdf`. Both local views use `camera_init` and follow the robot position. No desktop process, login profile, or motion gate depends on the viewer.

For full-body Mantis V3, `v3_arm_preset:=true` seeds both arms' outgoing `q_pos[0..7]` from the configured startup pose; the default is `false`. The preset does not request arm enable, change the precharge or watchdog, or copy feedback status bits, velocities or torques into commands. Valid incoming arm and gripper commands take precedence. With the Pro 2.0 URDF, the display reads `/<robot_serial>/joint_states_fdb_V3` through a read-only adapter for `robot_state_publisher`; it does not drive the robot or replace FAST-LIO pose. The adapter uses the protocol-to-URDF axis signs and a configurable `pelvis_zero_mm` (default `-100.0`) for the linear lift. The Pro model has no rotary waist joint, and unmeasured ear joints are shown at zero.

The main Foxglove 3D panel shows closed outlines from the actual runtime polygons, not outlines reconstructed from the displayed arm pose:

| Topic | Color | Actual source |
| --- | --- | --- |
| `/nav/viz/collision/local_costmap` | Green | `/local_costmap/published_footprint` used by the local controller |
| `/nav/viz/collision/global_costmap` | Blue | `/global_costmap/published_footprint`, including its separate padding |
| `/nav/viz/collision/radar_stop_zone` | Orange | `/radar_stop_zone` when published by Collision Monitor |
| `/nav/viz/collision/recovery_footprint` | Yellow | ESDF behavior's convex hull after configuration (MINCO mode) |

These are the polygons at the robot, not the swept regions along candidate trajectories. Arm animation does not change them. If using an already imported Foxglove layout, import the updated layout or enable these marker topics in the current 3D panel.

The default single-goal and multi-goal behavior trees reuse the current global
path. They check the untraversed centerline against `global_costmap/costmap_raw`
at 4 Hz (the default full costmap is published at 2 Hz). A lethal cell (254),
an inscribed obstacle (253), an unknown cell (255, when `allow_unknown` is
false), or a route that leaves the map invalidates the path. Soft inflation
costs (0–252) do not. A new goal or a controller failure that enters navigation
recovery also requires a fresh plan. Waypoint pruning alone does not trigger a
new plan. For custom Nav2 YAML, include `bw_navigate_with_valid_path_bt_node`
in `bt_navigator.plugin_lib_names` and keep global costmap publishing enabled.

Stop `mid360_pgo_mapping.launch.py` before starting localization. Mapping and
navigation each start CPU-intensive point-cloud components and must not run at
the same time on the robot IPC.

The first run must remain disarmed:

```bash
source install/setup.zsh
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  enable_motion:=false \
  body_to_base_x:=-0.111 body_to_base_y:=-0.023 body_to_base_z:=-0.18 \
  body_to_base_roll:=0.0 body_to_base_pitch:=0.0 \
  body_to_base_yaw:=0.0
```

The launch uses the PGO PCD for NDT_OMP tracking, the corresponding occupancy
map for Nav2 and BBS global search, and FAST-LIO for the live
`camera_init -> body` odometry edge. The required TF tree is:

```text
map -> camera_init -> body -> base_footprint
```

The measured lidar pose is about `(0.10, 0.0, 0.34) m` relative to the
`base_footprint` frame origin and the floor. The lidar is `0.04412 m` above the
FAST-LIO `body` (IMU) frame. The inverse TF is
`body -> base_footprint = (-0.111, -0.023, -0.18) m` with `yaw=0`; the vertical
offset was raised from `-0.193` to `-0.18` to better align the Pro arm collision
meshes for self-filtering without exposing the forearm underside.

FAST-LIO publishes pose-only `/Odometry`; its twist is zero. The
`fastlio_planar_odom` node composes the sensor extrinsic, differentiates the
`base_footprint` pose and publishes filtered `/nav2_odom`. Nav2 and the chassis
command bridge use that topic for closed-loop speed feedback. The previous V2
chassis response calibration is temporarily reused on V3. The bridge converts Nav2's desired physical speed
through separate measured lookup tables for X/Y positive and negative motion,
then raises a nonzero raw command to `0.427` only while measured speed
indicates that the chassis is stationary. Nav2 therefore plans in the measured
speed domain while the calibrated output crosses the breakaway dead zone.

The `velocity_passthrough` launch argument (default `true`) switches all of that
shaping off: `/cmd_vel_safe` carries the incoming `/cmd_vel` verbatim, with no
calibration inverse map, breakaway boost, lateral suppression, rear-turn
alignment, goal-yaw rotation or output clamp. Only the safety interlocks remain
active, so a stale command, an unpowered chassis, or stale localization/odometry
still forces a zero command. Pass `velocity_passthrough:=false` to restore the
shaping chain.

Use RViz **2D Pose Estimate** for a known initial pose. With
`auto_relocalization:=true`, startup uses BBS coarse search followed by 3D NDT
scoring; verified poses are saved and checked against the PCD hash before reuse.
The direct launch defaults `g2_startup_max_candidate_fitness:=2.5` (matching
`sdk-control`), because a `1.0` gate rejected the 159i7 startup candidate whose
mean squared NDT fitness was about `1.46` (`no candidate passed BBS/fitness
quality gates`) and fell back to `manual_pose_required` after 8 attempts. Pass
`publish_start_pose:=false` when auto relocalization is enabled so no separate
start seed is injected. A successful startup reports
`{"state":"active","reason":"tracking","source":"global"}` and publishes the
`map -> camera_init` transform after the multi-scan consensus passes. Lost
tracking raises a guarded global relocalization request.

Check the stationary system before enabling chassis output:

```bash
ros2 topic hz /cloud_registered_body
ros2 topic hz /obstacle_points_live
ros2 topic hz /cloud_self_filtered
ros2 topic echo /localization/pose_with_covariance --once
ros2 run tf2_ros tf2_echo map camera_init
ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic echo /cmd_vel --once
```

The NDT tracker is capped at 5 Hz because registration reached about 0.20
seconds under concurrent mapping load. Poses and `map -> camera_init` keep the
accepted scan timestamp; they are not re-stamped with wall time.

Nav2 uses the CSF occupancy map as its static bottom layer. Patchwork++ runs on
each `/cloud_registered_body` scan and publishes the non-ground
`/obstacle_points_live`, preserving the acquisition header. The model-based
`robot_self_filter` removes robot geometry and publishes `/cloud_self_filtered`.
Both costmaps and Collision Monitor consume that model-filtered cloud directly;
there is no rectangular self-body crop, angular/FOV crop, or separate FOV output.
Ground segmentation, its range/height settings, and independent costmap height
thresholds remain unchanged. Transient objects never modify the static map.
MINCO recovery retains its separate physical forward-motion/sensor-frame gate;
removing point-cloud cropping does not relax recovery direction limits.

Only after the PCD alignment, TF direction, footprint, global/local costmaps and
planned path are correct:

```bash
ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py \
  enable_motion:=true protocol_version:=v3 robot_version:=2.0
```

Nav2 is limited to measured speeds of `0.30 m/s` in X, `0.10 m/s` in Y and
`0.25 rad/s` in yaw. The lower lateral limit and stronger forward/path-alignment
costs keep the front-mounted MID360 facing approximately along the direction of
travel. The V2 bridge maps translation through direction-specific lookup tables,
without an additional linear scale. The yaw raw
command is multiplied by `0.538` because direct feedback showed an angular gain
of about `1.86`. Translation below `0.02 m/s` is zero; other nonzero translation
uses a `0.427` raw-command breakaway while the chassis is stationary.
The bridge consumes Nav2's final `/cmd_vel` output so path tracking uses the
open-loop velocity smoother and recovery commands also reach the chassis.
The controller is Nav2's `nav2_mppi_controller::MPPIController` with the omni
motion model. MPPI samples its default `2000` rollouts over `56` prediction
steps, scores them with six critics and applies the cost-weighted average of the
best candidates. A `temperature` of `0.25` sharpens that weighting so the
lowest-cost rollout wins decisively instead of the controller blending
near-equal candidates, and `gamma: 0.015` keeps the remaining jitter in check.
Speed limits are `0.30 m/s` forward, `0.10 m/s` lateral and `0.25 rad/s` yaw, and
`vx_min: 0.0` still rules out reverse trajectories. Humble's MPPI exposes no
acceleration limits, so the former DWB `0.80 / 0.80 / 0.40` acceleration and
deceleration envelope is enforced by the open-loop velocity smoother.
`GoalCritic` (`25.0`) dominates inside `4.0 m` so the approach does not
degenerate into an arc, while `PathFollowCritic` and `PathAlignCritic` keep the
front of the robot facing the direction of travel. Fixed positive recovery spins
are disabled. Rear-path alignment follows the shortest signed heading error after
replanning, retaining its previous direction only inside a narrow `0.05 rad` tie
region around pi. Lateral commands below `0.08 m/s` are converted into
turn-then-forward motion at the hardware boundary:
the chassis only stops for alignment above `0.35 rad`; otherwise it sends the
command magnitude as forward speed while turning. The full `0.10 m/s` lateral command remains available when MPPI
needs a decisive obstacle sidestep. Within `0.30 m` of the goal, a pure final
yaw adjustment retains normal turn speed while the error exceeds `30 deg`, then
uses the shortest signed error at `0.08 rad/s` for fine adjustment and stops
inside the configured `0.10 rad` tolerance to avoid overshoot-driven oscillation.
Global planning uses Smac 2D with a `4.0` traversal-cost multiplier. Both
costmaps retain a `0.50 m` inflation radius with a slower `0.6` cost decay, and
`ObstaclesCritic` adds a repulsion term on top of the costmap gradient, so an
open detour is preferred over a shorter path along an obstacle whenever the map
offers one.
It publishes `/yaw_tracking_status` and logs the final-plan yaw, localization
yaw, normalized yaw error, plus desired/raw/measured X, Y and yaw velocities.
The bridge requests whole-robot software power once, when the first valid
nonzero navigation command arrives. It never powers the whole robot off during
normal stops, command timeouts, relocalization, localization/odometry faults or
shutdown. Those paths send zero chassis velocity instead, while the serial
layer's 250 ms command watchdog remains active. A localization jump holds zero
velocity and permits one guarded automatic recovery between manual pose resets:
alignment must remain converged and healthy, ten consecutive poses must remain
continuous for at least five seconds, odometry must be fresh, and measured
chassis speed must be stationary. A second jump stays latched until an accurate
RViz **2D Pose Estimate** is supplied. Competing downstream `Teleop/cmd_vel`
publishers remain latched until restart. The continuous-rotation watchdog re-arms
only after the rotation request has stopped for five seconds.

For V3, the serial node requires a valid feedback frame before accepting the
software-power request. It first copies the current pelvis, arm, waist and head
positions into the outgoing command and clears chassis velocity, joint velocity
limits and torque commands so enabling navigation does not command a zero-pose
jump.

The live body-frame Patchwork++ separator uses the measured `0.15 m` sensor
height, a `0.05-15.0 m` processing range, a `0.02 m` patch distance threshold,
and a `0.10-1.80 m` obstacle-height window above the nominal floor, followed by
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
