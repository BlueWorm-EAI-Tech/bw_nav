# ESDF forward recovery for Nav2 Humble

`esdf_forward_recovery` is an `ament_cmake` package for an **omnidirectional** base. It registers `esdf_forward_recovery/ForwardRecovery` with `nav2_core` and serves `nav2_msgs/action/DriveOnHeading` from the existing lifecycle-managed Nav2 Behavior Server. No separate velocity publisher node is required.

## Integration

Merge the [example parameters](config/recovery_example.yaml) into your Nav2 config. The footprint must be the measured chassis convex hull in `robot_base_frame`. Set `sensor_frame` to the scan frame whose +X is boresight. Append `esdf_forward_recovery_bt_node` to `bt_navigator.plugin_lib_names`; replace a reverse recovery branch with:

```xml
<EsdfForwardRecovery distance="0.65" speed="0.16" time_allowance="8.0"/>
```

The relative action name is the plugin ID, `esdf_forward_recovery` in the example. The BT `server_name` port can override it. `target.x` on the ROS action is a positive requested path length, not a signed X displacement. The action rejects other `target` components, concurrent goals, and invalid distances, speeds, and durations. Example diagnostic command (do not run concurrently with another base owner):

```bash
ros2 action send_goal /esdf_forward_recovery nav2_msgs/action/DriveOnHeading \
  '{target: {x: 0.65}, speed: 0.16, time_allowance: {sec: 8}}' --feedback
```

Remap the Behavior Server's relative `cmd_vel` (`geometry_msgs/msg/Twist`) into the existing exclusive actuator arbitration chain. While recovery owns the actuator, preserve the commanded direction or replace it with zero; do not blend it with another controller's command. Configure the arbiter and base watchdog to stop upon ownership revocation or missing commands; the Behavior Server sends zero before terminal results and immediately on accepted cancellation. Tune `braking_deceleration` to a conservative lower bound on actual braking, and `command_latency` to an upper bound on transport, arbitration, actuation, and command-loss watchdog latency. The behavior also includes one control period and the state timestamp age in its reaction horizon.

## Inputs and route checks

- `/esdf_work/field` and `/esdf_work/visibility` are reliable, volatile `nav_msgs/msg/OccupancyGrid` topics. Both must have the same stamp, frame (`odom` by default), resolution, dimensions and origin. Field bytes are **signed centimeters**, clipped at ±100; the field alone does not indicate unknown space. Visibility is 0 observed free, 100 obstacle, −1 unknown. The behavior fails closed on missing or stale coherent inputs.
- `/odom` must describe the configured base in the local tracking frame and report twist in its child frame. The behavior samples base and sensor TF at the same odometry timestamp; the bounded history tolerates normal delivery order differences but never extrapolates TF. Both ROS-time and steady-time age are checked.
- The planner ranks fixed-yaw translations by footprint ESDF clearance. It tests straight rays first, then a bounded two-segment search if none is clear. Both segments obey body-frame `vx >= 0` and a separate sensor-frame azimuth gate of ±(90° − `fov_margin_deg`). A two-segment route commands zero at the corner, waits for odometry to confirm a stop, and rechecks the second leg before continuing. It never commands rotation.
- Route selection and the second-leg recheck use a continuous polygon sweep against every intersected cell, including the footprint interior. Unknown space is inadmissible except for the portion already continuously covered by the original chassis. The exception never applies to an obstacle, negative ESDF, or off-grid space.
- The behavior does not recheck a braking envelope before each velocity command. A new obstacle during a leg is not independently vetoed by this behavior's planner. The target-distance braking speed cap, exclusive command arbitration, downstream protections, cancellation, deadline, input freshness, FoV and fixed-heading tracking limits are unchanged. Route and stop decisions are logged by the Behavior Server.

## Verification

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths esdf_work/recovery --packages-select esdf_forward_recovery \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select esdf_forward_recovery --return-code-on-test-failure
colcon test-result --verbose
```

Planner tests exercise geometric checks directly. The ROS launch test activates the real Humble Behavior Server and controls the map, TF, odometry and an ideal planar test plant to exercise the registered action. This isolates the recovery logic; it does not replace calibration or end-to-end testing with the target drivetrain and real sensor coverage.
