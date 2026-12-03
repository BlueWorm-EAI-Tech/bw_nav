# Cloud-to-costmap observation

Start navigation first, then run this from a second terminal on the same host
with the same ROS_DOMAIN_ID and RMW_IMPLEMENTATION:

```bash
cd ~/nav_1/nav
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tools/costmap_latency_probe.py --duration 120
```

The defaults watch `/livox/lidar`, `/cloud_registered_body`,
`/obstacle_points_fov`, `/local_costmap/costmap` and
`/global_costmap/costmap`. The last two must be `nav_msgs/OccupancyGrid`
(do not substitute `/costmap_raw`, which has a different message type).
Use `--help` to change topic names or set `--output-dir` to a **new** directory.
By default files are written under
`monitor_logs/costmap_latency_YYYYMMDD_HHMMSS/` relative to the working
directory. The directory contains `cloud_to_costmap.csv` (one row per body
cloud, blank for unmatched stages) and `summary.json` (counts, invalid stamps,
out-of-order callbacks, sampling duration and topic names). Ctrl-C preserves
the portion already collected. Nothing is published by this probe.

The two cloud-to-cloud intervals pair by LiDAR header stamp and measure
time between callbacks in **one** observing process. Livox uses scan start
while FAST-LIO uses scan end; the script estimates the scan period from Livox
stamps (100 ms fallback when too few samples exist). A 30 ms matching
tolerance is used. Callbacks that arrive in reverse order are excluded.

Costmaps publish periodically (local 5 Hz, global 2 Hz in the current
`nav2_omni.yaml`) and do **not** identify the source cloud. Values named
`*_publish_ms` are the time between observing a particular FOV cloud and
observing the *next* costmap publication within two seconds. Multiple clouds
may map to the same publication, a publication may contain an older cloud, and
DDS transport and the observer's own scheduling contribute to the number.
They are **not** per-cloud costmap callback time or proof that a given cloud
was incorporated. A blank cell means no valid matching observation, not 0 ms.
To measure exact per-frame internal processing, add tracepoints in Nav2's
obstacle/STVL update path; this passive tool does not alter navigation.
