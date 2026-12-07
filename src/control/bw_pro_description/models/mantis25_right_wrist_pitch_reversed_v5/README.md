# Mantis 2.5 right wrist pitch reversed — v5

Opt-in successor to the current action-planning v4 model. This does not replace the repository's Pro 1.0/2.0 models, launch defaults or hardware sign maps.

## Model and provenance

- Entry: `mantis25_light_description/urdf/Mantis2.5_light_collision.urdf`.
- Authoritative planning source: `mantis25_right_shoulder_yaw_mirrored_v4/model/mantis25_light_description`, corroborated by action-planning session `20261119_143853_dff8ab` and the latest action's `model_urdf`; byte-identical frozen copy in `pqmzxx/mantis-action-planner` commit `7f50d28`.
- `baseline_v4.urdf` preserves the exact prior XML, SHA256 `93af40bbb720edacdb7da931b9f450c81c5eb510baf1225b61a27692dd82c685`.
- Only XML change: `R_Wrist_Pitch_Joint` axis `-0.0464845023913 -0.0451196193935 0.99789949944` → `0.0464845023913 0.0451196193935 -0.99789949944`.
- All origins, zero transforms, geometry, inertias, other axes (including left wrist pitch and mirrored right shoulder yaw), limits and package URIs remain unchanged. The right pitch interval is already symmetric, so sign migration leaves it unchanged.
- `frame_rebase.json` and package `collision_manifest.json` are inherited historical geometry/proxy provenance, not fresh certification.

## Assets and use

The 1235 collision STL files are in Git. The 28 **original full-resolution visual STL files**, including a 166 MB mesh that exceeds GitHub's normal blob limit, are supplied in this repository's `mantis25-right-wrist-pitch-v5` Release, not substituted with preview meshes. Run:

```bash
python3 fetch_visuals.py
python3 verify_model.py
```

The asset manifest pins archive/per-file hashes. The archive is byte-identical to the source planner's `model-v4` visual asset because geometry did not change. The downloader restores original package paths; Git checkout alone requires this download before model loading. This local delivery already has the visuals restored.

This is a version-scoped ROS package, not a replacement for the root `bw_pro_description` package. Select its URDF/package directory explicitly in future offline planning. For ROS installation, explicitly select this package source directory as the colcon base path (root repository package discovery does not install this nested opt-in package). No ROS build or deployed runtime loading has been tested here.

## Coordinate migration / safety boundary

For only `R_Wrist_Pitch_Joint`, `q_v5=-q_v4`; apply the same sign to dq, ddq, jerk and generalized effort. Other coordinates stay identical. Preserve old action documents and create versioned migrated copies. Planner IK must load v5 and take starts/seeds in v5 coordinates; do not flip output back while solving against v5. This publication does not change a planner global default, serial hardware mappings or robot configuration. No hardware was actuated. Integration with driver command/feedback conventions remains unverified and must be selected explicitly, once, at an audited boundary.

`verify_model.py` proves exact single-axis XML replacement, complete tree FK equivalence at zero, six nonzero right-pitch values and 100 seeded random in-limit configurations, and validates every referenced binary STL. `VALIDATION.json` records actual results (107 configurations, 3103 link transforms; tolerance 1e-12). This is model equivalence/asset integrity, not fresh collision, physics or hardware acceptance.
