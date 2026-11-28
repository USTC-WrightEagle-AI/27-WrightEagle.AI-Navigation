# UI Navigation 7 Source Synchronization (2026-10-09)

Sources currently used by robot UI "7.Dual-Lidar NeuPAN Navigation" were synchronized into version control, based on main commit 29200aa0aceacf1d722795f73b8d3577d0529fdc.

## Actual Launch Chain

- UI configuration: `~/rpp_tools/starterbutton/.starterButton/config/config.json`; Navigation 7 injects `RPP_NEUPAN_SCAN_SOURCE=dual RPP_NEUPAN_USE_MESH_SELF_FILTER=true`.
- Entry: `~/rpp_tools/starterbutton/.bin/start_navigation_high_sampling_neupan.sh`.
- The script sources `~/.rpprc`, `/opt/ros/humble`, and `~/rpp_ws/install/local_setup.bash`.
- Launches `navigation_2d/local_and_nav_high_sampling_controller.launch.py` with `local_controller_mode:=neupan`, entering `local_and_nav_high_sampling_neupan.launch.py`.
- Navigation sources: `~/rpp_ws/src/application/navigation_2d`; NeuPAN, bridge, dual-lidar, and guard sources: `~/rpp_ws/src/application/neupan_migration`.
- `tools/starterbutton/` retains the Navigation 7 entry, two helpers, and a button configuration excerpt. This is source documentation only; no launch scripts were run.

`docs/navigation7_source_manifest.json` records origins and SHA-256 for selected navigation packages, NeuPAN core, and three entry files. Files matched individually after synchronization; existing helpers absent from the source directory were retained. The manifest does not establish complete install binary identity.

## Main Changes from the Old Repository

- The bridge republishes paths when a new start is over 0.15 m from the old route, advancing path/goal revisions together and improving rejoining after deviation.
- Python adds authoritative path-goal mode and regressions for goal/path arrival order, reducing context revision mismatch.
- Adds latest-input scheduling, bidirectional command stabilization, gear changes, and path validation.
- Extends arm geometry projection, lidar self-echo filtering, dynamic footprint synchronization, and passage clearance diagnostics.
- Updates localization health monitoring, guarded recovery state, and local/global costmaps.
- Checks real dual-arm state streams automatically before navigation; adds matching scripts/tests.

This archives the current robot engineering version; it is not a new research algorithm or completed strong-baseline research acceptance.

## Research Reuse Considerations

1. Path updates still mainly compare the new start against the old route, not substantive future-route differences. Left/right route changes with the same goal and a start near the old route need dedicated validation.
2. This is an Ubuntu 22.04/Humble project. Ubuntu 24.04/Jazzy requires isolated migration; synchronization does not establish a successful Jazzy build.
3. Retain current R1 physical parameters/deployment constraints. Research profiles need fixed public geometry and uniform motion/evaluation protocols. Integrated DUNE weights matching Limo weights still require geometry validation.
4. UI entry depends on vendor robot descriptions, calibration, lidar/chassis drivers, external localization, and maps. Synchronization does not make these portable experimental dependencies.
5. Stabilization, protection, and recovery change execution behavior; configure comparisons fairly and record intervention.

## Validation Performed

- `git diff --check` passed.
- Syntax parsing passed for 120 Python sources; `bash -n` passed for two shell entry files.
- Six offline checks passed on synchronized sources using Humble and the existing Python environment: latest_input_scheduler, command_stabilizer, path_validation, n1_gear_context, n2_scan_self_filter, nav2_goal_order.
- Navigation was not launched and no motion/joint commands were published; physical closed-loop performance was not reaccepted.
- Four C++ packages built in isolation under Humble: navigation_2d, navigation_neupan_bridge, r1_lidar_preprocess, r1_collision_guard. Separate build/install directories in `/tmp/r1-navigation-sync-validation/` did not replace deployed workspaces.
- All 10 new bridge/guard gtests passed; Python package runtime dependencies still use the existing machine environment.
- All 364 source/entry files in the manifest were rechecked before commit; repository snapshot and source hashes matched.

Runtime logs, captures, Python runtime reports, and local calibration files were excluded from this commit.
