# RoboCup Robot Navigation Integration Guide

For task planning, vision, arms, chassis, and testing teams: navigation calls, source entries, troubleshooting. Verified 2026-11-16.

## 1. Versions and Responsibilities

The current navigation button selects this robot release:

```text
/home/rpp/neupan_failstop_ws/robustness/bundle-motion-c0913d8
```

Release source is `c0913d8`; robot sources are `/home/rpp/r1_navigation`. Later `main` commit `bc9b179` is not deployed. **Editing/building sources does not automatically change button-launched versions.** This guide describes the release, not whether navigation is currently running.

Navigation accepts goals, generates paths from maps/localization, computes NeuPAN local trajectories, and commands chassis motion. Task modules select goals/manage sequencing/results; arm/chassis modules own their devices/state interfaces. Navigation does not choose competition objectives independently.

## 2. Startup and Preparation

1. Prepare chassis, localization, front/rear lidar, arm drivers, and maps under field procedures; ensure surroundings permit motion.
2. Use the robot UI navigation button. Entry checks release integrity/conflicting navigation; never start a second stack concurrently.
3. After localization restart, set initial pose under field procedures and verify map position/orientation; process startup is not localization readiness.
4. Verify `/navigate_to_pose` availability before sending field-approved goals.

Read-only checks:

```bash
ros2 action list -t
ros2 topic list -t
ros2 topic info -v /odom
ros2 topic info -v /r1_localization_health
ros2 topic echo /r1_localization_health --once
ros2 topic echo /r1_collision_guard/status --once
ros2 topic echo /neupan_controller_status --once
```

Topics may be silent before nodes start/publish, and `echo --once` waits; Ctrl+C cancels waiting. One healthy topic does not establish full-chain readiness.

## 3. Sending Goals from Task Modules

Use ROS 2 action `/navigate_to_pose`, type `nav2_msgs/action/NavigateToPose`, with `PoseStamped` goals:

- Usually frame `map`; `x`, `y` in current-map meters.
- Planar `yaw` in radians; quaternion `z = sin(yaw/2)`, `w = cos(yaw/2)`, with zero `x`, `y` components.
- Supply current timestamps and frames consistent with localization.

The following sends a real motion goal and illustrates syntax only; replace coordinates with field-approved values first:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 2.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}' \
  --feedback
```

Wait for the server, check acceptance, handle feedback/final results. Codes 4/5/6 mean success/canceled/failed. **Zero velocity does not mean arrival.** Current tolerances: 0.10 m position, 0.05 rad orientation. Higher precision requires an upper-layer alignment process.

Task modules manage goal sequencing/failure policies. Explicitly handle old-goal cancellation/termination before replacements; concurrent goals do not automatically queue.

### Python Example

Save as `send_nav_goal.py` and run `python3 send_nav_goal.py` in a ROS 2 terminal. It sends actual goals; change coordinates first. Competition code also needs task-appropriate feedback, cancellation, and timeouts.

```python
import math
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose


def main():
    rclpy.init()
    node = Node('robocup_navigation_client')
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    try:
        if not client.wait_for_server(timeout_sec=5.0):
            node.get_logger().error('Navigation action unavailable')
            return
        x, y, yaw = 1.0, 2.0, 0.0  # Replace with field goal coordinates: meters, radians
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent)
        handle = sent.result()
        if handle is None or not handle.accepted:
            node.get_logger().error('Goal was not accepted')
            return
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result)
        node.get_logger().info(f'Navigation ended with status: {result.result().status}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

## 4. Module Integration Agreements

| Module | Interface | Considerations |
| --- | --- | --- |
| Task planning | `/navigate_to_pose` Action | Record goal/task IDs; handle acceptance, feedback, success, cancellation, failure. |
| Vision | Goal pose, frame, timestamp | Transform into `map`; distinguish object positions from robot destination/orientation. |
| Arms | Driver joint states/TF for both arms | Current entry uses 3D self-echo filtering; poses, occlusions, tools matter. Unconfigured tools are not assumed covered. |
| Chassis | `/odom` and velocity execution | Final output usually `/cmd_vel`; coordinate remote/navigation authority to prevent competing commands. |
| Testing | Maps, localization, navigation state, lidar | Record goals, times, robot/arm poses, actual obstacles, Action results. |

The release defaults to front Livox/rear 2D lidar. Occlusions/blind spots prevent assuming all directions/heights are observed. Configured forward/reverse maxima are 0.7/0.3 m/s; actual speed depends on planning/control.

`/neupan_path`, `/neupan_goal`, `/neupan_planner_result`, `/neupan_execution_context` are internal coordination/diagnostic interfaces. Upper layers submit Actions, not direct internal-topic or `/cmd_vel` messages replacing tasks.

## 5. Code and Launch Scripts

Main locations:

| Location | Purpose |
| --- | --- |
| `/home/rpp/r1_navigation` | Main sources; inspect with `git status -sb`, `git log -1 --oneline`. |
| Bundle `tools/starterbutton/start_navigation_high_sampling_neupan.sh` | Checks environment/packages/processes, then invokes ROS launch. |
| Bundle `install/navigation_2d/share/navigation_2d/launch/local_and_nav_high_sampling_controller.launch.py` | Combined localization/navigation entry used by the script. |
| Source `packages/navigation_neupan_bridge/launch/r1_neupan_hw1_motion.launch.py` | Hardware navigation, lidar, arm-related node configuration. |
| Source `packages/navigation_neupan_bridge/config/planner_r1_hw1.yaml` | NeuPAN parameters; actual values are in the same-named bundle file under `install/navigation_neupan_bridge/share/navigation_neupan_bridge/config/`. |
| Source `packages/navigation_neupan_bridge/config/nav2_params_r1_neupan_hw1.yaml` | Nav2/goal tolerances; actual values follow the bundle install file. |
| Source `packages/r1_neupan_integration/r1_neupan_integration/n1_16_node.py`, `n1_15_whole_core.py` | Bridge/isolated planner; bundle Python equivalents are under `install/r1_neupan_integration/lib/python3.10/site-packages/r1_neupan_integration/`. |
| Bundle `third_party/NeuPAN/neupan/` | Actual release NeuPAN code; same-named source directory may be another version. |
| Source `packages/navigation_neupan_bridge/src/r1_arm_self_filter_3d_shadow.cpp` | 3D arm self-echo filtering; release runs the compiled equivalent. |

Prefer the UI. These commands directly launch a **fixed release** and real navigation processes, bypassing button pointer/manifest checks; they are not the daily entry. Check for conflicts first:

```bash
bash /home/rpp/neupan_failstop_ws/robustness/bundle-motion-c0913d8/tools/starterbutton/start_navigation_high_sampling_neupan.sh
```

The script defaults to dual lidar/3D arm filtering without starting arm drivers, using `/home/rpp/rpp_ws/config/r1_hw1_calibration.json`. It remains foreground and cleans its process group on exit. Coordinate navigation shutdown/remote takeover under field procedures.

Inspect source/release parameters:

```bash
cd /home/rpp/r1_navigation
git status -sb
git log -1 --oneline
cat /home/rpp/neupan_failstop_ws/robustness/bundle-motion-c0913d8/install/navigation_neupan_bridge/share/navigation_neupan_bridge/config/planner_r1_hw1.yaml
```

Navigation maintainers centrally manage source changes, builds, bundles, and version switches; do not edit existing bundles directly.

## 6. Troubleshooting Reports

- **No motion after goal**: Check Action acceptance/feedback/results, localization, coordinates, nodes, Controller state; do not just resend goals.
- **Reversing near obstacles**: Check rear lidar, mounting occlusions/blind spots, actual obstacles/scans. Stop/remote takeover follows field authority procedures.
- **Obstacle points in open space**: Compare raw/filtered clouds and actual arm poses with timestamps; do not assume self-echo immediately.
- **Still stuck after remote escape**: Confirm remote authority released; record old/new tasks and localization for maintainers.
- **Startup conflict/integrity failure**: Preserve full terminal output for maintainers; do not bypass checks.

Include time, goal pose/orientation, Action status, robot/arm poses, actual obstacles, remote-control use, startup logs, and available bags/screenshots. This is not a physical-validation report; recheck after release switches.
