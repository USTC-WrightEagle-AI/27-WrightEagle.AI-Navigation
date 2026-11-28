> Interface update, 2026-11-02: New candidates use `r1_neupan_worker_health_v2`; see the [solver failure recovery implementation report](UI7_SOLVER_RECOVERY_IMPLEMENTATION_20261102.md) for recovery semantics and compatibility. The old `v1` description applies only to old releases. Production CogNav adapters were not modified. Adapters accepting only `v1` must be upgraded in coordination with CogNav maintainers before connecting to a new release; incompatibility must not be ignored. Physical acceptance remains incomplete.

# R1 Navigation Status and CogNav Integration Technical Guide

Date: 2026-10-29

Audience: CogNav decision/ROS 2 interface maintainers and navigation maintainers

Applicable version: `codex/navigation-environment-snapshots` branch; UI7 release `20261029-unified-03`

## 1. System Status and Scope

This version also fixes scheduling exceptions caused by NumPy booleans in semantic JSON messages, without changing planner numerics, commands, or fault criteria.

Navigation implements NeuPAN solver process isolation, execution identity binding, upstream task validity checks, control authorization, and fault/timeout stopping in a buildable standalone release. Production CogNav has not yet adapted to these mechanisms; the complete CogNav–navigation–chassis chain has not passed integration testing.

**The fixed version has not passed physical navigation acceptance; its effectiveness remains unverified.** Earlier versions moved on site but showed low speed, jerking, and renewed stalls. These path-update and bypass-exit fixes do not establish resolution. Path following, avoidance, sustained stability, physical fault stopping time/distance, and the previous stall unaffected by resending goals remain unconfirmed. Implementation, successful builds, and isolated tests do not prove those physical outcomes.

| Item | Current Status | Integration Implication |
| --- | --- | --- |
| Navigation code/release | Implemented and built from fixed source versions | CogNav must follow this protocol and avoid mixing old control components |
| UI7 | Standalone release; automatically armed after localization and Guard readiness; goal-motion acceptance incomplete | Entry-point configuration does not establish on-site acceptance |
| UI8 | Independent legacy navigation entry | Outside this integration scope; prevent competing chassis control |
| Production CogNav adaptation | Incomplete | Existing `/follow_path` calls are not automatically compatible |
| Isolated validation | Component, protocol, and partial ROS 2 chain evidence | Supports only tested mechanisms under tested conditions |
| Physical validation | Incomplete | Navigation quality, reliability, and physical stopping remain unverified |

Unresolved issues include startup communication response timeouts and intermittent Worker health timeouts; on-site localization, complete launch configuration, and shutdown exceptions also need review. Treat these as known navigation limitations before CogNav integration, rather than bypassing them by resending goals or relaxing deadlines.

## 2. Architecture and Responsibility Boundaries

```text
CogNav decision program
  │ Reference path and parent-task validity
  ▼
CogNav ROS bridge
  │ FollowPath Action, execution ownership confirmation, cancellation, and status observation
  ▼
Nav2 ControllerServer / NeuPANController
  │ Path context with execution identity
  ▼
Worker supervisor ── IPC ── NeuPAN solver subprocess
  │ Solver results for the current task
  ▼
NeuPANController → velocity smoother (when enabled) → final Guard → /cmd_vel → chassis driver
```

CogNav owns decisions, reference paths, and whether tasks should continue; navigation owns local solving, velocity generation, authorization, and fault handling. CogNav submits paths through Actions, without driving the chassis directly or taking over internal result/authorization topics.

| Component | Current Responsibilities and Behavior |
| --- | --- |
| Worker supervisor | Runs the solver in a subprocess; publishes health; propagates solver/process/protocol faults and retains the first fatal fault |
| NeuPAN solver | Generates local trajectories/velocities from paths, scans, and robot geometry; retains scanning, self-filtering, and avoidance |
| ControllerServer | Uses actual FollowPath goal handles as execution identities; manages start, cancel, preemption, completion, and failure |
| NeuPANController | Checks result identity/time, upstream task validity, and Guard handshake; periodically publishes execution status |
| Final Guard | Independently checks authorization, Worker/results, command age, odometry, localization, and limits; outputs zero if requirements fail |
| Nav2 BT | Manages FollowPath, ownership renewal, and bounded retries through Nav2; direct CogNav clients must implement equivalent obligations |

HW1 removes the final Guard's additional obstacle geometry check with `collision_check_enabled=false`. **The Guard node remains mandatory in the velocity chain**, retaining authorization and fault/timeout handling under node name `r1_collision_guard`. NeuPAN avoidance, dual-lidar inputs, and mesh self-filtering remain; actual avoidance still needs physical validation.

## 3. Behavior Changes Relevant to CogNav

### 3.1 Action Acceptance and Motion Permission Are Separate

Accepted FollowPath means only that navigation accepted the request. Nonzero velocity additionally requires arming, upstream ownership confirmation, valid current results, valid localization/odometry, and Guard authorization.

An accepted Action without motion does not by itself indicate a hung solver. Check execution status, first fault, ownership confirmation, solver results, and Guard stop reasons together.

### 3.2 Bind Paths, Results, and Authorization to Actual Execution Identity

Navigation binds the actual Action UUID, control-component boot identity, and path/goal revisions. Old-goal results, old-process messages, and duplicates cannot authorize the current goal.

Worker heartbeats and solver-result freshness are checked independently. A live supervisor does not prove solver output or permit old results; republishing results cannot extend their validity.

### 3.3 Fatal Faults Are Latched

FATAL marks a runtime state that cannot automatically recover. New goals, repeated paths, bridge recreation, or renewed health messages cannot clear it. Automatic Worker replacement and fault recovery are disabled.

Distinguish normal cancellation, completion, and retryable failures from FATAL. After FATAL, CogNav must stop new plans, retain the original cause, and let navigation maintainers perform controlled recovery; repeated goals are not a recovery strategy.

### 3.4 Upstream Tasks Must Remain Valid

The CogNav bridge must confirm that it owns the current Action and that its parent decision task remains valid and requests execution. This is **owner lease renewal**.

A live bridge or timer alone is insufficient. Stop renewals after parent disconnection, expired inputs, cancellation, or task completion, preventing continued execution of stale paths.

## 4. ROS 2 Interface Contract

Names below reflect current release configuration. For namespaces/remaps, both teams must confirm complete mappings rather than relying on source defaults.

### 4.1 Path Execution Interface

| Item | Definition |
| --- | --- |
| Action | `/follow_path` |
| Type | `nav2_msgs/action/FollowPath` |
| `controller_id` | `FollowPath` |
| `goal_checker_id` | `general_goal_checker` |
| Navigation reference frame | Currently `map`; actual effective parameters take precedence |
| Client responsibilities | Validate path coordinates, finite numbers, valid quaternions, and required TF; manage requests, handles, cancellation, and terminal states |

CogNav must distinguish sending, accepted, executing, canceling, and terminal states. Response timeout does not prove rejection; a sent cancellation does not prove completion. Do not create duplicate executions while old requests remain unresolved.

### 4.2 Status Observation Interfaces

All following topics use `std_msgs/msg/String` containing JSON. Select messages by `schema` and validate fields, time, sequence, and identity. Missing, expired, or unparseable messages are not healthy status.

| Topic | Schema | Purpose |
| --- | --- | --- |
| `/neupan_controller_status` | `r1_neupan_execution_status_v1` | Plugin/execution status, identity, and fault latching; approximately 50 ms intervals, continuing after Action completion |
| `/neupan_worker_health` | `r1_neupan_worker_health_v1` | Worker boot identity, generation, status, and first fault; does not replace result validity checks |
| `/r1_collision_guard/status` | `r1_collision_guard_status_v1` | Final authorization and stop/fault reasons |
| `/r1_localization_health` | `r1_localization_health_v1` | Localization health alongside TF, odometry, and input freshness |

Key Controller status fields:

| Field | Meaning |
| --- | --- |
| `authority_boot_id` | Current ControllerServer execution authority boot identity |
| `controller_boot_id` | Current control plugin boot identity |
| `navigation_attempt_id` | Actual current FollowPath UUID |
| `sequence`, `monotonic` | Message sequence and same-host monotonic timestamp |
| `plugin_active`, `execution_active` | Whether the plugin is active and an execution exists |
| `run_armed` | Whether the current run is armed; UI7 sets true automatically after readiness |
| `fault_latched`, `fault_reason` | Whether a fault is latched and its reason |

Status topics provide observation, not motion authority. Other diagnostic schemas may share topics; arbitrary arrivals do not refresh goal state. Unexpected component boot or Worker generation changes require retiring old execution associations and reconfirming state.

### 4.3 Execution Ownership Confirmation: Owner Protocol

Publish on `/neupan_execution_owner`, type `std_msgs/msg/String`.

After obtaining an accepted goal handle, encode the 16 bytes of `goal_id.uuid` as a **32-character lowercase hexadecimal string** for `navigation_attempt_id`. Do not substitute CogNav plan IDs or generated UUIDs. Example: `bytes(goal_handle.goal_id.uuid).hex()`.

After obtaining both boot IDs for that UUID from fresh Controller status, the bridge sends:

```json
{
  "schema": "r1_neupan_execution_owner_v1",
  "authority_boot_id": "current ControllerServer boot identity",
  "controller_boot_id": "current control plugin boot identity",
  "navigation_attempt_id": "00112233445566778899aabbccddeeff00",
  "owner_id": "unique identifier of the current bridge instance",
  "sequence": 1,
  "monotonic": 123456.789
}
```

This illustrates structure only; runtime values must come from the actual goal and current processes.

| Constraint | Current Implementation |
| --- | --- |
| Initial confirmation deadline | Within 1 second of execution begin; not restarted when the client receives a response |
| Renewal freshness | Source timestamp age at most 0.5 seconds after confirmation |
| Suggested send interval | 0.1 seconds; recheck admission conditions before every send |
| Sequence | Strictly increasing positive integers; replay cannot renew a lease |
| Time | Finite and increasing; reception time cannot replace source time to extend validity |
| Identity | Must match current boot and actual Action; owner cannot change arbitrarily within an execution |
| Protocol errors | Conflicting contents at one sequence or conflicting owners may fault; late confirmation cannot clear a latched fault |

This protocol requires **the same operating system's monotonic/steady clock**. Do not use ROS time, UTC, or another host's monotonic values. If CogNav decisions run remotely, an on-robot bridge must verify parent-task validity before generating owner messages.

Before every renewal, check acceptance and active execution, absence of cancellation/exit, fresh matching component identities, valid parent-task lease, localization, and required observations. An unconditional independent heartbeat could retain execution authority after parent failure.

### 4.4 Management Services

| Service | Type | Semantics and Calling Boundaries |
| --- | --- | --- |
| `/neupan_controller/arm` | `std_srvs/srv/Trigger` | Arms the current run; UI7 does this automatically when idle, stopped, localization/Guard valid, and free of fatal faults. Retained for diagnostics; CogNav must not call redundantly |
| `/neupan_controller/can_retry` | `std_srvs/srv/Trigger` | Queries current retry permission; neither an arming command nor permanent permission |
| `/neupan_controller/revoke_uncertain_execution` | `std_srvs/srv/Trigger` | Revokes the current run when ownership is uncertain; run-wide latching may terminate newer goals, so it cannot replace ordinary cancellation |

Cancel the exact goal handle and track the final result. Stop owner renewal when cancellation starts; racing lease expiry may produce a fault terminal state rather than CANCELED. When execution is uncertain, follow agreed revocation/disconnection procedures instead of assuming the old goal disappeared.

## 5. Required CogNav Adaptation

The production entry `/home/rpp/cognav_ws/objnav_live_round3/robot_live` is maintained by CogNav owners. Compatibility with new navigation requires:

1. **Status admission**: Parse Worker, Controller, Guard, and localization status. Reject motion plans for missing, expired, faulted, or mismatched status and retain the first valid fault reason.
2. **Action identity association**: Bind actual accepted UUIDs to current Controller status; create new associations for new goals and retire old ones promptly after cancellation/completion.
3. **Conditional owner renewal**: Implement Section 4.3, conditioning renewal on parent-task and robot input validity; stop on parent, observation, or task failure.
4. **Cancellation/uncertainty handling**: Cover pending send responses, cancel waits, and bridge shutdown; do not blindly submit another path while old execution is unresolved.
5. **Separate faults and retries**: Stop new plans after FATAL. Use bounded retries with permission checks for ordinary failures; restarting CogNav alone cannot clear underlying faults.
6. **Diagnostics**: Record plan IDs, actual Action UUIDs, component boot identities, Action state, first faults, and latest status times to distinguish missing decisions, failed authorization, and execution failure.

`integrations/cognav/` provides an isolated reference for status observation, owner renewal, and cancellation, but **is not a release for direct replacement of production files**. CogNav maintainers must review differences and selectively adapt; full production driver compatibility remains unverified.

## 6. Change Authority and Collaboration Boundaries

| Scope | Maintenance Responsibility and Restrictions |
| --- | --- |
| CogNav decisions, parent leases, spool, ROS bridge | CogNav maintains these under the interface contract; semantic changes require agreement |
| Worker/IPC, result identity/time, fault latching | Navigation maintains these; CogNav must not mask faults, alter timestamps, or clear runtime state to resume motion |
| ControllerServer, NeuPANController, Nav2 BT, ownership/authorization | Navigation maintains these; do not bypass checks with old components or hide failures with infinite retries |
| Guard and velocity chain | Navigation maintains these; do not remove Guard, bypass smoothing/authorization, or add `/cmd_vel` publishers |
| UI7, releases, ROS setup, Python/solver dependencies | Navigation centrally maintains these; do not modify release/install, global setup, or shared virtual environments in place |
| Maps, localization, TF, calibration, models, mesh filtering, limits/timeouts | Adjust only with responsible maintainers; do not disable checks or relax deadlines merely to produce motion |
| Arming, fault recovery, chassis motion, physical acceptance | Coordinate on-site personnel and navigation maintainers; CogNav must not clear faults or restart the whole stack automatically |

CogNav must not publish internal `/neupan_execution_context`, `/neupan_planner_result`, `/neupan_motion_grant`, `/neupan_path`, or `/neupan_goal` messages. These may be observed read-only, not used to bypass Actions.

Smoothed mode internally uses `/neupan_nav2_raw_cmd_vel` and `/neupan_nav2_smoothed_cmd_vel`, ending at `/cmd_vel`; other profiles follow actual mappings. CogNav must not publish these velocities. Define exclusive task ownership among RViz/Nav2 BT, CogNav, and legacy UI8 to prevent simultaneous chassis control.

UI7 currently starts without release acceptance approval and arms automatically after readiness; ownership, authorization handshakes, and fault stopping remain enforced. **Startup permission neither establishes acceptance nor permits bypassing runtime checks.**

## 7. Integration and Physical Validation Requirements

Existing validation supports some protocol/fault-propagation behaviors, not complete on-site conclusions. Distinguish:

- Terminal Action state: Software task ended.
- Final zero velocity: Observed software output reached zero.
- Physical chassis stop: Requires real odometry, driver data, and on-site measurements; neither preceding item proves it.

First test both sides without chassis output: normal submission/completion, parent disconnection, stale inputs, cancel, preemption, Worker FATAL, old-goal replay, response timeout, and bridge restart. Record execution identity, first fault, Action result, and velocities for each case; node availability or heartbeats alone are insufficient.

After software integration and resolution of known navigation issues, arrange physical tests on site:

| Validation Item | Required Physical Outcome |
| --- | --- |
| Startup/localization | Correct components loaded, stable localization/TF, no conflicting velocity publishers |
| Normal navigation | Accept and stably execute paths; satisfy arrival, tracking error, and sustained-operation requirements |
| Avoidance | Expected behavior with real obstacles, robot geometry, and self-filtering |
| Cancel/preemption | Old tasks physically stop; new tasks inherit no incorrect authority |
| Fault handling | Physical stopping time/distance meet requirements after solver, source, or process failure |
| Recovery/rollback | Versions, configuration, and authority match after full restoration; no stale execution grants |

**None of these physical items currently count as passed. Tests must establish whether the new version improves stalls and delivers expected navigation.**

## 8. Version Identification and Integration Materials

| Item | Address or Identifier |
| --- | --- |
| Main repository | `https://github.com/Superandyfre/r1_navigation.git` |
| Collaboration branch | `codex/navigation-environment-snapshots` |
| Robot main source | `/home/rpp/r1_navigation` |
| UI7 release | `/home/rpp/neupan_failstop_ws/release_bundles/20261029-unified-02` |
| Release build source | `2787aa3f0ed88890a3bf0a6bddbf1c068512c0b4` |
| Release manifest | `releases/a-plus/manifest.json` inside the bundle |
| Version record | `docs/UI7_UNIFIED_VERSION_20261029.json` |
| Execution ownership protocol | `packages/navigation_neupan_bridge/EXECUTION_OWNERSHIP.md` |
| CogNav reference adapter | `integrations/cognav/README.md` and `integrations/cognav/robot_live/` |

Branches may advance. Record exact commits and actual release manifests on both sides rather than relying on "latest". Git lacks complete maps, environments, and installs; navigation maintainers provide restoration materials under `docs/restore.md`.

Before integration, CogNav provides driver/bridge versions, launch command/host, path frame, parent/input leases, cancel/retry policy, and Action/topic mappings. Navigation provides actual release identity, effective parameters, loaded component origins, localization/status samples, known issues, and site conditions. Agree on task exclusivity, disconnection, and recovery boundaries first.

## Path Update and Bypass Recovery Addendum

UI7 BT regular replanning now uses the optional `/update_follow_path` interface bound to the current FollowPath identity
(`r1_neupan_runtime/srv/UpdatePath`), avoiding execution termination every second.
Service acknowledgement only confirms queuing; actual path revision, matching Worker results, and Guard handshake remain required.
Endpoint changes, cancellation, and faults follow the existing flow. CogNav is unchanged and need not adopt this interface immediately.

Bypass recovery adds global-path rejoining, candidate rejection diagnostics, and bounded guide rebuilding; persistently invalid candidates report blockage
without reducing collision distances or increasing fault timeouts to force motion. See changes and acceptance scope in
[UI7 Path Continuity and Bypass Recovery Fixes](UI7_ROUTE_AND_BYPASS_FIX_20261029.md).

Fields, execution ownership, and restrictions on repeated identical parent requests are documented in
[Execution Ownership Protocol](../packages/navigation_neupan_bridge/EXECUTION_OWNERSHIP.md).
