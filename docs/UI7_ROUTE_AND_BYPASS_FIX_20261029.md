# UI7 Path Continuity and Bypass Recovery Fixes

## Scope and On-Site Conclusions

Branch: `codex/navigation-environment-snapshots`. Changes cover Nav2 Controller
integration, UI7 BT, Worker communication, and NeuPAN bypass; CogNav, UI8, chassis/arm drivers are unchanged.

Earlier field observations showed movement at low speed with interruptions, followed by another stop.
Stop sampling showed localization READY, Worker RUNNING, and Guard permission, while NeuPAN kept returning
`stop=true / bypass_valid=false / bypass_phase=final` about 1.01 m from the goal.
The original route also reported route_clear; this does not directly implicate an overly conservative final collision check.

This fix changes no speed limits, avoidance distances, or fault timeouts. **Independent builds, data checks, and isolated tests
do not establish physical acceptance; path quality, speed, traversability, and stopping distances require field validation.**

## Behavior Changes

1. Replanning within one accepted navigation request uses
   `/update_follow_path` bound to the current FollowPath identity, avoiding termination/reauthorization every second. Timestamp changes alone
   do not update paths. Actual changes still use filtering, revisions, and Guard handshakes.
2. Controller applies updates in its control loop; service callbacks validate identity, endpoint, and geometry and enqueue the latest path.
   Execution completion clears the queue. Updates retain goal-checker state; cancellation, faults, and genuinely new goals
   still stop and terminate identity. Service acknowledgement is not motion permission.
3. Exit bypass after at least 0.6 s of clear original route, robot distance at most 0.15 m, heading error at most
   0.35 rad, unambiguous route matching, and passing existing reference-trajectory clearance checks.
4. While beside the route, select a forward rejoin point only after the rotate–translate–realign connector passes robot-polygon
   swept checks. Direct endpoint connections cannot replace global-route following.
5. In `final`, face the position target first; safe in-place rotation can satisfy progress through heading improvement.
   Candidates report solver exceptions, clearance, first-step motion, progress, and specific rejection reasons.
6. After 0.8 s without valid candidates, rebuild the guide at most twice; persistent failure reports
   `bypass_recovery_exhausted`. Waiting no longer falsely reports CLEAR; existing progress checking exits through bounded infeasibility,
   and the upper BT retains at most its original single replanning retry. Fatal faults do not recover automatically.

## Interfaces and Collaboration Constraints

`UpdatePath` is optional and new. Requests include server boot identity, accepted FollowPath UUID,
and new path; changed endpoints require a new FollowPath. It creates no tasks, arms nothing, and clears no faults.
Clients must retain the current Action and fulfill owner renewal/cancellation obligations.

CogNav is unchanged; direct FollowPath retains new-UUID preemption semantics.
CogNav integration follows `COGNAV_NAVIGATION_HANDOFF_20261029.md` and
`packages/navigation_neupan_bridge/EXECUTION_OWNERSHIP.md`; never fabricate/publish
Worker results, execution contexts, or Guard grants. Do not mix old/new runtime, Controller, or BT plugins.

UI7 BT distinguishes updates using parent pose/poses paired with accepted paths; requests with identical content and headers
cannot be distinguished through those ports alone. For independent execution, cancel and await completion or use a new
timestamped parent request. Resubmission after cancellation always starts new execution.

## Minimum On-Site Acceptance

First check periodic jerking on short open paths, then single-obstacle bypass/rejoining, followed by
real blockage, cancellation, and new goals. Compare final zero-velocity fraction, execution UUIDs across updates, candidate rejection
reasons, path revisions, and solve times. On-site personnel control emergency stops; maintenance tools send no goals automatically.

## Validation and Deployment Record

- Build source: `1a2be6b5ea129b04c4b06061cb2e658fb68e5d0a`; eight packages independently built,
  `BUILD_TESTING=OFF`; UI7 release `20261029-unified-03`.
- Eight bypass checks, including actual solver, and 16 Worker fault checks passed.
- Three final-release isolated cases with real Navigator/Controller/Worker/smoother/Guard
  passed: continuous replanning, invalid-update rejection, new-goal preemption/old-owner replay isolation.
  Nine global plans retained one execution UUID; path revision 1→2; measured steady-state zero-velocity fraction 0%.
- One real-solver auto-arm/fatal-stop case passed; all final bundle solver-origin checks passed.
- No chassis drivers; ROS Domain 192. Velocity outputs are not physical motion evidence.
- Existing intermittent ROS Action acceptance-response timeouts still occurred; this fix does not resolve them.
- After on-site stop confirmation with emergency stop held, UI7 switched and started. All 540 startup velocity samples were zero;
  localization was BOOTSTRAP without map→base_link, no fatal fault occurred, and automatic arming still awaited localization.
  RViz was restored using the current desktop environment. Complete initial localization before physical acceptance; this cannot be reported as
  "navigation operating normally". Maintenance sent no goals and changed no localization-convergence thresholds.
