# UI7 Navigation Robustness: Footprint Synchronization Recovery Progress

This change handles only fresh, present runtime footprint/costmap disagreement:
Enter zero-speed HOLD with at most a 1-second continuous/intermittent synchronization window. Footprint-only
recovery waits for two costmap confirmations and fresh post-recovery input instead of the full 3-second cold-start window.
Missing/stale inputs, localization jumps, and other exceptions retain original fault policies. After READY, Guard/Controller
require fresh inputs/results; Guard additionally observes zero on both velocity streams first.

Validation: Independent navigation_neupan_bridge/r1_collision_guard builds; three C++ test groups passed;
17 isolated Guard ROS tests passed; the real ControllerServer/plugin, smoother,
and Guard passed isolated HOLD/recovery tests with simulated Worker/sensors. These are not physical or actual
NeuPAN end-to-end acceptance. A real localization monitor with simulated TF, odometry, footprint, and costmap also
verified brief mismatch recovery/persistent latching, but has not joined the complete real-Worker chain.

Build/test logs: `/home/rpp/neupan_failstop_ws/robustness/`. ROS tests used isolated Domains 188/192
and test velocity topics only. UI7's release pointer was not switched and the chassis was not started; the active release lacks these changes.
Other robustness work remains unimplemented/unvalidated. Original uncommitted Clarabel experiments/incident logs
are preserved in an annotated Git stash, outside main; they are not validated solver fixes.

## Task-Level Exit for Persistent Solver Result Timeouts

Final Guard and Controller supervisors classify missing results beyond recovery budgets as `TASK_FAILED`:
Revoke/permanently retire old attempts/grants; accept new attempts only after explicit Action revocation.
Missing Worker health/authorization still takes fatal-latching precedence; late old results/grants cannot replay.
Controller ends FollowPath on this task-specific reason without permanently latching a healthy process.

Validation: 37 authorization tests, 18 ControllerExecution tests, and 17 isolated real-Guard ROS
tests passed. In an isolated real Controller/Guard/smoother/release-NeuPAN-Worker chain,
brief loss recovered the current task; sustained loss ABORTED it and a new goal produced velocity after recovery.
No hardware ran; outputs used test topics. An initial build used old release runtime headers, exposing continued
Controller latching. Clearing CMake cache, explicitly selecting candidate runtime paths, and checking compile flags
fixed build provenance and passed tests. Another run loaded old shared NeuPAN, causing incompatible interfaces; correcting PYTHONPATH
and retesting resolved it. Failures remain in robustness/reports. UI7 has not been switched.

## Initial Result and Path Revision Timeouts

Initial-result/path-revision timeouts fail and revoke only the current task; process/protocol faults latch independently.
Late results or repeated revisions cannot clear task failure; new tasks receive independent identities.

Validation: 18 ControllerExecution tests passed. The real NeuPAN Worker/Controller/smoother/
Guard isolated chain verified new goals after the full 40-second initial-result timeout, path-revision timeout,
repeated revisions without renewal, blocked old-velocity tails, and postfailure new goals. Path recovery initially failed
because Action results arrived before asynchronous END; bounded END waiting corrected the fixture.
Runtime timeout values were unchanged; no physical acceptance or release switch occurred.

## Duplicate ROS Interface Checks at Startup

UI7 discovers existing navigation nodes and `/cmd_vel` publishers read-only before launch, exiting with
origins on conflict rather than stopping processes. The 2-second DDS discovery snapshot cannot prevent later
launches or reveal network-partitioned nodes, and does not replace velocity authorization. Empty/duplicate planner
and velocity-publisher cases passed in isolated domains. Read-only inspection of the current domain found existing nodes without starting navigation. This source change is not in
the active UI7 release.

## Read-Only Diagnostics and Existing Data Baseline

Added UI7 read-only recording and postclosure offline analysis for velocity, state, scan, footprint, and task identity,
including reception intervals/state changes; see `tools/diagnostics/README.md`. Synthetic sqlite rosbag
tests passed. An existing 411-second 2026-11-02 bag contains 41102 `/odom` messages with reception gaps
p99 10.231 ms, maximum 13.060 ms. It lacks the complete control/sensor chain and cannot establish all on-site
loads/current state or justify changing the 150 ms watchdog. Analysis is saved in
`/home/rpp/neupan_failstop_ws/robustness/odom-baseline-20261102.json`.

## Candidate Acceptance and Other Brief Input Interruptions

All 597 install files in the `3825710` candidate were hash-verified; Controller/Guard compile flags
selected candidate runtime headers. 41/42 isolated acceptance cases passed; one reached Navigator
configuration but Fast DDS timed out sending a received request's response, before injection and without solver
provenance. Two ACK cases subsequently passed separately with provenance, without proving the intermittent response
issue solved. Full failure log: `robustness/candidate-acceptance-all.log`; rerun log:
`robustness/candidate-ack-delay-rerun.log`.

Brief fresh-data loss, unavailable TF, and footprint/costmap mismatch now enter zero-speed waits. Localization
status keeps its original absolute fault deadline; other qualifying transients have at most 1 second without resetting for alternating faults.
Explicit LOST, unknown errors, and jumps retain fault handling. Remain at zero until fresh inputs recover. Four isolated real-localization-monitor
tests with simulated inputs passed, including brief missing-footprint recovery and persistent localization-status loss latching.
This followed the candidate build above and requires rebuilding to include it.

## Shorter Footprint Synchronization Recovery

When localization, TF, and other inputs are healthy and only footprint confirmation briefly disagrees, recovery needs two new costmap
observations, matching fresh footprint, drained zero-speed tails, and fresh solver results, rather than a fixed 3-second cold wait.
Real-monitor simulated-input regressions reached READY about 1.00 second after matching resumed. Persistent missing data, TF faults,
or localization faults cannot take this fast path. This isolated timing needs field measurement; frequent footprint
mismatch may still stop motion, so it does not guarantee jerk-free hardware operation.

## Avoid Stops During Briefly Valid Intermediate States

For continuous on-site motion, previously trusted state no longer stops immediately on these intermediate changes:

- If localization messages are delayed but last state was NORMAL, continue READY within the original 3-second absolute deadline
  while TF, odometry, costmap, and arm footprint pass their individual checks; report
  `localization_status_delayed_using_last_normal`. Explicit new LOST/errors act immediately.
- A confirmed convex costmap footprint containing the complete fresh arm footprint remains conservative;
  do not HOLD solely for boundary changes; report `using_conservative_costmap_footprint`. Validate convexity,
  self-intersection, transforms, all vertices, and finite values; skip the fast path if containment cannot be confirmed.

Six real-localization-monitor/synthetic-data tests cover normal state, brief delays, actual LOST, shrinking footprints,
expansion, and missing data. An isolated Controller/Guard/smoother chain confirmed continuous
nonzero output during valid state delays using simulated Worker/inputs, not physical motion. Results, scans, and
odometry already remain valid within existing freshness limits; expired velocities cannot be replayed indefinitely. Other gates and
broader load/delay injection remain under review; no guarantee of completely jerk-free hardware is made.

## Continuous Output Across Brief Worker Heartbeat Gaps

If the same authorized Worker's health heartbeat is briefly delayed but matching, increasing results
with fresh input/solve times continue, Guard/Controller can temporarily use that evidence to remain running.
This lasts at most `worker_health_timeout + planner_source_timeout`; duplicates, old input,
or grants cannot extend it. Real Worker faults, identity conflicts, or expiry still latch. Guard adds
`worker_health_age_sec` and `worker_health_bridged_by_source` for observation.

39 authorization tests, 19 Controller state tests, isolated real-Guard tests, and a real NeuPAN
Worker/Controller/Guard/smoother isolated chain passed. Approximately 0.68 seconds of missing health messages
with fresh results retained continuous nonzero final output. Result, scan, and odometry freshness limits are unchanged;
physical jerk-free motion is unproven and this code is not yet in the active UI7 bundle.

## Small Velocities and In-Place Rotation

The generic stabilizer cleared valid in-place angular velocities below the forced-turn threshold along with zero linear velocity. Fix
the generic stabilizer to retain angular velocity above its angular deadband. HW1 disables the extra stabilizer
and sets the Nav2 smoother deadband to zero, preventing repeated suppression of small NeuPAN corrections. Existing acceleration/deceleration, maximum velocity,
and direction-switch constraints remain; solver stop commands, obstacle prediction, and deviation protection are retained.

Generic stabilizer offline checks passed. The real Nav2 smoother using HW1 parameters in isolated ROS outputs
0.004 m/s linear and 0.005 rad/s angular velocity without hardware. Smooth physical response to tiny commands
and direction jitter require on-site acceptance; this configuration is not deployed to current UI7.

## Startup Service Response Delays

Investigation of the lifecycle timeout in the 42-case suite confirmed Navigator received the request and Fast DDS
timed out sending its response. Production startup includes `nav_lifecycle_ensure`, whose persistent client
queries actual lifecycle state before configuring/activating. A new isolated real-reconciler/mock-server test
delayed configuration replies over 3 seconds after application; the reconciler observed INACTIVE, proceeded to
activation, and did not repeat configuration. It passed.

This establishes reconciliation for the injected case, not resolution of intermittent Fast DDS response loss,
nor recovery of every service/Action response. Retain the earlier 41/42 failure record.

## Dedicated HW1 Control Continuity Tests

Generic chain fixtures disabled obstacle speed policies and automatic direction changes, so previous continuity results did not represent
full HW1 logic. New dedicated cases enable HW1 obstacle policy, NeuPAN bypass, automatic direction switching, and disable
the extra stabilizer, using real Worker/solver, Controller, smoother, Guard, and synthetic open scans.
All 475 final velocity samples over 10 seconds were nonzero without hardware. Synthetic stationary odometry and disabled dynamic-arm
footprints limit this to open-input continuity; it does not replace complex-obstacle, real-footprint, or motion acceptance.

## Continuous Handover of Same-Task Path Updates

Same-task revisions may continue old commands while original source freshness, health, and authorization remain valid.
New-route results must retain task/Worker identity with increasing request, scan, and solve sequences. The independently built
Nav2 smoother reports actual input/output; Guard validates them before adopting new authority. Same or different
new endpoints can hand over. Without acknowledgement from an old smoother, retain the zero-speed barrier. Cancellation, explicit faults, and expired
sources cannot reuse old results.

Isolated tests passed: 44 source authorization cases, 19 execution-state cases, 20 real-Guard scenarios; four real
Controller/smoother/Guard handover cases with simulated Worker; three actual NeuPAN
solver handover/recovery cases. Mixing an old Controller executable with a new library initially crashed
configuration; coherent binaries passed. This demonstrates releases must fix complete binary sets,
not update individual libraries. All tests were robot-disconnected; candidate acceptance remains pending.

## Brief Path Update Service Unavailability

Update requests carry monotonically increasing same-task sequences; Controller accepts only newer requests for the current task.
Navigator preserves current FollowPath during brief service unavailability, response timeout, or rejection, retrying
at the existing cadence rather than revoking the entire task; late older requests cannot overwrite newer paths.

Real Navigator/Controller/NeuPAN and isolated Guard verified same-task continuity while service was unavailable
and rejection of duplicate, older, wrong-task, and wrong-goal updates. Full transport failure after server acceptance,
delayed response, and recovery was not injected. The first service-missing run hit a Navigator
configuration response-send timeout; rerun passed and original logs remain.

Candidate v5 passed 42/43 cases; a FollowPath response timeout ended the initial task in another case
before injection, with no late motion observed for 5 seconds after termination. Missing actual solver provenance also
prevented counting it as passed. Neither this DDS issue nor lifecycle response-send timeouts has an established root cause;
one successful rerun does not prove resolution. v5 lacks this update retry and must be rebuilt/reaccepted.

## v6 Isolated Acceptance and On-Site Checks

v6 source: 353f672; 633 install files verified. Dedicated path updates initially passed 3/4, with pre-injection
FollowPath response timeout; rerun passed 4/4 with solver provenance. The full suite passed
42/43; Fast DDS response-send timeout during Navigator configuration prevented the remaining scenario
and solver provenance, so it is not a pass. A 30-second real-solver/synthetic-sensor observation
saw all 1499 final velocity samples nonzero. Root causes of both startup response issues remain unknown;
successful reruns do not change that.

UI7 has not switched and physical acceptance is incomplete. Operators must control the site/emergency stop,
verify bundle identity/robot state, and record the full control, sensor, and status chain across straight motion, turns,
path updates, brief recoverable input gaps, cancellation, and explicit faults. Separately inspect velocity continuity, localization,
actual arm footprint, stopping, and recovery; preserve bags/logs/versions for anomalies and analyze before adjustment.
These checks are pending, not completed results.

A separate Navigator rerun passed 2/3; the other configuration lifecycle-response wait
timed out again before its scenario. Log: robustness/candidate-v6-navigator-rerun.log.

## Brief Delays in FollowPath Acceptance Responses

Previously client waiting and Controller owner-confirmation windows were both about 1 second. When the server accepted
a task but replied late, clients could falsely fail/latch an active task. FollowPath now
continues waiting for the same pending result, default 30 seconds; initial owner confirmation allows 35 seconds,
coordinated with the existing 40-second first-source deadline. Only goal-response waiting is extended; cancellation/services retain original
timeouts. No owner confirmation means no motion grant while waiting. Cancellation still revokes; if revocation service is unavailable,
the unconfirmed old task cannot gain authority. Expiry or explicit faults retain existing failure handling.
Navigator parameter neupan_follow_path_ack_timeout_ms allows adjustment from 1–34000 ms.

In an isolated real-solver chain, delaying an accepted FollowPath response about 2 seconds kept the same goal
running after acknowledgement, with no nonzero output beforehand. Three delayed-response and six cancellation/missing-or-expired-owner cases
passed. Delaying an accepted path-update response about 0.85 seconds retained all 43 nonzero final samples.
These software injections do not establish recovery from every DDS failure.

On lifecycle-response timeout, acceptance fixtures query actual state and continue only if it reached the target, without repeating
transitions; record response_timeout/reconciled_without_response. Strict diagnostic scenarios still count
raw reply failures. Production lifecycle reconciliation has independent delayed-reply integration coverage; underlying Fast DDS response loss
remains unexplained, and retries/reconciliation do not prove it fixed.

## v7 Candidate Isolated Acceptance

v7 is based on eb02d0a; 633 install files and bundle inventories verified; compatibility preflight passed. The actual
NeuPAN solver passed all 44 isolated acceptance scenarios, each with verified solver origins.
All 1499 final velocity samples during 30 seconds were nonzero. One Navigator configuration reply was actually lost;
state reconciliation found INACTIVE and continued, recording lifecycle-client-events.json rather than
claiming the underlying DDS issue resolved.

Path updates passed 5/5; solver BT recovery, auto-admission, effective parameters, diagnostic isolation, chassis nonresponse,
and solver recovery checks passed with provenance. Managed recovery initially passed 1/2: after starting new components,
the fixture reused cached armed state from the old Controller and sent a premature goal, correctly rejected. The fixture now
accepts only poststartup armed status with new process identity; rerun passed 2/2 with provenance. Complete logs:
/home/rpp/neupan_failstop_ws/robustness/candidate-v7-*.log. Only fixtures/docs changed afterward;
production bundle code still matches eb02d0a.

Only isolated software acceptance is complete; no chassis connection or active UI7 switch. Physical checks are above; complex environments,
chassis response, and DDS networking require field measurements.

Additional verification: All 44 v7 acceptance records loaded the candidate's actual smoother core library with paths and
SHA-256 matching the manifest. Real v7 NeuPAN Worker/solver, Controller, Guard, and
smoother passed simulated valid localization-health delays and post-HOLD recovery. The actual localization monitor
has separate node tests; these two are neither physical-sensor nor full-monitor end-to-end tests.

Additional HW1 configuration: With real solver HW1 obstacle policy/auto-direction, all 476 final samples in a simulated
open passage were nonzero. A same-task handover injecting a synthetic obstacle 1.5 m ahead into the actual solver
kept all 42 final velocity samples nonzero after the new route received the scan. This used
a BUILD_TESTING path-update adapter, v7 Worker, and Guard. Obstacle distance, stationary odometry, and observation
duration were limited simulations, not real avoidance-performance or field-safety evidence.

Delayed smoother acknowledgement used real v7 Guard with simulated velocities/ACKs: valid handover
state retained nonzero output until acknowledgement and committed only afterward; missing ACKs could not commit early. This simulates smoother
ACK delay; full-chain tests separately cover normal real-smoother handover.
