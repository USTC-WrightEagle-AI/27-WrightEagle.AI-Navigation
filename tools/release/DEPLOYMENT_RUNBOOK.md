# A+ Full Deployment, Fault Handling, and Rollback Runbook (Rehearsal Pending)

Status: DRAFT / NOT_DEPLOYABLE. This is a proposed review sequence, not field execution approval.
Candidate05's first 30-case run stopped on acceptance-Python SIGSEGV; explicit Action cleanup produced 30/30.
bundle05's full 42-case run: 40 passed/1 failed/1 error; startup-response reliability remains OPEN. With DDS observer, 43/43 passed in 379.255 seconds with correct origins; one run does not close historical timeouts.
The same version without observer still needs full regression; T01–T50, physical, and deployment gates remain incomplete.
This development-tree runbook is not an accepted document shipped in a new immutable bundle.
The table identifies unapproved versions only, not acceptable rollback targets.
As of candidate05/bundle05, production UI7 was unchanged. Tests used synthetic scan/TF/odom and isolated Domain 192;
zero records do not prove physical stopping. No previous A+ version has completed reliable-version acceptance.
Retained old production/bundle01 are audit/comparison artifacts, not accepted safe rollback targets.

## Fixed Objects and Version Records

| Object | Current Path/Meaning |
|---|---|
| Production UI7 | /home/rpp/r1_navigation/tools/starterbutton/start_navigation_high_sampling_neupan.sh |
| Development source | /home/rpp/r1_navigation |
| Candidate05 | /home/rpp/neupan_failstop_ws/release_candidates/20261029-a-plus-05 |
| bundle05 | /home/rpp/neupan_failstop_ws/release_bundles/20261029-a-plus-05 |
| Candidate05 build SHA | 824adfd43426621e2de30b9fd1cb8c8d7438dd2d |
| Candidate inventory | candidate05 root/candidate-inventory.json |
| Bundle manifest | bundle05 root/releases/a-plus/manifest.json |
| bundle05 tooling/integration SHA | a4f337466135dc88cb582f464ce25ce2de9f2916 |
| Current acceptance tooling SHA | c65487699a6c6e1b70d23c4de67b218105a1cf61 from development tree, differing from bundle tools |
| Acceptance evidence | /home/rpp/neupan_failstop_ws/reports/neupan_failstop_20261027 |

candidate05/bundle05 abbreviations explain the table only; commands use absolute paths below.
Record build/tooling/manifest SHAs and approver/time. Retain original logs, source edits, ledgers,
and candidates; new versions use new directories. Independent reviewers hold approval manifests; do not bypass
unfinished acceptance by recomputing hashes or changing deployment_approved yourself.

Complete versions include ControllerServer executable/core, shared runtime interfaces, Controller
plugin, Guard, Worker/bridge/context, neupan_ros2, BT plugins/two XMLs, configuration/models/
planner, launch/entry scripts, CogNav coordinator, NeuPAN sources, and external runtime dependencies.
See original plan §11.3 for version combinations; old server/plugin/Guard cannot substitute for new A+ components.

## S0: Physical Motion Isolation and Current-Instance Evidence

Operators must confirm chassis stopped/physical motion isolation before these steps. Never automatically
release emergency stops, send test velocities to actual /cmd_vel, or hot-replace running plugins. Physical
isolation methods, chassis watchdog/firmware values, and stopping criteria need field confirmation; otherwise remain at S0.

1. Record operator, isolation method/time, actual odometry stopping evidence, driver/firmware status.
2. Preserve production entry/UI7 target, Git status/diff, source/install hashes,
   active PIDs/start_ticks, command lines, ROS domains/environments, node/topic/publisher graphs,
   parameter dumps, /proc/PID/maps, raw logs/fault timelines; do not publish sensitive environment fields.
3. Separately record Worker/Guard/controller boots, Action UUID, first fault_id/code,
   current grant/path/goal revisions; snapshot ledgers without editing/clearing.
4. After operator approval, stop this explicitly identified launch group and all motion components.
   Avoid broad pkill; verify Worker children, Controller, smoother, Guard, and coordinator
   exited to prevent coexistence. Independent driver mechanisms must ensure physical stopping after Guard exits.

## S1: Offline Review and Compatibility Checks

Read-only compatibility diagnostics (no nodes or motion grants):

```bash
source /home/rpp/neupan_failstop_ws/release_bundles/20261029-a-plus-05/install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
/usr/bin/python3 /home/rpp/neupan_failstop_ws/release_bundles/20261029-a-plus-05/tools/release/preflight.py \
  --manifest /home/rpp/neupan_failstop_ws/release_bundles/20261029-a-plus-05/releases/a-plus/manifest.json \
  --compatibility-only
```

Diagnostics do not establish deployability; current deployment mode should exit 2 for false approval/acceptance gates.
Do not source candidates in shells operating running production navigation.

Still inventory/review complete ROS/venv/native-solver/smoother/driver dependencies,
actual calibration /home/rpp/rpp_ws/config/r1_hw1_calibration.json, maps, profiles,
all launch overrides, .rpprc origins/environment, UI7 registration, complete rollback targets/evidence.
Entry allows scan_source/mesh/collision environment overrides; verify actual effective values,
not YAML defaults alone. Preflight does not establish all these facts; incomplete review blocks S2.

## S2: Complete Switch and Motion-Disabled Startup (Not Run)

Retain S0 isolation. Select a reviewed independent release as a whole, without copying individual production files;
record recoverable old UI7 targets/all launch references, then switch entry/environment selection once.
Audit exact UI7 registration/original values on site before recording procedures; no unverified rewrite commands are provided.
Any failure retains isolation and enters R0.

1. Start the complete new stack only after all old motion instances exit; reuse no old Actions/grants/caches.
2. Observe continuously zero final outputs without arming/goals; verify no other actual /cmd_vel publishers.
3. Check actual Worker interpreter/imports and NeuPAN/model paths; run runtime_maps.py against actual Controller/Guard
   PID/start_ticks for all four C++ roles and retain inputs/outputs.
   Use both --manifest and --bindings; bindings must identify this run's actual processes.
4. Dump/check effective parameters: protocols/topics/remaps, timeouts, enforced authorization,
   disabled automatic recovery, collision/footprint/localization, safety profile, BT, etc.
   Pre-arm effective-parameter/maps gates are not integrated; static checks cannot replace this step.
5. Verify explicit arming and new Actions are separate; old-process arming after any FATAL must fail,
   and parameter changes, single-component restarts, or ledger replay cannot restore permission.

## S3: Physical Acceptance and Approval (Not Run)

Complete all no-motion acceptance and obtain operator approval first. Use original T01–T50/Gate
criteria; separately measure actual cmd_vel, odometry, stopping time/
distance, driver/firmware watchdogs alongside Action terminals/zero output. Validate normal navigation, dynamic-obstacle waits, cancel/preemption, postfault
new goals, complete controlled restart, rollback. Record raw bags/clock bases/explicit thresholds; no field
thresholds means no pass. This document provides no automatic arm/goal commands.

## R0: Full Rollback After Failure (Isolated Rehearsal/Field Validation Pending)

1. Retain physical isolation/stopping, failed-process evidence, parameters, logs, first fault, ledger snapshots.
2. Identify/stop the entire new stack under S0; confirm no residual motion publishers/solver children.
3. Proceed only with reviewed complete rollback targets, currently unavailable for A+. Old production
   baselines may restore files/entries for disabled inspection, without releasing isolation or claiming reliable A+.
4. Restore entry and all dependencies/configuration/BT/launch/coordinator together, not just Python/.so files.
5. Repeat S1/S2 identity/effective-parameter/zero-start checks in fresh processes. Record new boot/epoch
   without old grants; handle ledgers under target-version rules while preserving original snapshots.
6. Obtain field-approved startup/stopping acceptance before applying for motion permission again.

Never call clearing live faults, resetting generations, or refreshing old timestamps a rollback.

## Records and Exit Conditions

At each step record pre/post PID/start_ticks, paths/hashes, boot/Action/grant, start/end times,
raw outputs, approvals. Any origin/parameter/semantic mismatch, unexplained stopping, or
old-result replay retains motion inhibition, archives evidence, and stops approval. Independent physical stopping and Action failure
each need evidence. Historical worker_health_stale/configuration-response timeouts remain OPEN.

Documentation is not a completed rehearsal; deployment gates remain false. Pending: Actual UI7 switching,
full dependency/effective-parameter gates, accepted complete rollback target, isolated rehearsal, physical stopping/rollback evidence.
