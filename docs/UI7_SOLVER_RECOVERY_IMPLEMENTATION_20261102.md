# UI7 Solver Recovery Implementation and Validation Record

Date: 2026-11-02. Plan: [UI7 Solver Recovery Plan](UI7_SOLVER_FAILURE_RECOVERY_PLAN_20261030.md).

## 1. Delivery Status and Scope

Implemented numerical-failure classification, bounded cold retries, new-goal reset, cross-layer revocation, one BT replan, controlled runtime reconstruction, chassis nonresponse detection, and stable UI7 entry. Production CogNav/UI8/chassis/arm drivers are unchanged. Normal UI7 retains real dual-arm readiness/automatic startup without manual arming. Duplicate final collision checks remain disabled.

**Physical navigation acceptance has not occurred.** Fixed field cone replay/limited normal controls passed, not all ECOS inputs. Original complete stateful field input is missing; physical path quality, long runs, and escape remain unverified.

Extra autonomous reversing remains disabled: `reverse_escape_enabled=false`, new NeuPAN `bypass_allow_backoff=false`. Candidates requiring reverse are rejected as `reverse_disabled`; exhausted candidate/guide budgets end tasks. Normal-route reversing is separate. Rear sensing, full arm sweeps, actual braking remain unverified; bounded replanning is not complete escape.

## 2. Numerical Fix

Field file: `/home/rpp/neupan_failstop_ws/reports/ui7-restart-stuck-20261029/ecos-failure-evidence/ecos-failure-592246-5.npz`. Checksums, fixed thresholds, and original-scale residuals: `reports/solver-recovery-20261102/cone-scaling.json`, relative to `/home/rpp/neupan_failstop_ws`.

Field objective coefficients range 0.05–2000. NRMP multiplies the whole objective by positive 0.1, retaining all constraints, relative weights, clearance, and speed limits. This preserves the optimum set without increasing iteration limits, accepting negative codes, or adding solvers.

| Comparison | Result |
| --- | --- |
| Original field cone/objective scale | All 10 failed at 100 iterations, `exitFlag=-1` |
| Identical cone, objective multiplied by 0.1 | All 10 `exitFlag=0`, 29 iterations |
| Scaled solution checked at original scale | Max equality residual about `8.88e-15`; cone violation `1.14e-9`; relative dual residual `8.07e-15`; relative gap `3.02e-11` |
| Two normal cases, 10 cycles each | Neither version stopped; max first-command difference about `3.94e-11` |
| Normal cycle p50/p95/max | Original 24.6/48.3/50.0 ms; scaled 21.0/40.0/40.4 ms |

This is not a throughput benchmark; only two deterministic normal cases were covered. Fixed cone success does not replace full field path/warm-start/obstacle/phase validation. Complete stateful failure context and broader normals remain P3 acceptance work.

Replay entry:

```bash
/home/rpp/venvs/neupan_ros_humble/bin/python tools/ecos_diagnostics/validate_scaling.py \
  /absolute/ecos-failure.npz --output /absolute/cone-scaling.json
/home/rpp/venvs/neupan_ros_humble/bin/python tools/ecos_diagnostics/compare_normal_scaling.py \
  --output /absolute/normal-scaling.json
```

## 3. Failure and Task Recovery Contract

Worker observes actual in-process `ecos.solve` returns. Only raw `exitFlag=-1`, finite residuals, and a matching explicit `diffcp.SolverError` iteration-limit failure qualify as `recoverable_solver_failure`. Missing raw evidence, unknown exceptions, IPC/identity conflicts, invalid numerics, and process failures stay fatal. Bypass candidates may reject only explicit infeasibility, not swallow other solver errors.

Failure responses retain request/scan/path/goal/Worker generation and raw info, with empty numeric output and `finite=false`. Bridge checks identities/sequences and raises a distinct recoverable exception without isolating Worker or recording success.

Default boundaries:

- At most one cold retry per FollowPath; fresh inputs only, clearing trajectory/bypass/solve caches.
- At most 1 second cumulative recovery waiting per execution; success stops timers without replenishing spent counts/time.
- Exhaustion reports `exhausted`, ending FollowPath; existing BT replans at most once.
- BT retains parent budgets: At most two failed executions per parent; a 4-second deadline after the first failure before replacement. Ordinary revisions create no new parent task.
- New-goal execution identities reset solve state; identical endpoints do not imply new tasks. Old results cannot cross identities.
- Same-execution revisions cannot skip failure counts; late failures from replaced tasks cannot contaminate new ones.

Worker health becomes `r1_neupan_worker_health_v2`, requiring `planner_state`/`planner_failed_request_id`; states: `ready`, `retry`, `exhausted`. Guard cannot reuse old still-fresh results after failure; it needs valid sources with request IDs above the failed request. Heartbeats neither replace plans nor refresh old times.

Worker READY/responses validate `r1_solver_recovery_v1`; Guard declares its health protocol and Controller rejects mismatches. Release protocol set: `A+context1-source2-grant1-health2-owner1`; no old-component mixing.

## 4. Controlled Runtime Reconstruction After Fatal Faults

Normal UI7 starts `ui7_runtime_supervisor`, owning a separate navigation process group from birth: Nav2, Worker, Guard, navigation perception/footprint helpers. Chassis/arm drivers, map services, main localization remain outside. Never discover/kill other sessions by process name.

Normal startup still arms automatically; only fault rescue uses:

```bash
ros2 service call /neupan_runtime/recover std_srvs/srv/Trigger '{}'
ros2 topic echo /neupan_runtime/recovery_status
```

Cancel pending recovery:

```bash
ros2 service call /neupan_runtime/cancel_recovery std_srvs/srv/Trigger '{}'
```

Flow: Record old identity/first fault → Controller/Guard revocation-only stopping → independent zero and continuously fresh stationary odometry → preserve evidence → stop/verify entire old group/orphan exits → rebuild with fixed environment → verify fresh Worker/Guard/Controller identities, localization, scans, complete footprint, rest → internally arm idle run → await new goals. No old-goal publishing/replay entry exists.

Automatic arming is disabled during recovery checks; the supervisor calls the existing arm service last, not as a new ordinary manual step. Total deadline 45 s; service discovery/replies at most 1 s each; stop confirmation 3 s; bounded signal escalation. Reject duplicates; cancellation/failure cannot loop restarts.

New `/r1_collision_guard/stop_for_recovery` only latches revocation, never clears faults/grants. If Guard crashes, after Controller revocation the supervisor independently publishes zero but still requires fresh stationary odometry before rebuilding. Supervisor exit/death triggers parent-death signals/group cleanup.

Evidence: `/home/rpp/neupan_failstop_ws/reports/runtime-recovery/`. Ordinary status does not scan `/proc`; group checks run only during stopping/evidence capture to protect callback timing.

## 5. Stalls and Escape

New chassis-nonresponse detection requires authorized final nonzero output, fresh increasing `/odom`, correct frames, and 3 consecutive seconds without over 0.01 m displacement or 0.02 rad rotation; end execution with `base_command_no_odometry_progress`. Never increase speed, reverse blindly, or equate solver output with movement.

Zero-output waiting clears this window; valid turns, translations, and cancellation trigger no compensatory motion. Retain path-progress/geometry checks, two guide rebuilds, one BT replan. This is not universal autonomous escape; extra escape motion remains disabled.

## 6. UI7 Release Entry and Version

Stable entry: `/home/rpp/neupan_failstop_ws/ui7/start_navigation_ui7_current.sh`; each click reads `/home/rpp/neupan_failstop_ws/ui7/current.json`, verifies manifests/full checksums/component paths, then runs the fixed bundle's original entry. Atomic pointer switches keep bundles immutable. Integrity checks do not restore the removed manual release gate.

Candidate: `/home/rpp/neupan_failstop_ws/release_bundles/20261102-solver-recovery-04`.

- Compiled source: `33205cd566e3c585f97c500223f640fe94e23900`.
- NeuPAN/tooling source: `aec45f697b08e162a7debdcbef66c7584954158d`.
- Eight packages independently built with `BUILD_TESTING=OFF`; complete file inventories included.
- Physical acceptance remains incomplete; manifest physical-pass flags must not be changed to passed.

Stable entry is registered in UI7; UI8 is unchanged. See adjacent `UI7_SOLVER_RECOVERY_RELEASE_20261102.json` for actual pointer/last acceptance; candidate names alone do not identify the field runtime.

## 7. Isolated Validation and Remaining Work

ROS Domain 192, `ROS_LOCALHOST_ONLY=1`, no physical chassis/arm drivers or goals on the hardware domain. Real Worker/NeuPAN, Controller, smoother, final Guard, and Navigator where needed use fixture sensors/localization/global paths. Failure injection follows actual IPC; raw numerical classification has separate unit/field-cone replay evidence and must not be conflated.

Final suites check single recovery, new goals after persistent failure, parent budgets across FollowPaths, controlled Worker/Guard crash recovery, chassis nonresponse, and real fault stopping. Every suite verifies install checksums/actual Worker/NeuPAN origins. Recovery fixtures explicitly replace production child commands and activate real components with equivalent lifecycle steps, not complete production startup/map acceptance.

All five core `solver-recovery-04` suites have passes with correct origins. The BT suite twice hit pre-injection FollowPath ACK timeout; adding 1.2 seconds of continuously published input for startup discovery produced two consecutive passes without production ACK/health/grant changes. This validates stabilized-discovery recovery, not cold-start ACK resolution; retain both failures for field comparison.

Implementation is on `codex/ui7-solver-recovery`, not merged to target `codex/navigation-environment-snapshots`. Independent uncommitted solver experiments in the original worktree were neither overwritten, staged, nor included. Build and solver/tooling commits are recorded separately; documentation commits do not identify bundle source.

Phases: P1/P2 main chain implemented; P2b controlled rebuild implemented; P3 field cone/limited normals passed, full stateful regression pending; P4 nonresponse/bounded exit implemented, extra motion escape disabled; P5 stable entry implemented; P6 final isolated evidence in manifest; P7 not run.

Next physical acceptance: Stop old navigation/confirm rest, launch the complete new version via UI7, verify READY and real arms/full footprint/scans, then test open short paths, single obstacles, postfailure goals, cancel, and blockage. Do not kill processes experimentally during physical motion tasks. Preserve pre/postfailure data; this report is not a physical pass.
