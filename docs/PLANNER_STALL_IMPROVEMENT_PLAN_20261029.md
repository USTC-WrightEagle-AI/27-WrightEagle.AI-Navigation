# NeuPAN Planner Output Stalls: Improvement Plan

Status: Proposal; runtime changes described here are not implemented. Target: `codex/navigation-environment-snapshots`. This plan neither modifies UI8's 1016 recovery environment nor replaces running processes. After merging A+, UI7 uses a standalone unified bundle; source changes require rebuilding the release and do not automatically reach UI7.

## 1. Facts, Unknowns, and Objectives

UI8 reproduction on 2026-10-29:

- Between 22:48:06.254 and 22:48:08.801, 50 ECOS calls returned exitFlag=0 49 times and exitFlag=10 once. Code 10 is an acceptable approximate optimum, not solver failure.
- The final solve took about 16.7 ms; ECOS received no subsequent calls.
- At 22:48:14.877, ControllerServer reported `NeuPAN envelope stale`, followed by BT goal failure.
- During four seconds of read-only observation after stopping, `/scan_neupan` delivered 41 frames and `/odom` 311, while planner results, semantics, and bridge status delivered none.
- The Worker remained alive and was sampled waiting on a socket. This establishes only that it was not executing ECOS at that moment, not complete thread states throughout.
- Raw evidence: `/home/rpp/nav_restore_20261016/evidence/failure-20261029-2248/`.

This reproduction cannot be attributed to ECOS numerical failure. The established boundary is loss of continuous main-node planner output. Evidence must distinguish thread exceptions, lock waits, input notification/state gates, and postprocessing failure. Earlier ECOS errors belong to a separate failure path and must not be conflated.

Objective: Make the next incident identify the request, stage, thread, exception/wait, and input revision; fix confirmed paths and complete navigation acceptance without unintended motion. Do not hide stalled output by extending timeouts.

## 2. Existing Mechanisms and Actual Gaps

Already present:

- `LatestInputScheduler` coalesces new inputs into one execution cycle, tracking notifications, cycles, and start/completion times.
- `n1_16_node.py::_planner_scheduler_error` uses `_handle_fatal_error("scheduler_exception", ...)`, avoiding the old 1016 logger positional-argument error.
- `_handle_fatal_error` latches WorkerHealth first, then publishes health, zero command, and error status.
- The health timer has an independent callback group; Controller/Guard separately check result, input, health, and authorization freshness.
- The main node has `plan_usable` checks explicitly addressing geometry exceptions from empty goal-arrival trajectories.
- ECOS diagnostics capture raw info and failing cone-program inputs.

Gaps:

- Worker solve-success counts do not establish successful main-node publication; intermediate stage records are missing.
- Scheduler exceptions retain mostly types/short messages, without complete chains, thread stacks, or matching inputs.
- Failure in the scheduler's on_error callback may still escape the thread; independent fallback evidence is missing.
- Empty-trajectory checks need verification across all downstream geometry, envelope construction, and strict JSON encoding; comments alone do not prove this incident fixed.
- Heartbeats prove only executor health-callback service, not planner progress. An internal Python observer may also stall during a process-wide pause.
- Live solver logs do not explain post-solve exceptions. Some requests/summary data are written only on exit and cannot be the sole incident evidence.

## 3. Change One: Per-Stage Planning Records

Add `r1_neupan_integration/planner_diagnostics.py` with lightweight calls from `n1_16_node.py` and `n1_16_bridge.py`. Record entry, completion, or exit reasons for:

| Stage | Boundary | Required Records |
| --- | --- | --- |
| `input_gate` | TF, task context, lidar, odometry, footprint checks | Wait reason, source time, path/goal revisions |
| `input_snapshot` | Consistent input acquisition/copy | scan_counter, shape, finiteness, lock wait |
| `worker_startup` | Startup to READY | worker_generation, PID, startup budget |
| `request_send` | IPC request transmission | request_id, cycle_id, context identity |
| `worker_wait` | Request sent to response received | Receive/decode completion times, existing timeout budget |
| `response_validate` | Protocol/freshness validation | Results and discard reasons |
| `trajectory_validate` | Action, trajectory, state classification | dtype/shape/finiteness, arrive/stop |
| `postprocess` | Geometry, velocity shaping, gear decisions | Substage, input digest, decision type |
| `envelope_build` | Control result/provenance construction | Field validation, serialization completion |
| `publish` | Existing authorization/publication | First/latest publish, request revision, duration |
| `cycle_complete` | Cycle completion | Total duration, publication status, nonpublication reason |

Keep distinct notification, cycle-start, successful Worker response, and valid main-node publication counts. Maintain last_worker_success and last_valid_publish separately.

Every event includes boot_id, attempt/Action UUID when available, request_id, cycle_id, scan_counter, path_version, goal_version, worker_generation, thread name, monotonic time, and wall time. Preserve source timestamps rather than substituting diagnostic recording time.

Hot paths update only small objects and bounded memory rings: no full arrays, large JSON writes, or waits for log writers. Summarize twice per second normally and export the last 128 stage events on exceptions. Report logging/disk failures through dropped_records/disk_error instead of silently losing data.

## 4. Change Two: Exception Evidence and Thread Failure Handling

Modify `latest_input_scheduler.py` and `n1_16_node.py`:

1. While exceptions remain available, record type, message, full traceback, cause/context, current stage, and cycle identity.
2. Keep the existing scheduler fatal latch; later diagnostic errors must not overwrite the first fault ID. Disk failure must not prevent fault stopping.
3. If on_error raises, emit a minimal fallback independent of ROS logger/state_lock, recording both exceptions. Terminate the scheduler thread while external deadlines revoke authority; neither disappear silently nor loop to restart a failed thread.
4. Clear active_request/stage state in finally. Record thread is_alive and progress states WAITING_INPUT, RUNNING, FAULTED, STOPPED.
5. Optional process faulthandler uses only unoccupied signals, such as startup-checked SIGUSR2; preserve SIGUSR1 result freezing. Send signals only after confirming handler registration, avoiding default termination. Internal stall detection requests stack snapshots by default, without ptrace/sudo.

Fixing exception logging does not fix the original application exception. New records seek root causes rather than automatically continuing after old faults.

## 5. Change Three: Validate the Solver-to-Publication Boundary

Add independently testable `planner_output_validation.py` with these contracts:

- `arrive=true` and empty opt_state: Follow the arrival terminal branch, skip geometry requiring 3D states, and publish zero/completion under the task contract. Valid arrival is not a scheduler exception.
- `arrive=false` with empty, malformed, NaN/Inf trajectories: Classify invalid_trajectory; skip geometry and motion publication. Preserve existing severity rules for waiting versus latching; invalid outputs cannot reset the continuous no-valid-result deadline.
- Validate actual dimension requirements of every opt_state, action, ref_state, distance consumer; one plan_usable flag cannot replace all downstream contracts.
- Motion fields must be finite/valid. Defined diagnostic-only infinite distances or NumPy scalars may become null/native scalars; never turn invalid motion values into zero to pretend validity.
- Geometry, gear, and serialization errors identify substages/fields. Diagnostic format errors are not ECOS faults; if diagnostics feed runtime authorization, preserve fail-stop behavior rather than silently skipping them.
- Audit Twist, planner envelope, and semantic publication order: complete all required checks first, then recheck faults, execution context, and revisions before publishing. Any reordering requires Controller/Guard source/grant pairing validation; multi-topic publication is not atomic.

Reproduce captured failing inputs before fixing the path. Do not change geometry, bypass strategy, or solver based only on speculation.

## 6. Change Four: Planner Progress Observation and Independent Stopping

Add lightweight `planner_progress_monitor.py` independent of planning threads to detect active tasks/new inputs without scheduling/publication progress. Read immutable snapshots without acquiring business state_lock or waiting on Worker IPC.

Example classifications:

- New pending input with a dead thread: scheduler_thread_dead.
- Live thread stalled in one stage: scheduler_stage_stall; record stage, lock waits, and stack.
- Increasing successful Worker responses without main-node publication: postprocess_or_publish_stall.
- No new lidar/TF/odom: input_wait; existing contracts handle source-specific timeouts.
- No active goal, requested cancellation, valid arrival, or shutdown: Do not report planner stalls.

Preserve existing startup/runtime budgets from resolved parameters, not base defaults. Bridge defaults to 0.25 seconds and base n115_timeout_sec to 30 seconds, but launches may override them; neither is automatically the physical runtime budget.

Reference configuration: source/envelope 0.50 s, planner input 0.75 s, health 0.50 s, recovery 5 s, startup results 40 s. These budgets have distinct meanings; initial results and runtime stream loss must remain separate. Do not increase them or refresh old results with new heartbeats, repeated zero results, or cleared UUID/boot_id.

Python observers improve diagnostics, not final safety. Independent Controller/Guard timers and chassis command expiry still cover GIL hangs, main-process stalls, and DDS loss. Confirmed thread faults use the existing fatal chain; slow cycles first record evidence, and escalation must respect existing budgets without arbitrary earlier motion cutoffs.

## 7. Incident Evidence Bundles and Resource Limits

Add `tools/diagnostics/collect_navigation_incident.py` to aggregate:

- Branch commit, dirty-diff summary, actual UI script, release manifest/hash; record source, build, and runtime versions separately.
- Stage rings, complete tracebacks, thread stacks, input ages, and counters.
- Recent numerical request/output snapshots: poses, paths, footprint, lidar points, velocity constraints, Worker output/context; reuse exact_capture to avoid duplicate collection.
- ECOS JSONL/NPZ, ROS logs, resolved parameters, and library origins.
- An explicit timeline of original errors, stopping decisions, and later diagnostic errors.

Targets: 64 MiB numerical rings per process and 16 MiB per input, with explicit capture_skipped reasons on overflow. Bound asynchronous queues and drop diagnostics rather than block control. Use temporary directories and atomic completion markers. Limit diagnostic storage to 512 MiB, stop adding large inputs and alert at the limit, and never delete manually preserved incidents automatically. These are implementation constraints requiring performance validation, not achieved metrics.

Retain raw ECOS exit codes. Do not add live solver verbosity, extra solves, or automatic solver switching. Inspect iterations by enabling verbose on saved cone programs in offline replay.

## 8. Files and Commit Breakdown

| Commit | Files/Modules | Completion Criteria |
| --- | --- | --- |
| P1: Exception/stage diagnostics | Add planner_diagnostics.py; modify latest_input_scheduler.py, n1_16_node.py, n1_16_bridge.py | Preserve original exceptions/full stacks; expose on_error failures; trace stages |
| P2: Output contract fixes | Add planner_output_validation.py; modify n1_16_node.py postprocessing/publication | Offline reproduction of captured failures; prevent invalid geometry/publication paths |
| P3: Progress/incident bundles | Add planner_progress_monitor.py and collect_navigation_incident.py; configuration/launch integration as needed | Classify output loss, preserve evidence automatically, retain stopping budgets |
| P4: Acceptance/release | Tests, docs, release manifest/UI7 registration | Separate isolated/physical records with explicit unvalidated status |

Keep existing WorkerHealth/C++ authorization schemas by default; diagnostics use `/neupan_planner_diagnostics` and local files. Required protocol extensions need separate migration commits plus mixed-version rejection/compatibility tests, not hidden diagnostic changes.

## 9. Validation Matrix and Pass Criteria

| Fault/Scenario | Expected Outcome |
| --- | --- |
| Normal input/solve | Progress and normal publication without false alarms |
| ECOS -1/-2/-3 failures | Preserve raw codes, info, failing inputs, and existing fault-stop semantics |
| Healthy Worker; injected postprocessing exception | Full traceback/stage/request; latch fault, revoke authority, output zero |
| Scheduler on_error failure | Preserve both exceptions and expose thread death; no silent loss of supervision |
| Missed scheduler wakeup, long state_lock wait, blocked publication | Identify stages/export stacks; independent deadlines still stop motion |
| Main Python process/GIL pause | Controller/Guard independently revoke even without Python diagnostics |
| Arrival with empty trajectory | Normal completion/zero output without invalid geometry calls |
| Nonarrival empty trajectory, NaN/Inf, bad shapes, diagnostic serialization errors | Explicit classification; no invalid motion or extension of stale results |
| Path/gear changes, old Worker/boot/grants replayed with same UUID | Existing revision and authorization barriers remain effective |
| Cold start, no goal, cancel, terminal state, brief scan loss | Correct budgets; no new false alarms or unauthorized restarts |
| Full disk, read-only directory, blocked writer, full queue | Visible diagnostic failures without planner blockage or bypassed stopping |

Run pure Python tests, real CvxpyLayer/ECOS replay, isolated ROS integration, and release checks before physical acceptance. Isolated ROS requires simulated hardware and an independent Domain, excluding actual arm drivers; changing output topics alone does not prove hardware isolation.

Timing targets on identical replay inputs: diagnostics increase normal-cycle p95 total time by at most 5%, with hot-path records adding at most 1 ms. Record p99, dropped logs, CPU/disk load. If unmet, downsample/asynchronize instead of relaxing source deadlines. Test revocation latency during incident capture and disk failures.

Functional pass: One reproduction produces a complete causal timeline distinguishing solver_error, input_wait, scheduler_exception, stage_stall, and publication faults. Safety pass: No nonzero commands without valid fresh results/current grants; reconstruction or partial restart cannot clear faults; stopping meets existing budgets/scheduling tolerance.

For on-site acceptance, fix the map/start/goal and repeat the failing route at least 10 times, covering arrival, cancellation, and brief input loss. Record success rate, maximum control-output gap, recoveries, and CPU load. Ten successes are a regression threshold, not a universal guarantee. Active fault injection must first pass without motion, not directly on goal-driven hardware.

## 10. Deployment, Rollback, and Non-Goals

- Preserve and separately record existing uncommitted solver_recovery/planner changes. They are not default dependencies and must not enter P1/P2 fixes.
- Use small commits on the target branch, isolated build/install, new candidate bundles, and checks of actual package/Python module origins.
- Before updating UI7, save the old button configuration/release identity; never edit old bundles. Register candidates only after validation; no hot updates or automatic restarts during active goals.
- UI8 retains the existing 1016 candidate as a comparison; do not silently transplant these branch fixes into it.
- Roll back using retained UI7 bundles/button configurations after stopping navigation and confirming rest. Rollback must not clear faults and automatically resume old goals.
- This plan does not by default add automatic restarts, solver switching, longer timeouts, disabled provenance, or changed collision checks. Extra final collision checks remain off; retain current dynamic geometry, input handling, authorization, and stopping constraints.

Complete P1 and isolated reproduction before implementing P2 from stacks/numerics. Fix evidenced lock/publication blockage rather than speculating about ECOS. Without full reproduction/acceptance records, do not claim "1016 navigation restored" or "stall resolved".
