# UI7 Solver Recovery, Numerical Stability, and Startup Version Consistency Plan

Date: 2026-10-30
Target branch: `codex/navigation-environment-snapshots`
Status: Phased implementation underway. Solver recovery, bounded budgets, controlled runtime reconstruction, nonresponse detection, and fixed UI7 entry were implemented on 2026-11-02; see [implementation/validation records](UI7_SOLVER_RECOVERY_IMPLEMENTATION_20261102.md). Complete stateful numerical regression, additional escape motion, and physical acceptance remain incomplete; candidate builds/isolated tests do not establish full-plan acceptance.

Accept four objectives separately: Fix reproduced ECOS numerics; avoid permanent shutdown after one recoverable failure; bounded autonomous escape when space permits; controlled recovery after genuine process faults. None substitutes another or guarantees escape from arbitrary obstacle layouts.

## 1. Problems, Evidence, and Scope

Address three issues together: Single-solve failure permanently disables navigation, ECOS fails to converge on field inputs, and launcher caches old bundle paths. Postrestart localization readiness is a separate blocker requiring separate display/handling.

Confirmed facts:

- Disk UI7 configuration selected `20261029-unified-03`, but the open starterbutton cached the old entry; another click launched `20261029-unified-02`, with Guard build `2787aa3`.
- During stopping, localization was READY, Worker FAULT_LATCHED with `worker_response_failure`, followed by Controller/Guard latching and sustained zero commands.
- Underlying log: `SolverError: Solver ecos errored.` Raw ECOS: `exitFlag=-1`, `Maximum number of iterations reached`, `iter=100`; these do not prove physical infeasibility.
- Saved cone programs reproduced failure offline; 200/500 iterations also failed, so increasing iterations alone is insufficient.
- Launcher reloaded, old navigation exited, on-site stop/emergency-stop confirmation preceded launching `unified-03`; actual Controller/Guard loaded paths verified. Maintenance sent no goals.
- `unified-03` path continuity, rejoining, and candidate diagnostics passed isolated validation, not this numerical-failure fix. Localization after switching still had not reached READY.

Evidence: `/home/rpp/neupan_failstop_ws/reports/ui7-restart-stuck-20261029/`; raw failures copied to `ecos-failure-evidence/`. Large data/field logs stay outside normal Git history.

Scope: Worker, NeuPAN, ROS2 integration, UI7 entry. Do not change CogNav/UI8/chassis/arm drivers, add manual arming, or disable result validation/fault stopping.

Related documentation:

- [Path Continuity and Bypass Recovery Fixes](UI7_ROUTE_AND_BYPASS_FIX_20261029.md)
- [CogNav Integration Guide](COGNAV_NAVIGATION_HANDOFF_20261029.md)
- [Execution Ownership Protocol](../packages/navigation_neupan_bridge/EXECUTION_OWNERSHIP.md)
- [Planner Output Stall Diagnostic Plan](PLANNER_STALL_IMPROVEMENT_PLAN_20261029.md)

The last document concerns a different UI8 output-loss incident, not the same ECOS root cause. Recognized nonconvergence will use recoverable semantics below; process, protocol, scheduling, and corrupted-data failures remain fatal.

## 2. Reclassify Faults and Permit New-Goal Attempts

Current calls reduce solver exceptions to generic `worker_response_failure`, losing recovery information. Preserve raw errors, request contexts, and solve status rather than equating recognized numerical nonconvergence to process crashes.

| Type | Handling | New-Goal Recovery Conditions |
| --- | --- | --- |
| ECOS iteration limit without acceptable solution | Invalid result, zero velocity, recoverable failure | New tasks clear old solve state and recompute fresh inputs |
| Blocked path/all bypass candidates invalid | Bounded waiting/replanning or task exit | New goals may recompute but must pass geometry checks |
| Worker crash, corrupt IPC, conflicting protocol identity | Fatal stopping | New goals cannot clear faults; controlled recovery required |
| NaN, Inf, malformed results | Fatal fault | Changing goals cannot bypass validation |
| Unready/invalid localization | Inhibit motion and show localization reason | Restore localization first, then check remaining motion conditions |

Only reliably identified, completely propagated nonconvergence enters recovery; broad exception-to-retry conversion must not mask bugs, corruption, or process failures.

Recovery requires new valid results, not merely new goals. Process new tasks in order:

1. Revoke old motion grants and retain zero velocity.
2. Establish new identity; clear old trajectories, bypass guides, failure counters, and solver initial values.
3. Recompute using fresh localization, odometry, obstacles, and the new path.
4. Resume only after numeric, geometry, freshness, revision, and existing authorization checks pass.

Late old-goal results cannot enter new tasks. New goals reset only recoverable task failures, never latched fatal faults. Identity cannot be inferred solely from endpoint coordinates; cancellation, preemption, and repeated-identical-goal semantics follow existing ownership contracts.

Extend existing response envelopes with explicit categories such as `success`, `recoverable_solver_failure`, `blocked`, preserving raw solver status/error summaries. Final field/schema names follow implementation; update producers, consumers, mixed-version rejection, and release manifests together, without silently changing field meanings.

### 2.1 Distinguish Stall Recovery Levels

| Level | Evidence | Recovery | Exit Conditions |
| --- | --- | --- | --- |
| R1: Single nonconvergent solve | Complete matching numerical-failure response with healthy process/communication | Zero output, clear unsuitable caches, bounded fresh-input retry | Valid checked results or task failure |
| R2: Persistent planning failure/blockage | Repeated failures or candidates failing passage checks | Bounded replan/guide rebuild; end failed task before new goals | Executable new path or budget exhaustion |
| R3: Valid solutions without actual progress | Fresh valid results/nonzero requests but insufficient odometry/path progress | Distinguish control blockage, geometric trapping, chassis nonresponse | Actual progress or explicit trapped/execution error |
| R4: Process/protocol failure | Worker crash, IPC/protocol errors, invalid numerics | Revoke, fault-stop, controlled recovery under Section 3.2 | Fresh valid runtime context awaiting new goals |

If Controller/Guard rejects nonzero requests, report its reason before treating it as geometric trapping and adding motion. If final nonzero velocities reach an unresponsive chassis, report execution/hardware failure instead of increasing speed or repeatedly reversing experimentally. Stale inputs/unreliable localization prohibit autonomous escape.

## 3. Bounded Retries Instead of Permanent Shutdown or Infinite Solving

One numerical failure should not permanently disable a goal or cause infinite recomputation. Initial strategy, with budgets fixed after field timing checks:

1. On first solve failure, immediately output zero and retain raw error/diagnostics.
2. Obtain fresh inputs, clear unsuitable warm-start caches, and retry once.
3. On repeated failure, end FollowPath with explicit solve failure and allow the existing BT one replan.
4. If replanning still fails, end navigation, stay stopped, and await a new goal.

Count retries per navigation task, without resetting on periodic path updates. Include FollowPath reconstruction/BT replanning; do not store budgets solely in Action-local objects reset on recreation.

Clear consecutive failures only after an explicit stable-running window to avoid sustained success/failure jerking. Record stable windows and per-attempt/total retry budgets in configuration/diagnostics.

Keep consecutive counts separate from task totals: Stability cannot renew cumulative retries, escapes, or recovery time. Every recovery uses monotonic deadlines and exits on count, single-duration, or total-duration exhaustion. One valid solution/brief turn cannot extend recovery indefinitely.

Retries neither restart Worker, clear real fatal faults, nor extend source validity. Before clearing caches/retrying, ensure invalid results cannot authorize motion; never sustain failures with old nonzero commands.

### 3.1 Cross-Component Recovery Contract

Worker exception classification alone is insufficient. Validate each layer:

| Component | During Recoverable Failure | On New Goal/Successful Recovery |
| --- | --- | --- |
| Worker/IPC | Return explicit failure/raw solver info, no executable velocity or false success; keep accepting requests | Clear old solve state for new tasks/requests and use fresh inputs |
| ROS2 main node | Publish zero/failure status; complete failure envelopes are not valid plans | Only postprocessed, revision-checked valid results become motion sources |
| Controller | Separate planning failures/fatal faults; retain result expiry | Protocol-based same-task retries; new identities for new tasks; no erroneous residual fatal latch |
| Guard | Zero without valid current results; heartbeats cannot replace plans | Require current source/full grant handshake; reject stale replay |
| BT/task manager | Bounded replans, cumulative budgets, correct failure/cancel termination | New tasks inherit no old trajectories/waits; canceled tasks never restart |

If recovery exceeds existing deadlines and causes runtime faults, do not clear them directly. Fix protocol/timing or use controlled recovery; never extend health/authorization timeouts merely to pass tests.

Maintain task budgets/cancellation in the integration layer spanning multiple FollowPaths. UI7 uses existing Nav2 BT boundaries; production CogNav is outside scope. Do not claim CogNav supports new automatic retries; direct clients retain terminal failures, independent new-goal retries, and identity isolation.

### 3.2 Controlled Recovery After Fatal Faults

Add or clarify controlled runtime recovery without rebooting the machine. Keep it separate from new-goal retry and normal manual arming; ordinary startup still arms automatically under existing readiness rules.

Recovery flow:

1. Stop old-task execution and revoke grants; independently confirm zero output and fresh stationary odometry, not just terminal Actions.
2. Preserve first fault/minimal diagnostics, stop failed components, and verify old processes/Workers exited. Failed stopping/confirmation fails recovery and retains stopping.
3. Rebuild components appropriate to fault scope with new boot/generation/context, including the full UI7 set if needed; clearing one Python boolean is insufficient.
4. Recheck versions, communication, scans, odometry, localization, footprint, and Guard. Old commands/grants/late messages cannot cross recovery boundaries.
5. Once ready, await new goals without resuming old tasks, retries, or prior nonzero commands.

Allow one bounded operation per call; merge/reject duplicates instead of restart loops. Failures retain stopping and report stage/original fault, permitting a later explicit retry after inspection. Do not start/stop unrelated CogNav, UI8, chassis, or arm processes.

Validate process crashes, stop timeouts, rebuild failures, duplicates, replay, and cancellation in isolated tests before field use. Success requires old-process exit, fresh ready identities, zero without goals, and executable new goals, not only a successful service response.

## 4. Fix Numerical Causes of ECOS Nonconvergence

Use offline replay to establish repeatable baselines on identical field input and distinguish data, state, and conditioning problems.

### 4.1 Checks

- Finiteness/scaling of inputs, objectives, constraint matrices, constants.
- Degenerate obstacle-distance linearization or duplicate/nearly coincident constraints.
- Conflicts among velocity, acceleration, measured speed, and reference paths.
- Invalid warm starts after path/gear/bypass-phase changes.
- Ill-conditioning from strong penalties/distance variables.
- Failing solve substage, raw codes, residuals, duality gaps, timing.

### 4.2 Fix Order

1. Fix input construction/state reset errors first.
2. Normalize confirmed variable/constraint scaling while preserving physical meanings/constraints.
3. Compare solver status, residuals, trajectories, and timing on identical field inputs.
4. Evaluate fallback solvers only when necessary; fallback success cannot replace independent validation or directly publish velocity.

Reject negative return codes; approximate solutions need explicit verifiable acceptance criteria. Do not relax collision constraints, execute failed-result velocities, or default to higher iteration/time limits.

Distinguish valid solutions from correctly recognized recoverable failures. The latter proves fault handling, not numerical convergence repair.

### 4.3 Independent Numerical Acceptance Criteria

Create a small checksummed/provenance-tracked set containing reproducible failing cone programs, complete solve contexts where capturable, adjacent normal samples, and relevant phase changes. Mark missing context explicitly; single cone replay cannot replace stateful validation. Store large arrays separately; Git records capture/solver/dependency versions, paths, SHA256.

Run and record separately:

1. Fixed cone replay: Repeat identical inputs and record codes, original-scale residuals/gaps, solution finiteness, iterations, timing. Undo scaling for physical residual checks.
2. Full-chain replay: Check reference paths, warm starts, robot geometry, obstacle mappings, phase changes; establish unchanged constraint meaning/no recurrent degeneracy.
3. Normal controls: Compare trajectories, controls, clearance, solve success, and p50/p95/max cycle time; success must not buy unacceptable quality/budget regression.

Fix residual/geometry/approximate-solution/performance criteria before evaluation. Mark numerical repair passed only when independently valid solutions resolve reproduced failures without unacceptable normal-case regression. If only failure recognition/stopping succeeds, mark fault recovery passed and retain numerical work as incomplete.

Fallback solvers share total solve deadlines, task budgets, and validation; exhaustion returns failure without unlimited chains or refreshed source timestamps masking old inputs.

## 5. Integration with Existing Path/Bypass Fixes

Retain `unified-03` path continuity, rejoining, rejection diagnostics, and bounded guide rebuilding, with:

- Stable execution identity/task failure budgets during ordinary replanning.
- New tasks clear old bypass state, trajectories, solve caches.
- Invalid bypass candidates are planning failures, not automatically Worker process faults.
- Bypass exits satisfy rejoin geometry, heading, route matching, stability.
- No prior nonzero commands during solve failures.
- Identity, path revision, Worker generation, input/result freshness remain enforced.

Isolated tests do not establish physical path quality, traversability, or sustained stability. Retain normal speed/avoidance settings until logic/timing stabilize, then evaluate separately to preserve attribution.

### 5.1 Bounded Autonomous Escape

Implement/accept escape separately; new-goal retries do not establish autonomous escape. Handle perceptible traps with safe motion space, without guarantees for blocked routes, nearby obstacles, or inadequate sensing.

Detect stalls using actual odometry, valid path progress, goal-distance changes, final output, and Controller/Guard permission. Separate normal waiting, arrival braking, valid in-place turning, and actual stalls. No motion recovery during relocalization, stale input, or stopping requests. Success requires actual progress, not predicted progress/nonzero commands.

Recovery order:

1. Stop and replan on fresh obstacles.
2. Bounded guide rebuilding/alternate-side evaluation without oscillating sides or repeating identical failed actions.
3. With checked space, choose bounded in-place rotation/short reverse, then replan/rejoin.
4. Without safe candidates, actual progress, or remaining budget, end/report trapped and permit resubmission after field handling.

Each action needs maximum distance, angle, velocity, duration, abort conditions and shared task recovery budgets, fixed from sensing/braking capability before enablement. Reevaluate obstacles/progress after every action; no continuous prerecorded sequences.

Turning/reversing requires fresh scans/TF, trusted localization, directional sensing, complete base/arm footprint, swept-path checks, and existing independent authority/freshness/stopping. Disable reverse until rear sensing/full footprint checks are validated; bounded replanning/new-goal retry may ship independently.

Continuously recheck conditions; new obstacles, invalid inputs, footprint changes, cancellation, or new goals abort/revoke escape. New goals create new tasks without interleaved old commands. Nonzero output without chassis response becomes execution failure, not stronger escape actions.

## 6. Fix UI7 Startup Version Inconsistency

starterbutton caches script paths when creating buttons; disk changes do not update existing buttons. Reloading temporarily corrected this; use a stable entry going forward:

```text
Fixed UI7 entry
    → Read current release pointer on every click
    → Validate manifest/critical files
    → Load fixed environment explicitly
    → Verify component origins
    → Launch navigation
```

Atomically switch pointers and retain rollback versions. Bundles remain immutable; do not overwrite old content/redirect old paths to disguise switches. Reload an already-open launcher after first registering the stable entry.

Startup terminals display bundle ID, build commit, actual Controller/Worker/NeuPAN paths, map/config origins, and check results. Mixed versions/failed checks stop explicitly without silent environment fallback.

Acceptance must leave the launcher open, update pointers, click again, and verify actual process/shared-library origins; reading configuration alone is insufficient.

## 7. Separate Localization Waiting and Planning Failure

Runtime states include separate reasons/task identities for:

- Waiting for localization.
- Waiting for a path.
- Solving.
- Solve failure, preparing bounded retry.
- Current task failed, accepting new goals.
- Fatal fault, controlled recovery needed.

Restart may reuse localization initialization only with stationary robot, continuous odometry, unchanged map, and fresh data. Check position, orientation, frame, and age; otherwise relocalize on site.

Initialization still passes ordinary matching; never force READY or lower convergence thresholds. Current unready localization and earlier ECOS failure while READY are independent issues.

## 8. Implementation Order and Minimum Validation

| Phase | Work | Completion Criteria |
| --- | --- | --- |
| P1 | Classify/propagate solver faults across processes | Recognized single nonconvergence avoids permanent latching; real fatal faults stop |
| P2 | New-goal resets, bounded retries, cross-layer recovery | Fresh recomputation, no erroneous residual latches/replay; revisions cannot renew budgets |
| P2b | Controlled fatal-fault recovery | Revoke old execution, bounded fresh-identity rebuild, await new goals, stop on failure |
| P3 | Field ECOS numerical repair | Section 4.3 criteria; correct failure handling alone is insufficient |
| P4 | Stall detection/bounded escape | Distinguish planning/execution/trapping; checked candidates only, bounded no-progress exit, conditional reversing |
| P5 | Stable UI7 entry/version verification | Open launcher loads correct bundle after pointer change |
| P6 | Independent builds/isolated validation | Goal changes, recovery, escape cancellation, fatal rescue, actual origins verified |
| P7 | Short physical acceptance | Separately validate numerics, task recovery, escape, controlled rescue; document passed/pending scopes |

P3/P4 may proceed separately after interface agreement; release labels must reflect actual capabilities. Disabled reverse does not block standalone single-failure recovery or establish complete escape.

Required regression scenarios:

| Scenario | Expected Outcome |
| --- | --- |
| Single solve failure/recovery | Zero during failure; resume after fresh valid checked results |
| Persistent failure | Bounded retries then task exit, chassis stopped |
| New goal after failure | Clear old solve state and recompute fresh inputs |
| Late old result after new goal | Old identity/revision cannot command new task |
| Continuous path revisions | Continuous execution without unlimited budget resets |
| Worker crash/IPC/protocol faults | New goals cannot clear fatal faults |
| Invalid numerics/shapes | No ordinary-retry downgrade or nonzero output |
| Cancel/retry race | Cancel revokes first; late retries cannot restart canceled tasks |
| Cached launcher/release switch | Actual process/module origins match manifest; mixed versions rejected |
| Cross-layer recovery state | Worker accepts, Controller/Guard avoid false latches, BT retries/terminates correctly |
| Alternating success/failure, Action reconstruction | Separate consecutive/total budgets; no infinite retries/sustained jerking |
| Valid solution without motion | Distinguish rejected authority, chassis nonresponse, trapping; no blind acceleration |
| Valid turning, arrival slowing, localization waits | No false escape triggers |
| Turning/reversing with safe space | Full sweeps, directional sensing, actual progress, budgets; disabled if unmet |
| No route, missing rear sensing, new obstacles | No unsafe motion; bounded trapped report permitting manual handling/retry |
| New goal/cancel racing escape | Stop old actions; no stale results in new tasks or compensating cancel motion |
| Controlled fatal-fault rescue | Old process exits, fresh identities ready, zero without goal, new goal executable; stop on failure |
| Stop timeout, rebuild failure, duplicate recovery | Bounded operations, no restart loops/false success |

Complete offline replay/unit checks before isolated actual Worker/Controller/Guard ROS chains. Use independent Domains and no real chassis/arm drivers; remapping alone does not establish isolation.

After builds, packaging, and origin checks, switch only with field confirmation of stopped navigation/robot and held emergency stop. Maintenance sends no goals. Accept open short paths, single-obstacle bypass, postfailure new goals, cancel, blockage in order. Escape requires isolated sensing/footprint/budget validation before controlled open-site testing; active fatal injection occurs robot-disconnected first, never experimentally on goal-driven hardware.

Record final zero fraction, maximum command gaps, timing distributions, failures/retries, task terminals, execution/path identities. Record intermittent Action response timeouts separately rather than increasing all timeouts.

## 9. Delivery, Commits, and Rollback

- Small phase-specific commits with protocol, failure classification, default budgets, acceptance records.
- Exclude existing uncommitted experiments, field logs, other worktree outputs; start required work from explicit commit baselines.
- Independently build new runtime bundles and verify loaded paths; no process hot patches.
- Separately record source saved, build passed, isolated validation passed, physical acceptance passed; none substitutes another.
- Separately record numerical repair, single-failure/new-goal recovery, bounded escape, fatal rescue with test sets/budgets/disabled actions/conditions; no interchangeable passes.
- Stop tasks/confirm rest before complete-version rollback; never resume old goals or automatically remove motion restrictions.
- Keep production CogNav, UI8, old environments independent; document interface changes for maintainers rather than modifying their production adapters.

Delivery requires explainable failures, bounded retries, actual new-goal recomputation, no stale-result mixing, and reliable stopping after real faults—not merely renewed motion after goal resend. Try bounded escape only with safe space, otherwise exit and accept new goals after field handling. Controlled process rebuild avoids machine reboot without resuming old goals. Explicitly retain unvalidated numerics, escape scope, and physical behavior as incomplete.
