# UI7 Jerking/Oscillation Observations and Diagnostic Encoding Defect

Confirmed physical release: 20261102-passage-diagnostic-05. Users reported jerking/lateral oscillation, but all command stages were already zero during sampling, so its origin is unconfirmed. Repeated execution_context_changed means context changed during solving and old results were discarded; no synchronized moving trajectory proves this caused jerking. Do not relax identity/freshness checks based on it.

A definite scheduler_exception occurred: ValueError: Out of range float values are not JSON compliant; Worker/Controller/Guard then latched stopping. Last published semantics had arrive=true; the final path repeated endpoint positions with differing orientations. Full failing-cycle semantics were not persisted, so the exact field is not confirmed on site.

Offline reproduction: Empty optimized horizons make path deviation return inf, an existing unavailable-measurement sentinel for stopping, but raw semantic inf encoding triggers the same JSON error. Only these two diagnostic measurements now encode unavailable values as null and add measurement_valid. Control keeps original values; nonfinite actions/trajectories remain rejected without global NaN/Inf filtering. Three serialization regressions passed: empty trajectories, existing NumPy types, invalid-data rejection. Source fixes are undeployed and do not establish oscillation resolution.

Evidence: /home/rpp/neupan_failstop_ws/reports/oscillation-20261102/. Future collection must cover motion and synchronize raw NeuPAN steering, stabilizer/gear waits, Controller, smoother, Guard, odom, and path_version to locate the source of jerking/oscillation.

## Diagnostic Exception Isolation Fix and Deployment

Follow-up dcb9b81 isolates timing/semantic construction, encoding, and publication after validated motion-result publication. Exceptions do not call scheduler fatal handlers; diagnostics_degraded, cycle_id, errors/counts, throttled tracebacks, and brief diagnostic_events.jsonl events are recorded. Handler logging/DDS failures are also isolated. Actions, trajectories, IPC, provenance, and their JSON remain outside this boundary with existing fail-stop behavior. Health/source lifetimes are unchanged; missing diagnostics cannot grant motion.

49 unit regressions passed, including empty-trajectory unavailable deviation, invalid action/source rejection, and diagnostic isolation. Existing execution-context fixtures gained required SolveBudget initialization. Domain 192 with real Worker/NeuPAN, Controller, smoother, Guard passed eight consecutive diagnostic publication exceptions while fresh/nonzero outputs, cancel, and new goals continued without fatal latching; real Worker faults still zeroed outputs and ended tasks. Sensors were synthetic, with no physical motion. The new test initially asserted before .5 seconds; corrected waits passed without production timeout changes.

Release: /home/rpp/neupan_failstop_ws/release_bundles/20261102-diagnostic-isolation-06; build/tooling source dcb9b81dc1c4a7d91fc28f1bc7dcc5b9f88c55df. Eight packages built independently; 594 install files and 773 bundle files verified. UI7's fixed entry now selects this bundle. No new physical navigation was started; acceptance remains incomplete. Deployment records: /home/rpp/neupan_failstop_ws/reports/oscillation-20261102/fix06-deployment.json.

The previous monitor exited after a SQLite recording lock conflict; its bag was reindexed and retained. New recording /home/rpp/neupan_failstop_ws/reports/live-navigation-20261102-161148/ runs in the background; inspect only processes/logs, never the database being written. Recording rediscovers restarted topics but cannot recover navigation during the interruption.

This fixes diagnostic-triggered false latching, not proven jerking/oscillation, and clears no real running-component faults. Once old navigation exits, the next UI7 start establishes fresh context without sending/replaying old goals automatically.
