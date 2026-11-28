# Seamless Same-Task UI7 Path Handover: Implementation Constraints

Current protocol treats same-task new paths as new grants, invalidates old results at PREPARE, clears raw/
smoothed velocities, and requires zero on both streams before COMMIT. Two isolated real-solver updates
caused approximately 0.60/0.52 seconds of final zero velocity. Users request trusted old state during brief handovers;
removing zero checks alone permits identity-free Twist tails into new execution, violating revocation/replay protection.

## Required Protocol

1. Permit increasing path revisions only within the same authority, Controller, attempt, Worker boot/generation;
   new goals, cancellation, faults, and unauthorized generations cannot reuse old results.
2. PREPARE may retain an immutable last-committed result only while original sampling, solve, and publication times
   meet existing limits and health/authority remain valid. Duplicates, heartbeats, and new PREPARE cannot refresh it.
3. Worker accepts new paths/produces results concurrently while retaining original revisions, request/scan/task identities;
   never relabel old results. When new results are unavailable, stop after old expiry and end the task within bounds.
4. The smoother publishes actual accepted-input time, linear/angular targets, and corresponding output. Guard matches input to
   valid new-route results and current smoothed output, establishing processing. Matching or differing targets may
   handover continuously; without matching ACK use the zero-tail barrier. Old smoothers lack ACK support and cannot handover seamlessly.
5. Final Guard independently enforces these checks; Controller proposes handovers but cannot authorize them.
   Cancellation/Worker faults revoke immediately at any handover stage; intermediate/terminal states remain observable.

## Acceptance

Cover seamless matching/differing commands, missing-ACK fallback, old expiry, duplicates, late old-task results,
cancel/preemption/fault, consecutive revisions, grant/heartbeat loss, smoother delays, new obstacles, and out-of-order new/old
sources. Validate the real Controller/Worker/Guard/smoother chain on separate final topics,
robot-disconnected. Isolated tests cover key states; field behavior and remaining timing require candidate acceptance and hardware measurements.
