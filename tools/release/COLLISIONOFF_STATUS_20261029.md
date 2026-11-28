# HW1 Collision-Check Adjustment Closeout (2026-10-29)

Code commit: `0e4b48e56909bfad23cf606b631278f498ef69c5`.
Latest user request: Commit/close out first; no physical acceptance or production UI7 switch yet; CogNav unchanged.

HW1/UI7 candidates remove extra obstacle checks: Guard no longer constructs collision geometry
or subscribes to its own scans/dynamic footprints/meshes. Three launches and UI7 allow only
collision_check_enabled=false. The same-named final node retains A+ authorization, Worker/source/command timeout
stopping, finite/speed limits, odometry/localization checks. NeuPAN algorithm/avoidance inputs are unchanged.

Required validation completed: Independent Guard build, authorization 15/15, entry/UI7 4/4;
all eight packages built BUILD_TESTING=OFF; candidate07 inventory 492 files;
bundle08 inventory 651 files; actual installed-chain tests 3/3 (without extra geometry inputs, FATAL stopping,
Worker scan-loss stopping), with correct bundled Worker/solver origins.
No repeated full regression. Retain the baseline failure where old Guard still blocked on geometry expiry despite disabling its switch.

Complete candidate: `/var/tmp/r1-neupan-candidate07-20261029`.
Fixed directory: `/home/rpp/neupan_failstop_ws/release_bundles/20261029-a-plus-08`.
Fixed payload hashes match the bundle passing those three tests. Relocation compatibility,
UI7 input tracing, and actual Controller/core/plugin/Guard maps checks passed.
Build/tooling both use the code commit above; this later documentation commit does not modify the bundle.

After field emergency-stop confirmation, a no-goal, unarmed, isolated-final-output startup observation produced:
491 all-zero isolated samples; actual /cmd_vel had no publishers during observation.
RViz initially failed without desktop variables; UI DISPLAY/XAUTHORITY restored normal opening.
Localization still awaited map→base; no initial pose or navigation motion tests were performed.
Missing localization, inflation warnings, and shutdown exceptions remain in original logs;
partial chain success neither closes them nor establishes complete physical readiness.

Currently NOT_DEPLOYABLE: All deployment approval/physical gates remain false; production entry unchanged.
Per "close out before hardware tests", this motion-disabled instance stopped while existing chassis drivers remained.
Future field work: Localization/original recovery, release/rollback checks, physical acceptance;
historical intermittent DDS/health issues remain open. NeuPAN avoidance is not a zero-risk acceptance conclusion.

The original plan was revised at its attachment path. Detailed report and all raw failure/pass logs:
`/home/rpp/neupan_failstop_ws/reports/neupan_failstop_20261027/wp7-collisionoff-review.md`.
