# Arm Self-Echo Repair Record

Objective: Validate pose consistency, sensor-time alignment,
3D filtering, and continuity without chassis connection or physical motion. UI7 still uses v7; development builds are not deployed.

## Phase One: Pose and Cache

Cache validation compares TF for every part, including gripper transforms when arm joints are unchanged. Translation/rotation
above thresholds triggers reprojection; stable TF reuses caches. A single missing TF may reuse geometry only when compatible with current joints
and the last successful validation remains fresh. Persistent expiry/incompatible poses stop old-geometry filtering
and publish degradation/fault reasons. Joint states require joints 1–7 exactly once, finite values, fresh increasing timestamps;
duplicates/stale messages cannot extend validity. Time sequences may restart after a sampling-clock rollback.

An isolated ROS Domain 197 ran the actual footprint node with 36 simulated part TFs and dual-arm joints: independent gripper motion
updated projection; brief TF loss retained output; persistent expiry stopped old geometry; recovery resumed output.
Repeated stale joint timestamps or duplicate names could not extend validity; fresh messages restored operation.
TF pose comparison also has unit coverage. TF loss/recomputation/filter performance still need joint validation with the full real solver chain.

Read-only sampling: Front `/lidar/pointcloud` has float64 per-point timestamps sampled as absolute nanoseconds;
rear `/scan` has 2400 beams, approximately 28.34 microseconds time_increment and 68 ms scan time.
Sampled arm-state ages were at most approximately 4.4 ms / 84.3 ms; these are one-off samples, not upper bounds.

## Incomplete Work

Scan-time TF interpolation, front 3D/rear cross-section filtering, labeled replay, and continuity/load validation remain
unimplemented. Phase one is not full repair completion and does not justify switching UI7.

## Independent Foundations for 3D Queries and Time Grouping

Added independent triangle-mesh surface-proximity queries and sensor-time grouping. Tests distinguish points sharing XY
but differing in height, front absolute-nanosecond/rear per-beam times, and invalid inputs.
Queries currently check surface distance within tolerance only, **not closed-volume containment**, and do not process actual
scans yet; they are neither a complete filter nor proof of no missed echoes.

Offline tests used 36 real meshes and 20000 synthetic points/frame: index construction about 4.63 seconds,
three-frame query mean about 5.36 ms/frame. Excluded are TF lookup, time grouping, ROS serialization, real point-cloud
distribution, and navigation load; this is not an end-to-end latency bound. Filtering, historical pose interpolation, degradation,
labeled replay, and real-solver continuity validation remain incomplete.

## 3D Shadow Pipeline and Initial Offline Tests

Added an independent shadow node subscribing only to raw front clouds/rear scans, grouping TF queries by point/beam time;
it publishes only `/r1_self_filter_3d_shadow/*` and is not integrated with UI7. Closed meshes use surface proximity plus containment;
open meshes use surface proximity only, with parts explicitly listed rather than claiming complete containment.
After excluding zero-area triangles during topology checks, 17/36 actual model parts passed strict closure;
the other 19 retain holes/nonmanifold connections. Left-arm link5 has a boundary spanning about 0.168 m;
automatic hole filling cannot establish agreement with hardware.

During brief TF loss, reuse the previous pose only with bounded adjacent-pose motion and time gap,
marking degradation. The last filtered frame may also be reused within its original input validity, **preserving original
timestamps** rather than extending lifetime by retransmission. Significant motion, insufficient history, and expiry cannot be presented as fresh TF.
Synthetic tests cover historical rather than latest poses, neighboring heights, brief TF loss, expiry, and recovery.

An approximately 8.6-second read-only sensor/TF recording was replayed in isolation through actual point-cloud conversion/fusion: front cloud
76/76 frames, rear scans 127/128 (initial historical TF unavailable). Stable fusion observed
72 frames with maximum receive gap around 130 ms and no internal queue drops; real points were unlabeled. With the actual
NeuPAN solver connected to shadow filtering/fusion and synthetic sensors, all 58 final velocity samples around a 160 ms single-part TF gap
were nonzero. All 7176 synthetic samples from surfaces and ±5 mm along normals across 36 meshes
were identified; pure geometry on three random 20000-point frames averaged about 5.36 ms/frame. These limited tests
do not establish physical false-removal/missed-filter rates or real-time performance under complex motion.

Still incomplete: Deep-point handling/model coverage for open parts, labeled false-removal/missed-filter comparisons, timing
accuracy/load stress, production-chain integration, and full regression. The shadow node is not for control; do not switch UI7.
