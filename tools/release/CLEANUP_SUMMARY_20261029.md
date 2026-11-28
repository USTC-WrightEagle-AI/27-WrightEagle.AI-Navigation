# Cumulative Planning Artifact Cleanup Summary (2026-10-29)

Per user request, this aggregates all deletion rounds since planning began, not one round.

| Category | Original Size GB (Decimal) |
|---|---:|
| Old build outputs | 4.583 |
| Duplicate temporary bundles | 0.301 |
| Abandoned candidates/old bundles | 4.915 |
| Historical raw test data | 4.787 |
| Duplicate candidate07 build/install | 1.043 |
| Duplicate system crash reports | 0.044 |
| Total | 15.673 |

Historical tests remain in a 431.8 MB archive; all 17,030 original files were deleted only after streamed extraction SHA256 comparison. Net logical reduction after archives: about 15.24 GB. Btrfs physical reclamation differs from logical sizes.

Retained core worktrees, development builds referenced by symlink-install, current bundle09, previous bundle08, three latest key test scenarios, concise reports, archive indexes, rollback configurations. Both bundles were reverified.

Removed task-temporary ledgers/UUID probes/scripts/Python caches, /var/tmp duplicate builds/installs and candidate remnants. System crash reports were deleted only when byte-identical to archived task reports. Earlier same-named NeuPAN files under /home, other projects, arms, and historical ROS logs were excluded. CogNav core unchanged; navigation not launched.

Scattered old acceptance directories were consolidated; archive-index.json maps old tests paths for restoration. Retired candidates are not directly replayable; rebuild from core sources rather than deleted candidate07/install.

Detailed inventory: /home/rpp/neupan_failstop_ws/reports/neupan_failstop_20261027/final-cleanup-20261029/cumulative-summary.json
Historical evidence: /home/rpp/neupan_failstop_ws/reports/neupan_failstop_20261027/final-cleanup-20261029/historical-test-artifacts.tar.gz
