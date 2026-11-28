# UI7 Passage Diagnostic Semantic Correction

2026-11-02. Diagnostic node changes only; NeuPAN, velocity control, stopping, and recovery are unchanged.

Previously the algorithm used path tangent as forward axis, lateral extrema of all scan points in a forward strip, and whole-footprint extrema. These may come from different longitudinal positions, without fitting paired walls or comparing one cross-section. Curves, front obstacles, and projecting arms can make results differ from physical side gaps. Original `ROUTE_TOO_CLOSE`/`TOO_NARROW` are not reliable traversability conclusions. This node does not stop motion or explain physical stall causes.

Correction uses `r1_passage_clearance_v2`:

- Rename old projection fields to `route_projected_left_margin_m`, `route_projected_right_margin_m`, `route_projected_span_m`; show `PROJECTION_ONLY` and explicit `diagnostic_only=true`.
- Add `robot_left_sampled_margin_m`/`robot_right_sampled_margin_m`: In base_link, compute complete footprint boundaries at each scan point's x cross-section, then minimum lateral differences per side. Points ahead/behind the footprint do not count as lateral gaps; unsampled sides output null.
- These remain sampled 2D scan margins, not 3D minimum distances, fitted walls, or safe-passage proof. Retain negative values indicating overlap rather than masking them by clamping to zero.
- Transform footprint frames explicitly; reject empty frames; use scan-time TF. Scan/path/footprint stamps older than the default 2 seconds or clearly future-dated cause WAIT and marker clearing, avoiding interpretation of stale paths after task completion.

Validation: Three C++ regressions cover symmetric gaps, false alarms from protrusions at differing x, missing sides, and signed overlap; diagnostics compiled separately. Isolated Domain 192 verified symmetric published JSON margins and expired WAIT. No immutable bundle, pointer, or physical node was modified/restarted.

On-site capture lacked the original path, preventing full reproduction of the old -3.1 cm projection. A new value on another axis cannot prove equal/unequal physical side gaps. Raw evidence: `/home/rpp/neupan_failstop_ws/reports/narrow-stall-20261102/`.
