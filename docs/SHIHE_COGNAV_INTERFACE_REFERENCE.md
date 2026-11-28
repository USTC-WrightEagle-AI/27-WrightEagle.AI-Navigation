# Shihe CogNav Interface Reference

Based on Shihe `shihe/main` interface definitions at `2012864` and contemporary integration/development guides. This historical protocol supports checking requirements when maintaining shared R1 sources. Availability depends on the profile actually built/launched from the shared repository.

## Original Shihe External Contract

| ROS Entry | Historical Type | Purpose |
| --- | --- | --- |
| `/cognav/map_snapshot` | `shihe_cognav_interfaces/msg/MapSnapshot` | Provider submits a versioned, uninflated occupancy grid |
| `/cognav/provider_status` | `shihe_cognav_interfaces/msg/ProviderStatus` | Readiness, observation time, supported map versions |
| `/cognav/plan_global_path` | `shihe_cognav_interfaces/srv/PlanGlobalPath` | Start, waypoints, footprint, budget in; global path on the same map version out |
| `/navigate_to_pose` and `/navigate_through_poses` | Standard Nav2 Actions | Submit navigation goals; navigation executes and reports cancel, preemption, completion, or failure |

- `MapSnapshot` contains `api_version`, `provider_id`, `map_epoch`, `map_revision`, and `map` of type `nav_msgs/OccupancyGrid`.
- `ProviderStatus` contains `header`, `api_version`, `provider_id`, `sequence`, `map_epoch`, `map_revision`, `observation_stamp`, `ready`, `status`, `message`. Status values: `OK=0`, `STARTING=1`, `MAP_UNAVAILABLE=2`, `SENSOR_STALE=3`, `PLANNER_UNAVAILABLE=4`, `INTERNAL_ERROR=5`.
- `PlanGlobalPath` identifies requests with `api_version`, `client_id`, `request_id`, `provider_id`, `map_epoch`, `map_revision`; other fields are `start`, ordered `goals`, `footprint`, `allow_unknown`, `allow_reverse`, `budget`. Responses echo all six identifiers and return `status`, `message`, and `nav_msgs/Path` `path`. Status values: `OK=0`, `NO_PATH=1`, `MAP_MISMATCH=2`, `NOT_READY=3`, `INVALID_REQUEST=4`, `TIMEOUT=5`, `BUSY=6`, `INTERNAL_ERROR=7`.

Grids/paths use `map`; unknown cells remain unknown, and navigation supplies combined base/arm footprints. Advance revisions on map changes; use new provider identity/map epoch after provider restart or frame-origin changes. Fresh observations may confirm unchanged versions, but heartbeats cannot replace observations. Responses must match applied map, provider, and task identities bound by requests. Never reuse old paths after timeout, cancellation, expiry, or version mismatch. Queries alone create no motion tasks.

The legacy Shihe implementation validated navigation-side flow in isolated ROS; real CogNav algorithms/vehicles did not pass acceptance. Current shared R1 identity, continuation, stopping, and cancellation semantics govern.

## Integration Decisions for the Shared Repository

| CogNav Responsibility | Shared Repository Recommendation |
| --- | --- |
| Send goals/read results | Reuse Nav2 Actions; provide project-side scripts if needed with standard cancellation/results. |
| Compute paths for NeuPAN | Reuse `FollowPath`, optionally `UpdatePath`; package the existing bridge as an optional entry adapted to Worker health v2/current authorization. |
| Supply live global maps/planning RPC | Add optional dedicated ROS interfaces, map ingestion/version matching, planner adapter, and launch entry; retain shared NeuPAN control. |

`integrations/cognav/robot_live` has an experimental local-spool-to-`FollowPath` bridge with ownership/cancellation. It accepts only Worker health v1 while releases use v2, and release tooling explicitly excludes CogNav. First adapt/install this bridge, provide an opt-in launch, and validate disconnection, cancellation, and stale messages in isolated ROS. Existing RoboCup entry retains Smac. Build historical map/planning RPC only if CogNav actually owns those functions; ordinary navigation must not depend on an external provider unnecessarily.
