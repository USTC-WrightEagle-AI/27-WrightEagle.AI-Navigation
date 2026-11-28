# Navigation Versions, Baseline Snapshots, and Restoration

`r1_navigation` is the main repository; Git stores only sources, tools, dependency inventories, robot configuration, and snapshot indexes.
`/home/rpp/navigation_snapshots/<ID>/` stores actual source bundles, files/uncommitted changes,
ROS/underlay installs, Python environments, maps/models, and runtime state. JSON-formatted `.yaml/.repos`
files are valid YAML 1.2; tools use only the Python standard library.

## Current State and Boundaries

Record main worktree, A+ development worktree, and actual UI7 release separately; one commit cannot
represent all three. `dependencies.lock.yaml` is an older manual reference; complete captures use
`deployment/dependencies.repos` and snapshot inventories. Dirty worktrees retain binary patches,
untracked-file lists, and actual source archives without automatically committing others' solver edits.

Record `captured`, `built`, `restored`, `navigation_validated` independently. This capture neither
reconstructs October 16 history nor establishes physical acceptance; do not create `*-validated-*` tags.
Without successful physical-navigation bags, explicitly record NOT_RUN; do not launch navigation, arm, or send goals for capture.
External dependencies may include absolute paths, links, and local system libraries; sources/locks alone cannot establish offline restoration.

## Capture (Reject Existing Snapshot IDs)

```bash
cd /home/rpp/r1_navigation
/usr/bin/python3 tools/snapshot/capture.py --id 20261029-baseline-01 --runtime
/usr/bin/python3 tools/restore/restore.py /home/rpp/navigation_snapshots/20261029-baseline-01
/usr/bin/python3 tools/snapshot/register.py /home/rpp/navigation_snapshots/20261029-baseline-01
```

`--runtime` only reads actual ROS graphs/parameters/TF, with per-command timeouts. Missing nodes, unreachable services,
or TF require inspecting runtime returncodes; empty graphs do not establish acceptance.
Capture does not source `.rpprc`; explicitly load ROS, underlay install, then actual UI7 release install.
Global scripts are retained as historical configuration only, never executed. Parameter values/process maps stay in private snapshots.
Private directories use 0700; credential filenames/suspected password assignments are excluded and listed separately. This is not an arbitrary Git-history
secret scanner; review bundles/runtime parameters before sharing. Tokens must not enter Git indexes.

Git bundles contain reachable history; source archives contain actual worktrees. Restoration cannot just check out HEAD
and ignore patches. Underlay sources outside independent repositories remain in underlay-source archives.
Snapshots retain full venv, ROS, and validated navigation installs as same-machine archives, not portable images.
System versions are locked, but offline_complete=false until all deb/wheel/CUDA/external libraries are collected.
Complete offline recovery needs OS/dependency images or matching deb/wheel repositories and independent validation.

## Verify and Restore into Isolation

1. Find storage from Git `snapshots/<ID>/manifest.yaml`; first verify manifest and
   checksums SHA256 against Git pointers, then verify all files with the restore tool.
2. `--compare-live` compares current original-path files/symlinks read-only,
   without proving loaded code matches disk. Check actual loaded origins through runtime/package-prefixes.json
   and runtime/processes.json maps/interpreter/process paths.
3. Extract selected archives in isolation, rejecting existing destinations/path traversal:

```bash
/usr/bin/python3 tools/restore/restore.py /home/rpp/navigation_snapshots/20261029-baseline-01 \
  --artifact payload/calibration.tar.gz --destination /home/rpp/navigation_restore/calibration-test
```

Symlinks/hard links are recorded in DEFERRED_LINKS.json rather than created automatically. Review all
absolute links/library dependencies before restoration; extraction success is not executability. Production paths are not default destinations.

4. Run `git clone <bundle> <NEW_DIRECTORY>` from sources/*.bundle, checking out repositories.json
   commits. Source archives contain final dirty-tree content; alternatively restore HEAD→index patch→
   worktree patch and verify untracked files (worktree patches are already against HEAD; avoid double application;
   index patches restore staging only). Use build-settings/Python/system locks to check new environments,
   not blindly install onto the robot; build in a new workspace.
5. After full restoration, verify package prefixes, Python modules, shared-library maps, parameters/TF, map/calibration checksums,
   and validate startup/rollback with chassis motion disabled. Physical navigation/stopping acceptance requires separate operator authorization.

## Tags and Immutability

Captured baselines use `nav-baseline-<ID>`; only archived successful physical acceptance permits
`nav-<DATE>-validated-<NUMBER>`. Tags point to commits containing indexes/locked inventories; annotations
include snapshot manifest SHA256. Check nonexistence before creation; never use `git tag -f`.
Local Git cannot prevent administrator tag deletion/modification; configure remote protected tags/backups. Do not push automatically.

## Startup Environment Migration

New `tools/starterbutton/navigation_environment.bash` explicitly loads fixed ROS/underlay environments;
main UI7 scripts use it instead of `.rpprc`. The console still selects
bundle09 from acceptance-scope records; this repository cleanup does not hot-replace it, and its old environment dependency is captured. The next
bundle switch must include the new environment file/reverify origins; do not claim the old release already includes this change.
