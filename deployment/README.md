# Deployment inventory

[Chinese](readme_zh.md)

These files were captured for `snapshots/20261029-baseline-01`; they neither reconstruct the machine's October 16
runtime state nor establish that physical navigation was validated.

- dependencies.repos: 29 actual Git roots and exact commits; see the snapshot's
  sources/repositories.json for path mappings and dirty states. Complete source archives also cover source outside independent Git repositories.
- python.lock: Exact installed versions in two interpreter environments; not a pip installation lock with wheel hashes.
- system-packages.lock: Actual locally installed dpkg packages, versions, and architectures.
- build-settings.yaml: Compilers, flags, and source/dependency directories from actual CMakeCache files.
- profiles/r1-hw1.json: Explicit path inputs for the next capture; does not modify deployed programs automatically.

The profile's `ui_button` must match the external starterbutton configuration. Repository templates use `7.Dual-Lidar NeuPAN Navigation`; synchronize the deployed button name before using this capture profile.

Do not manually edit inventories to claim a validated version. Use a new snapshot ID for each capture and retain the old index until registration;
Git inventories may advance, so check out the matching baseline tag before restoring an older version. Large files and uncommitted patches
remain in snapshot storage, outside normal Git history; see ../docs/restore.md for restoration steps.
