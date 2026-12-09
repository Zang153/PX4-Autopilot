# SD Workbench Short Name Consistency Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make every exported SD package use its unique UAV Delta workbench short name, migrating S25/S26 away from the unrelated S18/S19 identifiers without changing checkpoint identity or slots 43–46.

**Architecture:** `short_names.json` remains the workbench/Gazebo authority. The PX4 exporter derives package names from `short_id` before legacy run IDs and rejects registry/SD manifest mismatches. A one-time PC2 conversion uses the existing verified exporter to regenerate only four archives, after which normal sync/export remains idempotent.

**Tech Stack:** Python 3, pytest, PyTorch, UAV Delta RAPTOR exporter, PX4 CMake/Ninja.

---

### Task 1: Add naming regression tests

**Files:**
- Modify: `Tools/policy_bank/test_export.py`
- Test: `Tools/policy_bank/test_export.py`

- [ ] Add a test requiring `_package_label` to return `S25_best` for `short_id=S25` even when the alias list contains the incorrect legacy value `s18_best`.
- [ ] Add a test requiring `_validate_registry_package_names` to reject an SD row named `S18_best.tar` when its registry entry is S25, and accept `S25_best.tar`.
- [ ] Run the focused tests with the PC2 experiment Python and required `PYTHONPATH`; verify they fail because the new behavior/validator is absent.

### Task 2: Enforce workbench names in the exporter

**Files:**
- Modify: `Tools/policy_bank/export.py`
- Test: `Tools/policy_bank/test_export.py`

- [ ] Implement `_package_label` as `entry.short_id.upper() + "_" + role` when `short_id` exists, otherwise use `entry.run_id.upper() + "_" + role`; do not derive a new package name from an arbitrary alias.
- [ ] Implement `_validate_registry_package_names(registry, packages)` so every package ID and filename equals `_package_label(entry)` and `<label>.tar`, respectively, raising `ValueError` with the policy ID and expected filename on mismatch.
- [ ] Call the validator after package collection and before publishing `sd_manifest.json` or firmware indexes.
- [ ] Run focused tests and then all `Tools/policy_bank` tests; require zero failures.

### Task 3: Regenerate the four official PC2 packages

**Files:**
- Delete after verified migration: `policy_bank/bank_v1/S18_best.tar`, `S18_final.tar`, `S19_best.tar`, `S19_final.tar`
- Create: `policy_bank/bank_v1/S25_best.tar`, `S25_final.tar`, `S26_best.tar`, `S26_final.tar`
- Modify: `policy_bank/sd_manifest.json`, `policy_bank/manifest.json`
- Modify generated indexes: `src/modules/mc_uav_delta/policy/bank.hpp`, `src/modules/mc_uav_delta/module.yaml`

- [ ] Save the current workbench `/api/state` snapshot and transfer it to PC2 as `/tmp/uav_delta_state.json`.
- [ ] On PC2, stage `S25_best`, `S25_final`, `S26_best`, and `S26_final` with `policy_bank.export._package(..., create=True)` using the existing registry checkpoints and slots 43, 44, 45, and 46. Require exact checkpoint SHA, full parameter-byte checks, native/tar replay error below `1e-5`, and expected internal `checkpoint_name` before publishing any staged file.
- [ ] Replace the four corresponding SD manifest rows with the generated package records, leaving every other row and slot unchanged, then publish the staged tar files and render firmware indexes.
- [ ] Run the registry importer with the workbench snapshot so `tar_package_id` is regenerated from the corrected SD manifest while preserving the uncommitted S31 Final90 update already present on PC2.
- [ ] Remove the four misnamed old tar files only after the new archives and registry pass validation.

### Task 4: Update operational documentation

**Files:**
- Modify: `Tools/policy_bank/README.md`
- Create: `docs/superpowers/plans/2026-12-09-sd-workbench-short-names.md`

- [ ] State that workbench, Gazebo, SD filenames, and QGC labels use the same unique short name; require matching internal checkpoint names for newly exported short-ID packages while preserving historical internal names in slots 1–42.
- [ ] Record slots 43–46 as S25/S26 and update the registry status to 60 validated checkpoints with no Final90 pending entries.
- [ ] Keep `flight_eligible=false` unchanged for every policy.

### Task 5: Verify and publish PC2

- [ ] Run the full policy bank pytest suite with PC2 dependencies and require all tests to pass.
- [ ] Run the real exporter twice. The first run must preserve and verify all 60 packages with no new exports; the second must leave all file hashes unchanged.
- [ ] Audit all 37 workbench run names and all 60 registry packages for duplicate short names, duplicate best/final package names, duplicate slots, missing files, SHA/CRC mismatches, and legacy S18/S19 deployment names. Require zero errors.
- [ ] Review `git diff`, include the pre-existing S31 Final90 manifest update, commit the focused fix on `sunray-uav-delta-test`, and push that branch to origin.

### Task 6: Restore and update Mac

- [ ] On Mac, restore only the tracked files modified by the prior local naming attempt and remove only its four untracked S25/S26 tar files.
- [ ] Run `git pull --ff-only` and require the Mac HEAD to equal the new PC2/GitHub commit with a clean worktree.
- [ ] Verify the Mac S25/S26 tar hashes against PC2, confirm S18/S19 deployment files are absent, and build the 7-Nano target without flashing hardware.
