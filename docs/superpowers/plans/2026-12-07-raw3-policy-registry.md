# Raw3 H32 Policy Registry Implementation Plan

> 2026-12-09 后续修订：SD 部署包也已统一使用工作台唯一短名。S25/S26 不再使用 S18/S19 作为部署文件名；涉及旧部署命名的内容由 `2026-12-09-sd-workbench-short-names.md` 取代。


> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a PX4-hosted raw3_h32 registry that imports all eligible completed checkpoints, drives the existing single-host Gazebo backend, and exports validated SD packages without duplicating or prematurely assigning slots.

**Architecture:** `Tools/policy_bank/` owns schema validation and one-shot synchronization from dashboard state into `policy_bank/`. `uav_ws` consumes that registry as its catalog source while preserving aliases and on-demand inference. The existing `pack.py`/`uav_foundation_mjlab.raptor.export` path performs byte- and numerically-verified tar generation.

**Tech Stack:** Python 3.12, PyTorch, NumPy, ROS 2 Jazzy, colcon, pytest, JSON, SCP/SSH, Git.

---

## Conventions

PC2 PX4 is aligned at `44aa41d6c1`. PX4 changes stay on `sunray-uav-delta-test`; `uav_ws` changes stay on `pc2-dev`. Do not modify training artifacts or other branches. Use temporary directories for fixtures and atomic replacement for registry output. Do not start flight, auto-commit, or upload SD until the user has reviewed results.

### Task 1: Registry schema and one-shot dashboard import

**Files:**
- Create: `Tools/policy_bank/registry.py`
- Create: `Tools/policy_bank/__init__.py`
- Create: `Tools/policy_bank/test_registry.py`
- Create: `policy_bank/manifest.json`
- Create: `policy_bank/checkpoints/<run_id>/{best,final}.pt`

- [x] **Step 1: Write failing import tests**

Use two completed runs: one raw3_h32 with evaluations and one pending raw3_h32, plus a hidden-64 run. Assert exact file hashes, validated/pending states, out-of-scope filtering, and idempotent second import.

```python
def test_import_is_scoped_and_idempotent(tmp_path):
    result = import_state(fixture_state(), tmp_path, local_host="PC2")
    assert result.total == 2
    assert result.validated == 1
    assert result.pending == 1
    assert result.out_of_scope == 1
    assert result.gazebo_ids == ["s02_best"]
    assert result.tar_slots == []
    first = snapshot_files(tmp_path)
    second = import_state(fixture_state(), tmp_path, local_host="PC2")
    assert second.total == 2
    assert snapshot_files(tmp_path) == first
```

- [x] **Step 2: Run tests and confirm failure**

Run: `python3 -m pytest Tools/policy_bank/test_registry.py -q`
Expected: import failure because `Tools/policy_bank/registry.py` is absent.

- [x] **Step 3: Implement schema, source copy, and atomic manifest writing**

Implement `import_state(state, px4_root, local_host="PC2", source_resolver=None)`. `source_resolver` may be injected for tests; production resolves `PC2` locally and `PC`/`server` via `scp -q`. Registry IDs are lowercase run ID plus `_best`/`_final`. Reject hidden!=32, duplicate IDs, path escape, missing checkpoint, bad SHA256, wrong observation spec/config, or non-raptor rotor convention.

Write each checkpoint to `policy_bank/checkpoints/<run_id>/<role>.pt` through a sibling `.tmp` and `os.replace`. `manifest.json` uses `uav_raw3_h32_policy_registry_v1` and records final90 status, Gazebo readiness, source metadata, golden actions, and aliases. Validated means a nonempty evaluations list in which every record's SHA256 matches the checkpoint; any mismatched record rejects the import. Pending has no matching evaluations and is excluded from both Gazebo and new tar slots.

- [x] **Step 4: Run the real import and validate counts**

Run the import against the current dashboard state. Expected from the actual dashboard snapshot: registry 52, validated 45, pending 7, out_of_scope 14. Existing banked slots are preserved; no new tar slot is assigned during registry import. Re-run and prove no duplicate entries or changed files.

### Task 2: Generate the Gazebo catalog with stable aliases and relative registry links

**Files:**
- Modify: `src/uav_policy_catalog/uav_policy_catalog/catalog.py`
- Create: `Tools/policy_bank/gazebo.py`
- Modify: `src/uav_px4/uav_px4/control_bridge_core.py`
- Modify: `src/uav_autonomy/uav_autonomy/commands.py`
- Modify: `src/uav_autonomy/uav_autonomy/controller_relay.py`
- Modify: `config/raw3_policies.json`
- Test: `src/uav_policy_catalog/test/test_catalog.py`
- Test: `src/uav_autonomy/test/test_commands.py`
- Test: `src/uav_px4/test/test_control_bridge_node_contract.py`

- [x] **Step 1: Add failing alias tests**

Verify canonical `p04_best` and alias `c100_best` resolve to the same entry, `POLICY_PROFILE=c100_best` works, and `server-dc8042d1_best` retains alias `s18_best`. Unknown IDs remain rejected.

- [x] **Step 2: Implement optional catalog aliases**

Extend `PolicyEntry` with `aliases=()` and validate each alias. `select_policies` accepts canonical IDs or aliases. `ControllerSelector`, command parser, and relay accept aliases and canonicalize before reset. Keep profile filtering authoritative: an alias outside the selected profile is still rejected.

- [x] **Step 3: Generate catalog from PX4 registry**

`Tools/policy_bank/gazebo.py` converts validated registry entries into the existing catalog schema with checkpoint paths, SHA256, observation spec, golden actions, and aliases. Write atomically. Only validated entries are emitted; pending entries never appear in `config/raw3_policies.json`.

- [x] **Step 4: Verify all 45 IDs and host instances**

Run catalog/autonomy/PX4 tests and instantiate `Raw3PolicyHost`. Expected: 45 dormant instances, canonical and alias commands work, and pending IDs are rejected. The seven pending policies are `server-318c5020`, `S11`, `S12` best/final and `P04_final`.

### Task 3: Export the eight validated missing SD packages

**Files:**
- Create: `Tools/policy_bank/export.py`
- Create: `policy_bank/bank_v1/<package_id>.tar` (slots 43–50, for example `S18_best.tar`)
- Modify: `src/modules/mc_uav_delta/policy/bank.hpp`
- Modify: `src/modules/mc_uav_delta/module.yaml`
- Create: `policy_bank/sd_manifest.json`

- [x] **Step 1: Write failing export tests**

Use a real raw3_h32 checkpoint. Assert tar SHA256, PX4 CRC32, slot order, exact parameter bytes, 500×2 example shapes, and native/tar replay error `<1e-5`. Assert existing slots are unchanged and pending checkpoints receive no slot.

- [x] **Step 2: Implement export using the existing raw3 converter**

Reuse `export.student_raptor_parameters`, `generate_raptor_example`, `write_deployment_policy_tar`, `verify_deployment_tar`, and `restore_student_policy`. Verify each checkpoint SHA256/config/observation spec and compare all encoder/GRU/head parameter bytes. Compute CRC32 exactly as in `pack.py`.

- [x] **Step 3: Preserve 42 existing tar files and assign 43–50**

Copy existing `bank_v1` content into `policy_bank/bank_v1` without modifying old tar bytes. Export the 8 validated nonbanked checkpoints in stable order to slots 43–50. Do not assign a slot to `server-318c5020`.

- [x] **Step 4: Update firmware index and SD manifest**

Append the eight `bank.hpp` entries and matching `module.yaml` labels. `sd_manifest.json` keeps `px4_raw3_h32_policy_bank_v1` and includes all 50 packages with `slot`, `id`, `filename`, `sd_path`, `checkpoint_sha256`, `sha256`, `crc32_px4`, `bytes`, source, and verification.

### Task 4: End-to-end validation, documentation, and commit

**Files:**
- Modify: `src/uav_policy_control/README.md`
- Modify: `docs/gz_sim_tutorial.md`
- Create: `Tools/policy_bank/README.md`

- [x] **Step 1: Run schema/unit/regression tests**

Run PX4 registry/export tests, `uav_policy_catalog`, `uav_policy_control`, `uav_autonomy`, `uav_px4`, `uav_experiments`, `uav_delta_control`, and `uav_gazebo` tests. Preserve unrelated baseline failures separately.

Verification result: 1094 tests passed and one was skipped. The standard colcon run additionally passed 1255 tests with the same single baseline deselection and one skip. `test_launch_starts_autonomy_and_bridge_with_the_same_disabled_override` remains a pre-existing failure: the baseline launch already contains seven `ParameterValue` calls while the old test expects three. It was deselected for the final affected-suite run and the unrelated launch/test code was not changed.

- [x] **Step 2: Run full build and real sync validation**

Run `colcon build --symlink-install`, `uav-policy validate`, and a second import. Expected: no duplicate IDs/files/slots and no changed artifacts. Validate 45 Gazebo instances and all 50 tar packages with SHA256/CRC32 and replay verification.

- [x] **Step 3: Document the exact workflow**

Document import commands, ID rules, final90 gate, alias behavior, tar slot rules, and Mac/PC2 sync flow. Include `server-318c5020` as pending rather than forcing it into the bank.

- [ ] **Step 4: Commit and push**

After `git status` and `git diff --check`, commit PX4 changes to `sunray-uav-delta-test` and `uav_ws` changes to `pc2-dev`, then push both. Confirm both working trees are clean. Do not start flight or upload SD.

- [ ] **Step 5: Report exact state**

Report registry 52, validated 45, pending 7, Gazebo 45, tar 50, commit hashes, test/build evidence, and remaining work: Final90 for `server-318c5020`, `S11`, `S12` and `P04_final`, Gazebo selection by the user, then SD upload/readback. Preserve the five historical banked packages without treating them as Final90-validated.
