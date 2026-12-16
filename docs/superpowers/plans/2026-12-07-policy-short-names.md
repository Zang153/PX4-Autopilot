# Persistent Policy Short Names Implementation Plan

> 2026-12-09 后续修订：SD 部署包也已统一使用工作台唯一短名。S25/S26 不再使用 S18/S19 作为部署文件名；涉及旧部署命名的内容由 `2026-12-09-sd-workbench-short-names.md` 取代。


> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Give server-discovered policies persistent short names shared by the training dashboard and Gazebo without changing training identity or SD deployment artifacts.

**Architecture:** PX4 `policy_bank/short_names.json` is the only allocation table. The PX4 synchronizer validates and assigns IDs, Gazebo consumes role-suffixed aliases, and the dashboard reads the same table for display while retaining `run.id` for links and logs.

**Tech Stack:** Python 3.12, pytest/unittest, JSON, PyTorch checkpoint verification, ROS 2 Jazzy, JavaScript, Git/SSH.

---

## Task 1: Persistent allocation and validation

**Files:**
- Create: `Tools/policy_bank/short_names.py`
- Create: `Tools/policy_bank/test_short_names.py`
- Create: `policy_bank/short_names.json`

- [x] **Step 1: Write failing allocation tests**

```python
def server_run(run_id, sha="a" * 64):
    return {"id": run_id, "host": "server", "status": "completed",
            "config": {"hidden_dim": 32},
            "checkpoints": {"best": {"sha256": sha, "path": "best.pt"},
                            "final": {"sha256": "b" * 64, "path": "final.pt"}}}

def naming_state():
    numbered = [{"id": f"S{number:02d}", "status": "completed",
                 "config": {"hidden_dim": 32}, "checkpoints": {}}
                for number in range(2, 25)]
    return {"runs": [*numbered, server_run("server-dc8042d1"),
                     server_run("server-3d10b050", "c" * 64),
                     server_run("server-318c5020", "d" * 64)]}

def write_assignments(root, policies):
    path = root / "policy_bank"
    path.mkdir(parents=True, exist_ok=True)
    (path / "short_names.json").write_text(json.dumps({
        "schema": "uav_delta_short_policy_names_v1", "policies": policies}))

def test_next_short_id_uses_dashboard_and_allocations(tmp_path):
    write_assignments(tmp_path, [{"run_id": "server-dc8042d1", "short_id": "S25"}])
    assigned = allocate_short_names(naming_state(), tmp_path)
    assert assigned["server-dc8042d1"]["short_id"] == "S25"
    assert assigned["server-3d10b050"]["short_id"] == "S26"
    assert assigned["server-318c5020"]["short_id"] == "S27"
    assert next_short_id(naming_state(), tmp_path) == "S28"
```

Cover S02–S24 occupancy, best/final SHA binding, duplicate run/short IDs, conflict with a workbench S25, atomic idempotence, concurrent assignment locking, and pending S27 remaining excluded unless `gazebo_review=true`.

- [x] **Step 2: Run tests and confirm failure**

Run: `PYTHONPATH=Tools ~/miniconda3/envs/uav-delta-exp/bin/python -m pytest Tools/policy_bank/test_short_names.py -q`
Expected: module `policy_bank.short_names` does not exist.

- [x] **Step 3: Implement allocation**

Implement `load_assignments`, `allocate_short_names`, `next_short_id`, and `aliases_for_run`. Use `uav_delta_short_policy_names_v1`. Allocate only to completed `server-[0-9a-f]{8}` IDs, derive the next number from max(workbench S numbers, allocated S numbers)+1, persist run ID/short ID/best/final SHA, and reject silent reassignment. Write the table atomically before the registry manifest.

- [x] **Step 4: Run allocation tests**

Run the same command; expect all allocation and collision tests to pass.

## Task 2: Registry and Gazebo migration

**Files:**
- Modify: `Tools/policy_bank/registry.py`
- Modify: `Tools/policy_bank/test_registry.py`
- Modify: `src/uav_autonomy/test/test_commands.py`
- Modify: `src/uav_px4/test/test_control_bridge_node_contract.py`
- Modify: `src/uav_delta_control/test/test_video_session_contract.py`
- Modify: `config/raw3_policies.json`
- Modify: `models/student_policies/`

- [x] **Step 1: Add failing identity tests**

Assert that `server-dc8042d1_best` has alias `s25_best`, `server-3d10b050_best` has `s26_best`, and `server-318c5020_best` has alias `s27_best` with `gazebo_status=manual_test` only when `gazebo_review=true`. Assert that `controller s25_best` canonicalizes to `server-dc8042d1_best`, `controller s26_best` to `server-3d10b050_best`, and S27 best/final canonicalize to `server-318c5020_best/final`. S18/S19 are rejected.

- [x] **Step 2: Run tests and confirm old aliases fail**

Run targeted registry/autonomy/PX4/video tests; expect the current S18/S19 aliases to fail the new assertions.

- [x] **Step 3: Integrate the allocation table**

Replace the S18/S19 static aliases with `s25/s26/s27` from `short_names.json`. Preserve legacy P04/C100 and S08/S0 aliases. Display `S25 Best 25D` and `S26 Best 25D` instead of repeating the role in the alias itself.

- [x] **Step 4: Migrate generated links and catalog**

Run `policy_bank.sync` on the current state. Remove only the four obsolete `s18_*`/`s19_*` links after their canonical targets are SHA-verified. Create `s25_*`/`s26_*` relative links. With `gazebo_review=true`, create S27 manual_test entries and links while preserving Final90 pending and tar blocked. Do not alter `policy_bank/bank_v1` or `policy_bank/sd_manifest.json`.

- [x] **Step 5: Verify registry and Gazebo behavior**

Assert registry 52, validated 45, pending 7, Gazebo 47 and tar 50. Instantiate one host without spinning: all 47 runtimes dormant, inference count zero, S25/S26/S27 selection canonical, S18/S19 and unapproved pending policies rejected.

## Task 3: Dashboard short-name display

**Files:**
- Modify: `/Users/yunxiaozang/codex_all/uav_delta_dashboard/app.py`
- Modify: `/Users/yunxiaozang/codex_all/uav_delta_dashboard/web/app.js`
- Create: `/Users/yunxiaozang/codex_all/uav_delta_dashboard/test_short_names.py`

- [x] **Step 1: Write failing dashboard tests**

```python
def test_discovered_run_displays_short_id_without_changing_run_id(tmp_path):
    path = tmp_path / "short_names.json"
    path.write_text(json.dumps({"schema": "uav_delta_short_policy_names_v1",
        "policies": [{"run_id": "server-dc8042d1", "short_id": "S25",
                      "checkpoints": {"best": "a" * 64, "final": "b" * 64}}]}))
    row = {"id": "server-dc8042d1", "name": "post_gpu.a1",
           "checkpoints": {"best": {"sha256": "a" * 64},
                           "final": {"sha256": "b" * 64}}}
    decorate_short_names([row], path)
    assert row["id"] == "server-dc8042d1"
    assert row["short_id"] == "S25"
    assert row["name"] == "post_gpu.a1"
```

Add a JavaScript contract check that `runName` renders `short_id` in `.runid` and retains `data-id=run.id` plus the full discovery ID in the visible name.

- [x] **Step 2: Run tests and confirm missing short_id**

Run: `python3 -B -m unittest test_short_names -v`
Expected: missing `short_id` or missing short-name loader.

- [x] **Step 3: Implement backend and renderer mapping**

Load `~/PX4-Autopilot/policy_bank/short_names.json` with an optional `UAV_DELTA_SHORT_NAMES` override for tests. Validate schema and best/final SHA against the current run before assigning `short_id`. Missing files preserve existing display; invalid mappings do not attach a short name. Change only `runName` rendering, not `data-id`, detail lookup, filters, flight links, or SD displays.

- [x] **Step 4: Verify API and browser display**

Run dashboard unit tests and `python3 -B -m unittest discover`. Restart the existing dashboard service with `python3 service.py restart`, then query `/api/state` and assert S25/S26/S27 plus unchanged canonical IDs. Open the existing dashboard in the browser and confirm the screenshot location shows S25/S26/S27 and the original discovery IDs.

## Task 4: End-to-end verification and publication

**Files:**
- Modify: `Tools/policy_bank/README.md`
- Modify: `docs/gz_sim_tutorial.md`
- Modify: `/Users/yunxiaozang/codex_all/uav_delta_dashboard/README.md`

- [x] **Step 1: Document the naming contract**

Document S25/S26/S27, next=S28, stable run IDs and SHA binding, pending behavior, the next-free allocation rule, and the fact that tar/SD slots are not short-name assignments.

- [x] **Step 2: Run all affected tests and static checks**

Run policy_bank tests, dashboard tests, Ruff, `colcon build --symlink-install`, and affected ROS tests with the existing baseline deselection. Verify idempotent sync and unchanged tar SHA256 for all 50 packages.

- [x] **Step 3: Commit and push**

Commit PX4 to `sunray-uav-delta-test` and `uav_ws` to `pc2-dev`, then push. Fast-forward Mac PX4 and verify all 105 policy-bank files (52 checkpoints, 50 tar, registry/SD manifests, short-name table) match PC2. The dashboard directory is not a Git repository; report its changed local files explicitly.

- [x] **Step 4: Final process and acceptance check**

Confirm no policy/Gazebo/test process remains. Do not start Gazebo or upload SD. Report the exact short-name mapping, test evidence, commit hashes, and any remaining Final90 pending items.
