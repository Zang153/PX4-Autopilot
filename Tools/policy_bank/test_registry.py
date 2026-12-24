import hashlib
import json
from pathlib import Path

import pytest

from policy_bank.gazebo import generate_catalog
from policy_bank.registry import import_state


def fixture_checkpoint(relative="s02/best.pt"):
    source = Path("/home/sysu/PX4-Autopilot/policy_bank/checkpoints") / relative
    sha256 = hashlib.sha256(source.read_bytes()).hexdigest()
    return {
        "path": str(source),
        "sha256": sha256,
        "epoch": 499,
        "evaluations": [{"sha256": sha256, "eval_root": "fixture_final90"}],
    }


def fixture_state():
    state = {
        "runs": [
            {
                "id": "S02",
                "status": "completed",
                "config": {"hidden_dim": 32},
                "checkpoints": {
                    "best": fixture_checkpoint(),
                },
            },
            {
                "id": "S03",
                "status": "completed",
                "config": {"hidden_dim": 32},
                "checkpoints": {
                    "final": fixture_checkpoint("s03/final.pt"),
                },
            },
            {
                "id": "S64",
                "status": "completed",
                "config": {"hidden_dim": 64},
                "checkpoints": {"best": fixture_checkpoint()},
            },
        ]
    }
    for run in state["runs"]:
        run.setdefault("host", "PC2")
    state["runs"][1]["checkpoints"]["final"]["evaluations"] = []
    state["runs"][1]["checkpoints"]["final"]["package"] = {
        "slot": 14,
        "package_id": "S03_final",
    }
    return state


def snapshot_files(root):
    return {
        str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in root.rglob("*")
        if path.is_file() and not path.name.endswith(".tmp")
    }


def test_import_is_scoped_and_idempotent(tmp_path):
    result = import_state(fixture_state(), tmp_path, local_host="PC2")
    assert result.total == 2
    assert result.validated == 1
    assert result.pending == 1
    assert result.out_of_scope == 1
    assert result.gazebo_ids == ["s02_best"]
    assert result.tar_slots == [14]
    manifest = json.loads((tmp_path / "policy_bank/manifest.json").read_text())
    validated = next(policy for policy in manifest["policies"] if policy["id"] == "s02_best")
    assert validated["final90_evidence"][0]["sha256"] == validated["sha256"]
    pending = next(policy for policy in manifest["policies"] if policy["id"] == "s03_final")
    assert pending["tar_status"] == "banked"
    assert pending["tar_slot"] == 14
    assert pending["gazebo_status"] == "pending"
    first = snapshot_files(tmp_path)
    second = import_state(fixture_state(), tmp_path, local_host="PC2")
    assert second.total == 2
    assert snapshot_files(tmp_path) == first


def test_remote_sources_are_not_read_from_the_local_filesystem(tmp_path):
    state = fixture_state()
    for run in state["runs"]:
        run["host"] = "server"
    copies = []

    def copy_source(host, source, destination):
        copies.append((host, source))
        destination.write_bytes(Path(source).read_bytes())

    import_state(state, tmp_path, source_resolver=copy_source)
    first = snapshot_files(tmp_path)
    import_state(state, tmp_path, source_resolver=copy_source)

    assert len(copies) == 2
    assert {host for host, _ in copies} == {"server"}
    assert snapshot_files(tmp_path) == first


def test_final90_record_must_match_checkpoint_sha256(tmp_path):
    state = fixture_state()
    state["runs"][0]["checkpoints"]["best"]["evaluations"] = [{"sha256": "0" * 64}]
    with pytest.raises(ValueError, match="final90 checkpoint sha256 mismatch"):
        import_state(state, tmp_path)
    assert not (tmp_path / "policy_bank/manifest.json").exists()


def test_alias_and_canonical_names_are_unique_before_manifest_publish(tmp_path):
    state = {
        "runs": [
            {
                "id": "C100",
                "host": "PC2",
                "status": "completed",
                "config": {"hidden_dim": 64},
                "checkpoints": {"best": fixture_checkpoint()},
            },
            {
                "id": "P04",
                "host": "PC2",
                "status": "completed",
                "config": {"hidden_dim": 32},
                "checkpoints": {"best": fixture_checkpoint("s03/final.pt")},
            },
        ]
    }
    with pytest.raises(ValueError, match="duplicate policy alias: c100_best"):
        import_state(state, tmp_path)
    assert not (tmp_path / "policy_bank/manifest.json").exists()


def test_short_names_are_assigned_without_promoting_pending(tmp_path):
    state = {
        "runs": [
            {
                "id": "server-dc8042d1",
                "host": "PC2",
                "status": "completed",
                "config": {"hidden_dim": 32},
                "checkpoints": {
                    "best": fixture_checkpoint(),
                    "final": fixture_checkpoint("s02/final.pt"),
                },
            },
            {
                "id": "server-3d10b050",
                "host": "PC2",
                "status": "completed",
                "config": {"hidden_dim": 32},
                "checkpoints": {
                    "best": fixture_checkpoint("s03/best.pt"),
                    "final": fixture_checkpoint("s03/final.pt"),
                },
            },
            {
                "id": "server-318c5020",
                "host": "PC2",
                "status": "completed",
                "config": {"hidden_dim": 32},
                "checkpoints": {
                    "best": fixture_checkpoint("p04/best.pt"),
                    "final": fixture_checkpoint("p04/final.pt"),
                },
            },
        ]
    }
    for checkpoint in state["runs"][2]["checkpoints"].values():
        checkpoint["evaluations"] = []
    assignments = []
    for run, short_id in zip(state["runs"], ("S25", "S26", "S27"), strict=True):
        assignments.append({
            "run_id": run["id"],
            "short_id": short_id,
            "checkpoints": {
                role: run["checkpoints"][role]["sha256"]
                for role in ("best", "final")
            },
        })
    path = tmp_path / "policy_bank"
    path.mkdir()
    (path / "short_names.json").write_text(json.dumps({
        "schema": "uav_delta_short_policy_names_v1",
        "policies": assignments,
    }))

    result = import_state(state, tmp_path)
    manifest = json.loads((path / "manifest.json").read_text())

    assert (result.total, result.validated, result.pending) == (6, 4, 2)
    assert manifest["policies"][0]["aliases"] == ["s25_best"]
    assert manifest["policies"][0]["display_name"] == "S25 Best 25D"
    second = next(policy for policy in manifest["policies"] if policy["id"] == "server-3d10b050_best")
    assert second["aliases"] == ["s26_best"]
    pending = manifest["policies"][4]
    assert pending["aliases"] == ["s27_best"]
    assert pending["short_id"] == "S27"
    assert pending["gazebo_status"] == "pending"
    assert manifest["policies"][5]["aliases"] == ["s27_final"]
    assert result.gazebo_ids == [
        "server-dc8042d1_best",
        "server-dc8042d1_final",
        "server-3d10b050_best",
        "server-3d10b050_final",
    ]


def test_manual_gazebo_review_keeps_final90_pending_and_blocks_tar(tmp_path):
    state = {
        "runs": [{
            "id": "server-318c5020",
            "host": "PC2",
            "status": "completed",
            "config": {"hidden_dim": 32},
            "checkpoints": {
                "best": fixture_checkpoint("server-318c5020/best.pt"),
                "final": fixture_checkpoint("server-318c5020/final.pt"),
            },
        }]
    }
    for checkpoint in state["runs"][0]["checkpoints"].values():
        checkpoint["evaluations"] = []
    run = state["runs"][0]
    path = tmp_path / "policy_bank"
    path.mkdir()
    (path / "short_names.json").write_text(json.dumps({
        "schema": "uav_delta_short_policy_names_v1",
        "policies": [{
            "run_id": run["id"],
            "short_id": "S27",
            "gazebo_review": True,
            "checkpoints": {
                role: run["checkpoints"][role]["sha256"]
                for role in ("best", "final")
            },
        }],
    }))

    result = import_state(state, tmp_path)
    manifest = json.loads((path / "manifest.json").read_text())

    assert (result.total, result.validated, result.pending) == (2, 0, 2)
    assert result.gazebo_ids == ["server-318c5020_best", "server-318c5020_final"]
    for policy in manifest["policies"]:
        assert policy["final90_status"] == "pending"
        assert policy["gazebo_status"] == "manual_test"
        assert policy["tar_status"] == "blocked"
        assert policy["flight_eligible"] is False

    workspace = tmp_path / "uav_ws"
    entries = generate_catalog(path / "manifest.json", workspace)
    assert len(entries) == 2
    assert "Final90 pending" in entries[0].display_name
    for entry in entries:
        alias = entry.aliases[0]
        link = workspace / "models/student_policies" / alias / f"{entry.id.rsplit('_', 1)[-1]}.pt"
        assert link.is_symlink()
        assert link.resolve() == tmp_path / "policy_bank/checkpoints/server-318c5020" / f"{entry.id.rsplit('_', 1)[-1]}.pt"


def test_matching_local_mirrors_do_not_require_ssh(tmp_path):
    state = fixture_state()
    for run in state["runs"]:
        run["host"] = "PC"
    mirrors = []
    for run in state["runs"][:2]:
        for role, checkpoint in run["checkpoints"].items():
            relative = Path("models/student_policies") / run["id"].lower() / f"{role}.pt"
            destination = tmp_path / relative
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(Path(checkpoint["path"]).read_bytes())
            mirrors.append({
                "sha256": checkpoint["sha256"],
                "checkpoint": str(relative),
            })
    catalog = tmp_path / "config/raw3_policies.json"
    catalog.parent.mkdir()
    catalog.write_text(json.dumps({"policies": mirrors}))

    def unexpected_copy(*args):
        raise AssertionError("SSH should not be used for a matching local mirror")

    result = import_state(
        state,
        tmp_path,
        source_resolver=unexpected_copy,
        mirror_catalog=catalog,
    )
    assert result.total == 2
    assert result.pending == 1

def test_non_raw3_h32_runs_get_short_names_but_are_out_of_scope(tmp_path):
    state = {
        "runs": [
            {
                "id": "server-00000001",
                "host": "PC2",
                "status": "completed",
                "config": {"hidden_dim": 32, "delta_observation_profile": "q_dq_raw"},
                "checkpoints": {
                    "best": fixture_checkpoint("s02/best.pt"),
                    "final": fixture_checkpoint("s02/final.pt"),
                },
            },
            {
                "id": "server-00000002",
                "host": "PC2",
                "status": "completed",
                "config": {"hidden_dim": 32, "delta_observation_profile": "none"},
                "checkpoints": {
                    "best": fixture_checkpoint("s03/best.pt"),
                    "final": fixture_checkpoint("s03/final.pt"),
                },
            },
            {
                "id": "server-00000003",
                "host": "PC2",
                "status": "completed",
                "config": {"hidden_dim": 32, "delta_observation_profile": "q_raw"},
                "student": {"architecture": "MLP", "joint_dim": 3},
                "checkpoints": {
                    "best": fixture_checkpoint("p04/best.pt"),
                    "final": fixture_checkpoint("p04/final.pt"),
                },
            },
            {
                "id": "server-00000004",
                "host": "PC2",
                "status": "completed",
                "config": {"hidden_dim": 32, "delta_observation_profile": "q_raw"},
                "student": {"architecture": "GRU", "joint_dim": 0},
                "checkpoints": {
                    "best": fixture_checkpoint("server-318c5020/best.pt"),
                    "final": fixture_checkpoint("server-318c5020/final.pt"),
                },
            },
            {
                "id": "server-00000005",
                "host": "PC2",
                "status": "completed",
                "config": {"hidden_dim": 32, "delta_observation_profile": "q_raw"},
                "student": {"architecture": "GRU", "joint_dim": 3},
                "checkpoints": {
                    "best": fixture_checkpoint("s02/best.pt"),
                    "final": fixture_checkpoint("s02/final.pt"),
                },
            },
        ]
    }
    result = import_state(state, tmp_path, local_host="PC2")
    assert result.total == 2
    assert result.out_of_scope == 8
    manifest = json.loads((tmp_path / "policy_bank/manifest.json").read_text())
    assert [p["run_id"] for p in manifest["policies"]] == ["server-00000005", "server-00000005"]
    short_names = json.loads((tmp_path / "policy_bank/short_names.json").read_text())["policies"]
    assert [r["run_id"] for r in short_names] == [
        "server-00000001",
        "server-00000002",
        "server-00000003",
        "server-00000004",
        "server-00000005",
    ]
    assert [r["short_id"] for r in short_names] == ["S01", "S02", "S03", "S04", "S05"]
