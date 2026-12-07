import hashlib
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest

from policy_bank.short_names import (
    aliases_for_run,
    allocate_short_names,
    next_short_id,
)


def server_run(run_id, sha="a" * 64, final_sha="b" * 64, hidden_dim=32):
    return {
        "id": run_id,
        "host": "server",
        "status": "completed",
        "config": {"hidden_dim": hidden_dim},
        "checkpoints": {
            "best": {"sha256": sha, "path": "best.pt"},
            "final": {"sha256": final_sha, "path": "final.pt"},
        },
    }


def naming_state():
    numbered = [
        {
            "id": f"S{number:02d}",
            "host": "server",
            "status": "completed",
            "config": {"hidden_dim": 32},
            "checkpoints": {},
        }
        for number in range(2, 25)
    ]
    return {
        "runs": [
            *numbered,
            server_run("server-dc8042d1"),
            server_run("server-3d10b050", "c" * 64, "d" * 64),
            server_run("server-318c5020", "e" * 64, "f" * 64),
        ]
    }


def assignment(run_id, short_id, sha="a" * 64, final_sha="b" * 64):
    return {
        "run_id": run_id,
        "short_id": short_id,
        "checkpoints": {"best": sha, "final": final_sha},
    }


def write_assignments(root, policies):
    path = root / "policy_bank"
    path.mkdir(parents=True, exist_ok=True)
    (path / "short_names.json").write_text(json.dumps({
        "schema": "uav_delta_short_policy_names_v1",
        "policies": policies,
    }))


def snapshot(root):
    path = root / "policy_bank/short_names.json"
    return hashlib.sha256(path.read_bytes()).hexdigest()


def test_allocation_is_persistent_and_next_is_s28(tmp_path):
    write_assignments(tmp_path, [assignment("server-dc8042d1", "S25")])
    state = naming_state()
    assigned = allocate_short_names(state, tmp_path)

    assert assigned["server-dc8042d1"]["short_id"] == "S25"
    assert assigned["server-3d10b050"]["short_id"] == "S26"
    assert assigned["server-318c5020"]["short_id"] == "S27"
    assert aliases_for_run("server-dc8042d1", tmp_path, "best") == ["s25_best"]
    assert aliases_for_run("server-3d10b050", tmp_path, "final") == ["s26_final"]
    assert aliases_for_run("server-318c5020", tmp_path, "best") == ["s27_best"]
    assert next_short_id(state, tmp_path) == "S28"
    first = snapshot(tmp_path)
    assert allocate_short_names(state, tmp_path) == assigned
    assert snapshot(tmp_path) == first


def test_changed_checkpoint_sha_is_rejected(tmp_path):
    write_assignments(tmp_path, [assignment("server-dc8042d1", "S25", "0" * 64)])
    with pytest.raises(ValueError, match="checkpoint sha256 mismatch"):
        allocate_short_names(naming_state(), tmp_path)


def test_workbench_short_id_collision_is_rejected(tmp_path):
    state = naming_state()
    state["runs"].append(server_run("S25", "1" * 64, "2" * 64, hidden_dim=64))
    write_assignments(tmp_path, [assignment("server-dc8042d1", "S25")])
    with pytest.raises(ValueError, match="short name already used by workbench: S25"):
        allocate_short_names(state, tmp_path)


def test_duplicate_short_id_is_rejected(tmp_path):
    write_assignments(tmp_path, [
        assignment("server-dc8042d1", "S25"),
        assignment("server-3d10b050", "S25", "c" * 64, "d" * 64),
    ])
    with pytest.raises(ValueError, match="duplicate short id: S25"):
        allocate_short_names(naming_state(), tmp_path)


def test_numbering_extends_beyond_two_digits(tmp_path):
    state = {
        "runs": [
            server_run("S99", "1" * 64, "2" * 64),
            server_run("server-dc8042d1"),
        ]
    }
    assigned = allocate_short_names(state, tmp_path)
    assert assigned["server-dc8042d1"]["short_id"] == "S100"
    assert aliases_for_run("server-dc8042d1", tmp_path, "best") == ["s100_best"]
    assert next_short_id(state, tmp_path) == "S101"


def test_missing_file_preserves_existing_display(tmp_path):
    assert next_short_id(naming_state(), tmp_path) == "S25"
    assert aliases_for_run("server-dc8042d1", tmp_path, "best") == []


def test_concurrent_allocations_never_reuse_short_ids(tmp_path):
    states = []
    numbered = naming_state()["runs"][:23]
    for index in range(1, 9):
        run = server_run(f"server-{index:08x}", f"{index:064x}", f"{index + 1:064x}")
        states.append({"runs": [*numbered, run]})
    with ThreadPoolExecutor(max_workers=len(states)) as executor:
        list(executor.map(lambda state: allocate_short_names(state, tmp_path), states))
    payload = json.loads((tmp_path / "policy_bank/short_names.json").read_text())
    short_ids = [record["short_id"] for record in payload["policies"]]
    assert len(short_ids) == len(states)
    assert len(set(short_ids)) == len(states)
    assert set(short_ids) == {f"S{number:02d}" for number in range(25, 33)}
