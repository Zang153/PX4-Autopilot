import hashlib
import json
import os
from pathlib import Path

from uav_policy_catalog.catalog import (
    PolicyEntry,
    load_catalog,
    select_policies,
    write_catalog,
)

from policy_bank.gazebo import generate_catalog
from policy_bank.registry import import_state
from policy_bank.test_registry import fixture_state


def test_generate_catalog_links_only_validated_registry_entries(tmp_path):
    px4_root = tmp_path / "PX4-Autopilot"
    workspace = tmp_path / "uav_ws"
    import_state(fixture_state(), px4_root)
    manifest_path = px4_root / "policy_bank/manifest.json"
    manifest = json.loads(manifest_path.read_text())
    manifest["policies"][0]["aliases"] = ["legacy_s02_best"]
    manifest_path.write_text(json.dumps(manifest))
    value = manifest["policies"][0]
    legacy = workspace / "models/student_policies/legacy/best.pt"
    legacy.parent.mkdir(parents=True)
    legacy.write_bytes((px4_root / value["checkpoint"]).read_bytes())
    previous_path = workspace / "previous.json"
    write_catalog(previous_path, [PolicyEntry(
        id="legacy_s02_best",
        display_name="Legacy S02 Best",
        backend=value["backend"],
        checkpoint="models/student_policies/legacy/best.pt",
        sha256=value["sha256"],
        airframe=value["airframe"],
        enabled=True,
        profiles=("all",),
        source={},
        verification=value["verification"],
    )])

    generated = generate_catalog(manifest_path, workspace, previous_path)
    catalog_path = workspace / "config/raw3_policies.json"
    first = hashlib.sha256(catalog_path.read_bytes()).hexdigest()
    second = generate_catalog(manifest_path, workspace)

    assert [entry.id for entry in generated] == ["s02_best"]
    assert [entry.id for entry in second] == ["s02_best"]
    assert hashlib.sha256(catalog_path.read_bytes()).hexdigest() == first
    checkpoint = workspace / generated[0].checkpoint
    assert checkpoint.resolve() == px4_root / "policy_bank/checkpoints/s02/best.pt"
    assert not os.path.isabs(os.readlink(checkpoint))
    assert legacy.is_symlink()
    assert legacy.resolve() == px4_root / "policy_bank/checkpoints/s02/best.pt"
    alias_link = workspace / "models/student_policies/legacy_s02_best/best.pt"
    assert alias_link.is_symlink()
    assert alias_link.resolve() == px4_root / "policy_bank/checkpoints/s02/best.pt"
    loaded = load_catalog(catalog_path)
    assert select_policies(loaded, "legacy_s02_best") == loaded
    assert select_policies(loaded, "s03_final") == ()
