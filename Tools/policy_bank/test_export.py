import hashlib
import json
from pathlib import Path

import pytest

import policy_bank.export as export_module
from policy_bank.export import (
    _existing_rows,
    _package_label,
    export_bank,
    render_firmware_index,
)
from policy_bank.registry import import_state
from policy_bank.test_registry import fixture_checkpoint, fixture_state


def snapshot(root):
    return {
        str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in root.rglob("*")
        if path.is_file()
    }


def test_export_verifies_real_checkpoint_and_is_idempotent(tmp_path, monkeypatch):
    px4_root = tmp_path / "PX4-Autopilot"
    state = fixture_state()
    state["runs"] = state["runs"][:2]
    state["runs"][1]["checkpoints"]["final"].pop("package")
    state["bank"] = {"rows": []}
    import_state(state, px4_root)

    result = export_bank(px4_root, state, tmp_path / "empty-bank")
    bank = px4_root / "policy_bank"

    assert result.total == 1
    assert result.preserved == 0
    assert result.exported == ["s02_best"]
    assert result.pending == ["s03_final"]
    assert result.slots == [1]
    manifest = json.loads((bank / "sd_manifest.json").read_text())
    package = manifest["policies"][0]
    assert package["slot"] == 1
    assert package["filename"] == "S02_best.tar"
    assert package["checkpoint_sha256"] == state["runs"][0]["checkpoints"]["best"]["sha256"]
    assert package["source"]["training_id"] == "S02"
    assert len(package["sha256"]) == 64
    assert len(package["crc32_px4"]) == 8
    assert package["bytes"] == (bank / "bank_v1/S02_best.tar").stat().st_size
    verification = package["verification"]
    assert verification["weights_exact"]
    assert verification["example_input_shape"] == [500, 2, 25]
    assert verification["example_output_shape"] == [500, 2, 4]
    assert verification["native_pytorch_vs_tar_example_max_abs"] < 1e-5
    assert verification["exported_tar_replay_max_abs"] < 1e-5

    import_state(state, px4_root)
    registry = json.loads((bank / "manifest.json").read_text())
    assert registry["policies"][0]["tar_status"] == "banked"
    assert registry["policies"][0]["tar_slot"] == 1
    manifest = json.loads((bank / "sd_manifest.json").read_text())
    manifest["qgc_policy_ids"] = ["s02_best"]
    (bank / "sd_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    first = snapshot(bank)

    second = export_bank(px4_root, state)
    import_state(state, px4_root)
    assert second.exported == []
    assert second.preserved == 1
    assert json.loads((bank / "sd_manifest.json").read_text())["qgc_policy_ids"] == ["s02_best"]
    assert snapshot(bank) == first

    monkeypatch.setattr(
        export_module.export,
        "verify_deployment_tar",
        lambda *args, **kwargs: float("nan"),
    )
    registry = json.loads((bank / "manifest.json").read_text())
    checkpoint = export_module._load_checkpoint(registry["policies"][0], px4_root)
    with pytest.raises(ValueError, match="tar replay exceeds tolerance"):
        export_module._verify_tar(checkpoint, bank / "bank_v1/S02_best.tar")
    assert snapshot(bank) == first


def test_failed_new_export_leaves_no_unregistered_tar_and_can_retry(tmp_path, monkeypatch):
    px4_root = tmp_path / "PX4-Autopilot"
    state = fixture_state()
    state["runs"] = state["runs"][:2]
    final = state["runs"][1]["checkpoints"]["final"]
    final.pop("package")
    final["evaluations"] = fixture_state()["runs"][0]["checkpoints"]["best"]["evaluations"]
    final["evaluations"][0]["sha256"] = final["sha256"]
    state["bank"] = {"rows": []}
    import_state(state, px4_root)
    original = export_module._verify_tar

    def fail_second_package(checkpoint, tar_path):
        if Path(tar_path).name == "S03_final.tar":
            raise RuntimeError("injected export failure")
        return original(checkpoint, tar_path)

    monkeypatch.setattr(export_module, "_verify_tar", fail_second_package)
    with pytest.raises(RuntimeError, match="injected export failure"):
        export_bank(px4_root, state)
    bank = px4_root / "policy_bank"
    assert not list((bank / "bank_v1").glob("*.tar"))
    assert not (bank / "sd_manifest.json").exists()

    monkeypatch.setattr(export_module, "_verify_tar", original)
    result = export_bank(px4_root, state)
    assert result.total == 2
    assert result.exported == ["s02_best", "s03_final"]
    assert result.slots == [1, 2]
    assert not list(bank.glob(".export-*"))


def test_long_run_id_fails_before_publish_and_short_id_allows_retry(tmp_path):
    px4_root = tmp_path / "PX4-Autopilot"
    firmware = px4_root / "src/modules/mc_uav_delta"
    (firmware / "policy").mkdir(parents=True)
    source = Path(__file__).resolve().parents[2] / "src/modules/mc_uav_delta"
    (firmware / "policy/bank.hpp").write_text((source / "policy/bank.hpp").read_text())
    (firmware / "module.yaml").write_text((source / "module.yaml").read_text())
    state = {
        "runs": [{
            "id": "server-verylongtrainingid",
            "host": "PC2",
            "status": "completed",
            "config": {"hidden_dim": 32},
            "checkpoints": {
                "best": fixture_state()["runs"][0]["checkpoints"]["best"],
                "final": {
                    **fixture_checkpoint("s02/final.pt"),
                    "evaluations": [],
                },
            },
        }],
        "bank": {"rows": []},
    }
    import_state(state, px4_root)
    with pytest.raises(ValueError, match="short aliases"):
        export_bank(px4_root, state, update_firmware=True)
    bank = px4_root / "policy_bank"
    assert not list((bank / "bank_v1").glob("*.tar"))
    assert not (bank / "sd_manifest.json").exists()

    manifest_path = bank / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    manifest["policies"][0]["short_id"] = "S20"
    manifest["policies"][0]["aliases"] = ["s20_best"]
    manifest_path.write_text(json.dumps(manifest))
    result = export_bank(px4_root, state, update_firmware=True)
    assert result.exported == ["server-verylongtrainingid_best"]
    assert (bank / "bank_v1/S20_best.tar").is_file()
    assert not list(bank.glob(".export-*"))


def existing_row(**overrides):
    row = {
        "slot": 1,
        "filename": "S02_best.tar",
        "checkpoint_sha256": "a" * 64,
        "tar_sha256": "b" * 64,
        "crc32_px4": "12345678",
        "bytes": 174080,
        "local_verified": True,
    }
    row.update(overrides)
    return row


def test_existing_bank_rejects_noncontinuous_slots():
    state = {"bank": {"rows": [existing_row(slot=2)]}}
    with pytest.raises(ValueError, match="continuous"):
        _existing_rows(state, None)


@pytest.mark.parametrize("filename", ["../escape.tar", "/tmp/escape.tar", "nested/escape.tar"])
def test_existing_bank_rejects_filename_escape(filename):
    state = {"bank": {"rows": [existing_row(filename=filename)]}}
    with pytest.raises(ValueError, match="invalid existing tar filename"):
        _existing_rows(state, None)


def test_package_label_uses_workbench_short_name_not_alias():
    entry = {
        "short_id": "S25",
        "aliases": ["s18_best"],
        "run_id": "server-dc8042d1",
        "role": "best",
    }
    assert _package_label(entry) == "S25_best"
    assert _package_label({
        "short_id": None,
        "aliases": ["c100_best"],
        "run_id": "P04",
        "role": "best",
    }) == "P04_best"


def test_registry_package_names_must_match_workbench_short_name():
    validator = export_module._validate_registry_package_names
    entry = {
        "id": "server-dc8042d1_best",
        "short_id": "S25",
        "run_id": "server-dc8042d1",
        "role": "best",
    }
    registry = {"policies": [entry]}
    validator(registry, [{
        "id": entry["id"],
        "package_id": "S25_best",
        "filename": "S25_best.tar",
    }])
    with pytest.raises(ValueError, match=r"server-dc8042d1_best.*S25_best.tar"):
        validator(registry, [{
            "id": entry["id"],
            "package_id": "S18_best",
            "filename": "S18_best.tar",
        }])


def test_firmware_index_generation_is_consistent(tmp_path):
    px4_root = Path(__file__).resolve().parents[2]
    bank_hpp = tmp_path / "bank.hpp"
    module_yaml = tmp_path / "module.yaml"
    bank_hpp.write_text((px4_root / "src/modules/mc_uav_delta/policy/bank.hpp").read_text())
    module_yaml.write_text((px4_root / "src/modules/mc_uav_delta/module.yaml").read_text())
    packages = [
        {
            "slot": slot,
            "filename": f"S{slot:02d}_best.tar",
            "package_id": f"S{slot:02d}_best",
            "crc32_px4": f"{slot:08x}",
        }
        for slot in range(1, 51)
    ]
    manifest = {"policies": packages}

    render_firmware_index(manifest, bank_hpp, module_yaml)
    first = (bank_hpp.read_text(), module_yaml.read_text())
    render_firmware_index(manifest, bank_hpp, module_yaml)

    assert (bank_hpp.read_text(), module_yaml.read_text()) == first
    assert '{"S50_best.tar", 0x00000032u}' in first[0]
    assert "static_assert(sizeof(entries) / sizeof(entries[0]) == 51);" in first[0]
    assert "Slots 1..50" in first[0]
    assert "                50: S50_best" in first[1]
    assert "            max: 50" in first[1]
    assert first[1].count("Original policy.tar") == 1


def test_firmware_index_qgc_selection_hides_unselected_entries(tmp_path):
    px4_root = Path(__file__).resolve().parents[2]
    bank_hpp = tmp_path / "bank.hpp"
    module_yaml = tmp_path / "module.yaml"
    bank_hpp.write_text((px4_root / "src/modules/mc_uav_delta/policy/bank.hpp").read_text())
    module_yaml.write_text((px4_root / "src/modules/mc_uav_delta/module.yaml").read_text())
    packages = [
        {
            "id": f"p{slot:02d}_best",
            "slot": slot,
            "filename": f"P{slot:02d}_best.tar",
            "package_id": f"P{slot:02d}_best",
            "crc32_px4": f"{slot:08x}",
        }
        for slot in range(1, 5)
    ]
    manifest = {
        "policies": packages,
        "qgc_policy_ids": ["p02_best", "p04_best"],
    }

    render_firmware_index(manifest, bank_hpp, module_yaml)
    first = (bank_hpp.read_text(), module_yaml.read_text())
    render_firmware_index(manifest, bank_hpp, module_yaml)

    assert (bank_hpp.read_text(), module_yaml.read_text()) == first
    section = first[1][first[1].index("        MC_UAVD_POLICY:"):]
    assert "                2: P02_best" in section
    assert "                4: P04_best" in section
    assert "Original policy.tar" not in section
    assert "                1: P01_best" not in section
    assert "                3: P03_best" not in section
    assert "            default: 2" in section
    assert "            max: 4" in section
    assert '{"P01_best.tar", 0x00000001u}' in first[0]
    assert '{"P03_best.tar", 0x00000003u}' in first[0]
