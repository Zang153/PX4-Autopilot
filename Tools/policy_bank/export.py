from __future__ import annotations

import argparse
import binascii
import hashlib
import json
import os
import re
import shutil
import tarfile
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import torch
from uav_foundation_mjlab.raptor import export
from uav_foundation_mjlab.validation.student_eval_common import restore_student_policy

from .registry import ROTOR, SCHEMA

CONTRACT = "uav_delta_current_state_raw3_v1"
SD_SCHEMA = "px4_raw3_h32_policy_bank_v1"
CRC32_CONVENTION = "PX4 crc32part with raw initial register zero and no final complement"
PARAMETER_MEMBERS = {
    "encoder.0.weight": "0/weights",
    "encoder.0.bias": "0/biases",
    "gru.weight_ih": "1/weights_input",
    "gru.bias_ih": "1/biases_input",
    "gru.weight_hh": "1/weights_hidden",
    "gru.bias_hh": "1/biases_hidden",
    "head.weight": "2/weights",
    "head.bias": "2/biases",
}
torch.set_num_threads(1)


@dataclass(frozen=True)
class ExportResult:
    total: int
    preserved: int
    exported: list[str]
    pending: list[str]
    slots: list[int]


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _crc32(data):
    return f"{(binascii.crc32(data, 0xffffffff) ^ 0xffffffff) & 0xffffffff:08x}"


def _atomic_json(path, value):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, ensure_ascii=False) + "\n")
    os.replace(temporary, path)


def _checkpoint(path, expected_sha256):
    if _sha256(path) != expected_sha256:
        raise ValueError(f"checkpoint sha256 mismatch: {path}")
    checkpoint = torch.load(path, map_location="cpu", weights_only=True)
    dimensions = [checkpoint.get(key) for key in ("obs_dim", "act_dim", "hidden_dim", "rotor_convention")]
    if dimensions != [25, 4, 32, ROTOR]:
        raise ValueError(f"unsupported raw3_h32 checkpoint contract: {path}")
    observation = checkpoint["observation_spec"]
    actual = [observation.get(key) for key in ("profile", "delta_dim", "student_contract", "fields", "units", "normalization")]
    expected = ["q_raw", 3, CONTRACT, ["q_actual"], ["rad"], "none"]
    if actual != expected:
        raise ValueError(f"unsupported observation contract: {path}")
    return checkpoint


def _verify_tar(checkpoint, tar_path):
    replay_error = float(export.verify_deployment_tar(tar_path, tanh_head=True))
    with tarfile.open(tar_path) as archive:
        inputs = export._read_tar_tensor(archive, "example/input")
        expected_actions = export._read_tar_tensor(archive, "example/output")
        if inputs.shape != (500, 2, 25) or expected_actions.shape != (500, 2, 4):
            raise ValueError(f"unexpected example shapes in {tar_path}")
        metadata = archive.extractfile("actor/meta").read().decode()
        if ROTOR not in metadata or CONTRACT not in metadata or "observation_dim: 25" not in metadata:
            raise ValueError(f"invalid actor metadata in {tar_path}")
        if "TANH" not in archive.extractfile("actor/layers/2/meta").read().decode():
            raise ValueError(f"missing tanh head in {tar_path}")
        initial_hidden = export._read_tar_tensor(archive, "actor/layers/1/initial_hidden_state/parameters")
        if np.count_nonzero(initial_hidden) != 0:
            raise ValueError(f"nonzero initial hidden state in {tar_path}")
        weights = []
        for source_key, member in PARAMETER_MEMBERS.items():
            raw = archive.extractfile(f"actor/layers/{member}/parameters/data").read()
            expected = checkpoint["policy_state"][source_key].detach().cpu().numpy().astype("<f4").tobytes()
            if raw != expected:
                raise ValueError(f"parameter bytes differ for {source_key} in {tar_path}")
            weights.append(raw)
    native = restore_student_policy(checkpoint, device=torch.device("cpu")).eval()
    with torch.inference_mode():
        hidden = native.init_hidden(2, torch.device("cpu"))
        sequence = []
        for observation in torch.from_numpy(inputs):
            actions, hidden = native.forward_step(observation, hidden)
            sequence.append(actions.numpy().copy())
    native_error = float(np.max(np.abs(np.stack(sequence) - expected_actions)))
    if (
        not np.isfinite(native_error)
        or not np.isfinite(replay_error)
        or native_error >= 1e-5
        or replay_error >= 1e-5
    ):
        raise ValueError(f"tar replay exceeds tolerance in {tar_path}: native={native_error}, export={replay_error}")
    checkpoint_name = next(
        line.partition(": ")[2]
        for line in metadata.splitlines()
        if line.startswith("checkpoint_name: ")
    )
    return {
        "weights_exact": True,
        "actor_sha256": hashlib.sha256(b"".join(weights)).hexdigest(),
        "example_input_shape": [500, 2, 25],
        "example_output_shape": [500, 2, 4],
        "example_steps": 500,
        "parallel_episodes": 2,
        "native_pytorch_vs_tar_example_max_abs": native_error,
        "exported_tar_replay_max_abs": replay_error,
        "tolerance": 1e-5,
        "checkpoint_name": checkpoint_name,
    }


def _load_checkpoint(entry, px4_root):
    return _checkpoint(px4_root / entry["checkpoint"], entry["sha256"])


def _package_label(entry):
    stem = entry.get("short_id") or entry["run_id"]
    return f"{stem.upper()}_{entry['role']}"


def _validate_registry_package_names(registry, packages):
    entries = {entry["id"]: entry for entry in registry["policies"]}
    for package in packages:
        expected = _package_label(entries[package["id"]])
        if package["package_id"] != expected or package["filename"] != f"{expected}.tar":
            raise ValueError(
                f"SD package name mismatch for {package['id']}: expected {expected}.tar"
            )


def _package(entry, px4_root, tar_path, slot, create):
    checkpoint = _load_checkpoint(entry, px4_root)
    package_id = _package_label(entry) if create else tar_path.stem
    if create:
        if tar_path.exists():
            raise ValueError(f"unregistered tar already exists: {tar_path}")
        params = export.student_raptor_parameters(checkpoint)
        example_input, example_output = export.generate_raptor_example(params, tanh_head=True, seed=0)
        temporary = tar_path.with_suffix(".tar.tmp")
        try:
            export.write_deployment_policy_tar(
                params=params,
                name=package_id,
                tanh_head=True,
                example_input=example_input,
                example_output=example_output,
                output_path=temporary,
                student_obs_contract=CONTRACT,
            )
            _verify_tar(checkpoint, temporary)
            os.replace(temporary, tar_path)
        finally:
            temporary.unlink(missing_ok=True)
    verification = _verify_tar(checkpoint, tar_path)
    data = tar_path.read_bytes()
    return {
        "slot": slot,
        "id": entry["id"],
        "package_id": package_id,
        "filename": tar_path.name,
        "sd_path": f"/fs/microsd/uav_delta/bank_v1/{tar_path.name}",
        "checkpoint": entry["checkpoint"],
        "checkpoint_sha256": entry["sha256"],
        "sha256": hashlib.sha256(data).hexdigest(),
        "tar_sha256": hashlib.sha256(data).hexdigest(),
        "crc32_px4": _crc32(data),
        "bytes": len(data),
        "source": dict(entry["source"]),
        "epoch": checkpoint.get("epoch"),
        "verification": verification,
    }


def _existing_rows(state, previous):
    rows = list(state.get("bank", {}).get("rows", []))
    if previous is not None:
        if previous.get("schema") != SD_SCHEMA:
            raise ValueError("unsupported existing SD manifest schema")
        rows.extend(previous.get("policies", []))
    by_hash = {}
    for row in rows:
        sha256 = row["checkpoint_sha256"]
        filename = row["filename"]
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*\.tar", filename):
            raise ValueError(f"invalid existing tar filename: {filename}")
        if type(row["slot"]) is not int or row["slot"] < 1:
            raise ValueError(f"invalid existing SD slot: {row['slot']}")
        normalized = {
            "slot": row["slot"],
            "filename": filename,
            "checkpoint_sha256": sha256,
            "tar_sha256": row.get("tar_sha256") or row["sha256"],
            "crc32_px4": row["crc32_px4"],
            "bytes": int(row["bytes"]),
        }
        if not row.get("local_verified") and not row.get("verification", {}).get("weights_exact"):
            raise ValueError(f"existing tar lacks verified provenance: {normalized['filename']}")
        if sha256 in by_hash and by_hash[sha256] != normalized:
            raise ValueError(f"conflicting existing tar metadata for {sha256}")
        by_hash[sha256] = normalized
    result = sorted(by_hash.values(), key=lambda row: row["slot"])
    if len({row["slot"] for row in result}) != len(result):
        raise ValueError("duplicate existing SD slot")
    if len({row["filename"] for row in result}) != len(result):
        raise ValueError("duplicate existing tar filename")
    if [row["slot"] for row in result] != list(range(1, len(result) + 1)):
        raise ValueError("existing SD slots must be continuous from 1")
    return result


def export_bank(px4_root, state, existing_bank=None, update_firmware=False):
    px4_root = Path(px4_root).expanduser().resolve()
    bank_root = px4_root / "policy_bank"
    registry = json.loads((bank_root / "manifest.json").read_text())
    if registry.get("schema") != SCHEMA:
        raise ValueError("unsupported policy registry schema")
    manifest_path = bank_root / "sd_manifest.json"
    previous = json.loads(manifest_path.read_text()) if manifest_path.exists() else None
    existing = _existing_rows(state, previous)
    source_bank = Path(existing_bank).expanduser().resolve() if existing_bank is not None else bank_root / "bank_v1"
    output_bank = bank_root / "bank_v1"
    output_bank.mkdir(parents=True, exist_ok=True)
    by_hash = {entry["sha256"]: entry for entry in registry["policies"]}
    packages = []
    for row in existing:
        entry = by_hash.get(row["checkpoint_sha256"])
        if entry is None:
            raise ValueError(f"existing tar has no registry checkpoint: {row['filename']}")
        source = source_bank / row["filename"]
        target = output_bank / row["filename"]
        if _sha256(source) != row["tar_sha256"]:
            raise ValueError(f"existing tar sha256 mismatch: {source}")
        if target.exists():
            if _sha256(target) != row["tar_sha256"]:
                raise ValueError(f"bank checkpoint differs from verified tar: {target}")
        else:
            temporary = target.with_suffix(".tar.tmp")
            shutil.copyfile(source, temporary)
            if _sha256(temporary) != row["tar_sha256"]:
                temporary.unlink(missing_ok=True)
                raise ValueError(f"copied tar sha256 mismatch: {target}")
            os.replace(temporary, target)
        package = _package(entry, px4_root, target, row["slot"], create=False)
        for key in ("filename", "checkpoint_sha256", "sha256", "crc32_px4", "bytes"):
            expected = row["tar_sha256"] if key == "sha256" else row[key]
            if package[key] != expected:
                raise ValueError(f"existing tar {key} mismatch: {target}")
        packages.append(package)
    _validate_firmware_packages(packages)
    used_slots = {package["slot"] for package in packages}
    existing_ids = {package["id"] for package in packages}
    exported = []
    staged_packages = []
    planned_packages = list(packages)
    staging = Path(tempfile.mkdtemp(prefix=".export-", dir=bank_root))
    try:
        for entry in registry["policies"]:
            if entry["id"] in existing_ids:
                continue
            if entry["final90_status"] != "validated":
                continue
            slot = max(used_slots, default=0) + 1
            package_id = _package_label(entry)
            planned_packages.append({
                "slot": slot,
                "filename": f"{package_id}.tar",
                "package_id": package_id,
            })
            _validate_firmware_packages(planned_packages)
            target = staging / f"{package_id}.tar"
            package = _package(entry, px4_root, target, slot, create=True)
            staged_packages.append(package)
            planned_packages[-1] = package
            used_slots.add(slot)
        for package in staged_packages:
            source = staging / package["filename"]
            target = output_bank / package["filename"]
            if target.exists() and _sha256(target) != package["sha256"]:
                raise ValueError(f"unregistered tar already exists: {target}")
            os.replace(source, target)
            packages.append(package)
            exported.append(package["id"])
    finally:
        shutil.rmtree(staging, ignore_errors=True)
    packages.sort(key=lambda package: package["slot"])
    if len({package["id"] for package in packages}) != len(packages):
        raise ValueError("duplicate policy in SD bank")
    _validate_registry_package_names(registry, packages)
    manifest = {
        "schema": SD_SCHEMA,
        "bank": "bank_v1",
        "registry_schema": SCHEMA,
        "registry": "policy_bank/manifest.json",
        "converter": str(Path(export.__file__).resolve()),
        "converter_sha256": _sha256(export.__file__),
        "torch_version": torch.__version__,
        "crc32_convention": CRC32_CONVENTION,
        "policies": packages,
    }
    if previous is not None and "qgc_policy_ids" in previous:
        manifest["qgc_policy_ids"] = previous["qgc_policy_ids"]
    _atomic_json(manifest_path, manifest)
    if update_firmware:
        render_firmware_index(
            manifest,
            px4_root / "src/modules/mc_uav_delta/policy/bank.hpp",
            px4_root / "src/modules/mc_uav_delta/module.yaml",
        )
    pending = [
        entry["id"]
        for entry in registry["policies"]
        if entry["final90_status"] != "validated"
    ]
    return ExportResult(
        total=len(packages),
        preserved=len(packages) - len(exported),
        exported=exported,
        pending=pending,
        slots=[package["slot"] for package in packages],
    )


def _validate_firmware_packages(packages):
    packages = sorted(packages, key=lambda package: package["slot"])
    if [package["slot"] for package in packages] != list(range(1, len(packages) + 1)):
        raise ValueError("firmware SD slots must be continuous from 1")
    for package in packages:
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*\.tar", package["filename"]):
            raise ValueError(f"invalid firmware tar filename: {package['filename']}")
        if package["package_id"] != Path(package["filename"]).stem:
            raise ValueError(f"firmware package ID and filename differ: {package['filename']}")
    maximum = len("S17_final.tar")
    too_long = [package["filename"] for package in packages if len(package["filename"]) > maximum]
    if too_long:
        raise ValueError(f"tar filenames need short aliases for firmware: {', '.join(too_long)}")
    return packages


def render_firmware_index(manifest, bank_hpp_path, module_yaml_path):
    packages = _validate_firmware_packages(manifest["policies"])
    bank_path = Path(bank_hpp_path)
    text = bank_path.read_text()
    lines = ["\t{\"policy.tar\", 0},"]
    lines.extend(
        f"\t{{\"{package['filename']}\", 0x{package['crc32_px4']}u}},"
        for package in packages
    )
    text, count = re.subn(
        r"(inline constexpr Entry entries\[\] = \{\n).*?(\n\};)",
        lambda match: match.group(1) + "\n".join(lines) + match.group(2),
        text,
        flags=re.S,
    )
    if count != 1:
        raise ValueError("cannot locate firmware policy bank entries")
    text = re.sub(r"Slots 1\.\.\d+", f"Slots 1..{len(packages)}", text)
    text = re.sub(
        r"static_assert\(sizeof\(entries\) / sizeof\(entries\[0\]\) == \d+\);",
        f"static_assert(sizeof(entries) / sizeof(entries[0]) == {len(packages) + 1});",
        text,
    )
    _atomic_text(bank_path, text)

    yaml_path = Path(module_yaml_path)
    text = yaml_path.read_text()
    start = text.index("        MC_UAVD_POLICY:")
    end = text.index("\n        MC_UAVD_", start + 1)
    section = text[start:end]
    qgc_policy_ids = manifest.get("qgc_policy_ids")
    if qgc_policy_ids is None:
        visible_packages = packages
        labels = ["                0: Original policy.tar"]
        default = 0
    else:
        by_id = {package["id"]: package for package in packages}
        if not qgc_policy_ids or len(set(qgc_policy_ids)) != len(qgc_policy_ids):
            raise ValueError("QGC policy selection must be nonempty and unique")
        missing = [policy_id for policy_id in qgc_policy_ids if policy_id not in by_id]
        if missing:
            raise ValueError(f"QGC policy selection has unknown IDs: {', '.join(missing)}")
        visible_packages = [by_id[policy_id] for policy_id in qgc_policy_ids]
        labels = []
        default = visible_packages[0]["slot"]
    labels.extend(
        f"                {package['slot']}: {package['package_id']}"
        for package in visible_packages
    )
    section, count = re.subn(
        r"            values:\n.*?(?=            default: \d+)",
        "            values:\n" + "\n".join(labels) + "\n",
        section,
        flags=re.S,
    )
    if count != 1:
        raise ValueError("cannot locate firmware policy labels")
    section = re.sub(r"            default: \d+", f"            default: {default}", section, count=1)
    section = re.sub(r"            max: \d+", f"            max: {len(packages)}", section, count=1)
    _atomic_text(yaml_path, text[:start] + section + text[end:])


def _atomic_text(path, text):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(text)
    os.replace(temporary, path)


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m policy_bank.export")
    parser.add_argument("--state", type=Path, required=True)
    parser.add_argument("--px4-root", type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument("--existing-bank", type=Path)
    parser.add_argument("--update-firmware", action="store_true")
    args = parser.parse_args(argv)
    state = json.loads(args.state.expanduser().read_text())
    result = export_bank(args.px4_root, state, args.existing_bank, args.update_firmware)
    print(json.dumps(asdict(result), indent=2))


if __name__ == "__main__":
    main()
